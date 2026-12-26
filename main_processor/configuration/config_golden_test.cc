#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>

#include "core/field_layout.hpp"
#include "frc/kinematics/geometry.h"
#include "frc/kinematics/swerve.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/configuration/xbox_symbols.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "vision/data/field_layout_2025.h"

namespace talos::config {
namespace {

constexpr const char* kDeployments[] = {
    "main_processor/configuration/robot.toml",
    "main_processor/configuration/robot_field.toml",
    "main_processor/configuration/robot_physics_sim.toml",
};

constexpr std::size_t kExpectedMotorCount = 16;
constexpr std::uint64_t kExpectedCommandTimeoutUs = 100000u;
constexpr double kTagSizeM = 0.1651;
constexpr double kHoldSpeedSafetyMargin = 1.5;
constexpr double kSpoolSyncToleranceM = 1e-6;

// REQ-R3, REQ-SAFE-49
TEST(ConfigTest, EveryDeploymentRemainsUncommissionedWithBoundedCommands) {
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    EXPECT_FALSE(config.hardware.commissioned);
    EXPECT_TRUE(config.require_target_coverage);
    EXPECT_EQ(config.hardware.command_timeout_us, kExpectedCommandTimeoutUs);
    EXPECT_EQ(config.hardware.motors.size(), kExpectedMotorCount);
    std::set<std::string_view> checked_actuators;
    for (const auto& [name, devices] : config.subsystems) {
      if (!devices.owns_actuators()) continue;
      checked_actuators.insert(name);
      EXPECT_TRUE(config.TargetsFor(name).test.empty()) << name;
    }
    for (std::string_view required :
         {"drivetrain", "shoulder", "extension", "wrist", "end_effector"}) {
      EXPECT_TRUE(checked_actuators.contains(required)) << required;
    }
    for (std::string_view coordinated :
         {"shoulder", "extension", "wrist", "end_effector"}) {
      const auto& targets = config.TargetsFor(coordinated);
      ASSERT_GE(targets.teleop.size(), 1u) << coordinated;
      EXPECT_EQ(targets.teleop.front(), "super") << coordinated;
      ASSERT_GE(targets.autonomous.size(), 1u) << coordinated;
      EXPECT_EQ(targets.autonomous.front(), "super") << coordinated;
    }
  }
}

// REQ-SAFE-49
TEST(ConfigTest, DisabledWritesPolicyMatchesDeploymentContract) {
  const auto field_cfg =
      ParseRobotConfig("main_processor/configuration/robot_field.toml");
  EXPECT_FALSE(field_cfg.studio.allow_disabled_writes);

  const auto sim_cfg =
      ParseRobotConfig("main_processor/configuration/robot_physics_sim.toml");
  EXPECT_TRUE(sim_cfg.studio.allow_disabled_writes);
}

// REQ-OPS-39
TEST(ConfigTest, ConfiguredDashboardLayoutIsValid) {
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    if (config.studio.dashboard.empty()) continue;
    try {
      talos::telemetry::ParseDashboardLayout(config.studio.dashboard);
    } catch (const talos::telemetry::DashboardLayoutError& error) {
      ADD_FAILURE() << error.what();
    }
  }
}

// REQ-R4
TEST(ConfigTest, DriverRezeroButtonHasNoTeleopBinding) {
  constexpr int kDriverJoystick = 0;
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    const auto node =
        TomlData(config).at_path("subsystems.driver.rezero_button_id");
    std::optional<int> rezero = node.value<int>();
    if (!rezero.has_value()) {
      if (const auto name = node.value<std::string_view>()) {
        rezero = ParseXboxButtonName(*name);
      }
    }
    ASSERT_TRUE(rezero.has_value());
    for (const auto& [subsystem, bindings] : config.teleop) {
      for (const auto& binding : bindings) {
        EXPECT_FALSE(binding.port == kDriverJoystick &&
                     binding.button == rezero)
            << subsystem << " binds the driver's re-zero button " << *rezero;
      }
    }
  }
}

// REQ-DEV-51
TEST(ConfigTest, FieldDimensionsMatchTheTagLayout) {
  ::vision::FieldLayout layout;
  std::string error;
  ASSERT_TRUE(::vision::LoadFieldLayoutFromJson(::vision::kFieldLayoutJson,
                                                kTagSizeM, &layout, &error))
      << error;
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    ASSERT_TRUE(config.field.has_value());
    EXPECT_DOUBLE_EQ(config.field->length_m, layout.length_m);
    EXPECT_DOUBLE_EQ(config.field->width_m, layout.width_m);
    for (const char* subsystem : {"autonomous", "pose_estimator"}) {
      SCOPED_TRACE(subsystem);
      const toml::table* table = GetSubsystemTable(config, subsystem);
      ASSERT_NE(table, nullptr);
      EXPECT_FALSE(table->contains("field_length_m"));
      EXPECT_FALSE(table->contains("field_width_m"));
    }
  }
}

// REQ-DEV-51, REQ-R3
TEST(ConfigTest, MujocoRobotParamsAndPosesMatchRuntimeConfig) {
  const auto params = detail::ParseTomlFile(
      "main_processor/configuration/mujoco/robot_params.toml");
  const auto config =
      ParseRobotConfig("main_processor/configuration/robot.toml");

  ASSERT_TRUE(config.simulation.chassis.has_value());
  ASSERT_TRUE(config.simulation.chassis->traction_coefficient.has_value());
  ASSERT_TRUE(config.simulation.chassis->moment_of_inertia_kg_m2.has_value());
  const auto mass_kg = params.at_path("robot.mass_kg").value<double>();
  ASSERT_TRUE(mass_kg.has_value());
  EXPECT_DOUBLE_EQ(*mass_kg, config.simulation.chassis->mass_kg);
  // Populated baseline CG height and yaw inertia keep SwerveDynamicModel's
  // quasi-static weight transfer and yaw dynamics active (not 0.0).
  const toml::table* balance_tbl =
      GetSubsystemTable(config, "superstructure", "balance");
  ASSERT_NE(balance_tbl, nullptr);
  const auto base_height_m = (*balance_tbl)["base_height_m"].value<double>();
  ASSERT_TRUE(base_height_m.has_value());
  EXPECT_GE(config.simulation.chassis->cg_height_m, *base_height_m);
  EXPECT_LE(config.simulation.chassis->cg_height_m, 0.45);
  EXPECT_GE(*config.simulation.chassis->moment_of_inertia_kg_m2, 5.0);
  EXPECT_LE(*config.simulation.chassis->moment_of_inertia_kg_m2, 7.5);

  const auto friction = params.at_path("swerve.friction").value<double>();
  ASSERT_TRUE(friction.has_value());
  EXPECT_DOUBLE_EQ(*friction, *config.simulation.chassis->traction_coefficient);

  const auto wheel_radius_m =
      params.at_path("swerve.wheel_radius_m").value<double>();
  const auto couple_ratio =
      params.at_path("swerve.couple_ratio").value<double>();
  ASSERT_TRUE(wheel_radius_m.has_value());
  ASSERT_TRUE(couple_ratio.has_value());

  const toml::table* drivetrain_geometry =
      GetSubsystemTable(config, "drivetrain", "geometry");
  ASSERT_NE(drivetrain_geometry, nullptr);
  const auto config_wheel_radius_m =
      (*drivetrain_geometry)["wheel_radius_m"].value<double>();
  ASSERT_TRUE(config_wheel_radius_m.has_value());
  EXPECT_DOUBLE_EQ(*wheel_radius_m, *config_wheel_radius_m);
  const double config_couple_ratio =
      (*drivetrain_geometry)["couple_ratio"].value_or(0.0);
  EXPECT_DOUBLE_EQ(*couple_ratio, config_couple_ratio);

  const auto motor_gear =
      [&](std::string_view motor_name) -> std::optional<double> {
    const toml::table* motors = params["motors"].as_table();
    if (motors == nullptr) return std::nullopt;
    const toml::table* motor = (*motors)[motor_name].as_table();
    if (motor == nullptr) return std::nullopt;
    return (*motor)["gear"].value<double>();
  };

  const auto runtime_gear = [](const talos::hardware::MotorConfig& motor) {
    return motor.rotor_to_sensor_ratio * motor.sensor_to_mechanism_ratio;
  };

  const auto geometry = drivetrain::BuildSwerveGeometry(config, "drivetrain");
  std::map<std::string_view, const drivetrain::SwerveModule*> runtime_modules;
  for (const auto& module : geometry.modules) {
    runtime_modules.emplace(module.name, &module);
  }

  const toml::array* mujoco_modules =
      params.at_path("swerve.modules").as_array();
  ASSERT_NE(mujoco_modules, nullptr);
  ASSERT_EQ(mujoco_modules->size(), geometry.modules.size());

  std::set<std::string> seen_modules;
  for (std::size_t i = 0; i < mujoco_modules->size(); ++i) {
    const toml::table* entry = mujoco_modules->get(i)->as_table();
    ASSERT_NE(entry, nullptr);
    const auto name = (*entry)["name"].value<std::string>();
    const auto x_m = (*entry)["x_m"].value<double>();
    const auto y_m = (*entry)["y_m"].value<double>();
    const auto drive_motor = (*entry)["drive_motor"].value<std::string>();
    const auto steer_motor = (*entry)["steer_motor"].value<std::string>();
    ASSERT_TRUE(name.has_value());
    SCOPED_TRACE(*name);
    ASSERT_TRUE(seen_modules.insert(*name).second);
    ASSERT_TRUE(x_m.has_value() && y_m.has_value());
    ASSERT_TRUE(drive_motor.has_value() && steer_motor.has_value());

    const auto it = runtime_modules.find(*name);
    ASSERT_NE(it, runtime_modules.end());
    const drivetrain::SwerveModule& runtime = *it->second;
    EXPECT_DOUBLE_EQ(*x_m, runtime.x_m);
    EXPECT_DOUBLE_EQ(*y_m, runtime.y_m);
    EXPECT_DOUBLE_EQ(*wheel_radius_m, runtime.wheel_radius_m);
    EXPECT_EQ(*drive_motor, runtime.drive);
    EXPECT_EQ(*steer_motor, runtime.steer);

    const auto& drive_cfg =
        drivetrain::SubsystemMotor(config, "drivetrain", runtime.drive);
    const auto& steer_cfg =
        drivetrain::SubsystemMotor(config, "drivetrain", runtime.steer);
    const auto mj_drive_gear = motor_gear(*drive_motor);
    const auto mj_steer_gear = motor_gear(*steer_motor);
    ASSERT_TRUE(mj_drive_gear.has_value() && mj_steer_gear.has_value());
    EXPECT_DOUBLE_EQ(*mj_drive_gear, runtime_gear(drive_cfg));
    EXPECT_DOUBLE_EQ(*mj_steer_gear, runtime_gear(steer_cfg));
  }

  const std::pair<const char*, const char*> mechanism_motors[] = {
      {"shoulder", "shoulder_leader"},   {"shoulder", "shoulder_follower"},
      {"extension", "extension_leader"}, {"extension", "extension_follower"},
      {"wrist", "wrist_motor"},          {"end_effector", "intake_top"},
      {"end_effector", "intake_left"},   {"end_effector", "intake_right"},
  };
  for (const auto& [subsystem, motor_name] : mechanism_motors) {
    SCOPED_TRACE(motor_name);
    const auto mj_gear = motor_gear(motor_name);
    ASSERT_TRUE(mj_gear.has_value());
    const auto& cfg = drivetrain::SubsystemMotor(config, subsystem, motor_name);
    EXPECT_DOUBLE_EQ(*mj_gear, runtime_gear(cfg));
  }

  // Extension spool_radius_m must match runtime meters_per_rotation = 2*pi*r.
  const auto spool_r =
      params.at_path("extension.spool_radius_m").value<double>();
  const toml::table* ext_table = GetSubsystemTable(config, "extension");
  ASSERT_TRUE(spool_r.has_value());
  ASSERT_NE(ext_table, nullptr);
  const auto m_per_rot = (*ext_table)["meters_per_rotation"].value<double>();
  ASSERT_TRUE(m_per_rot.has_value());
  EXPECT_NEAR(2.0 * std::numbers::pi * (*spool_r), *m_per_rot,
              kSpoolSyncToleranceM);

  const std::pair<const char*, const char*> pose_pairs[] = {
      {"STOW", "stow"},
      {"CORAL_GROUND_INTAKE", "coral_ground_intake"},
      {"CORAL_STATION", "coral_station"},
      {"CORAL_L1", "coral_l1"},
      {"CORAL_L2", "coral_l2"},
      {"CORAL_L3", "coral_l3"},
      {"CORAL_L4", "coral_l4"},
      {"ALGAE_GROUND", "algae_ground"},
      {"ALGAE_REEF_L2", "algae_reef_l2"},
      {"ALGAE_REEF_L3", "algae_reef_l3"},
      {"ALGAE_PROCESSOR", "algae_processor"},
      {"ALGAE_BARGE", "algae_barge"},
      {"CORAL_GROUND_HORIZONTAL", "coral_ground_horizontal"},
      {"MARK_PUNCH", "mark_punch"},
      {"HOLD_CORAL", "hold_coral"},
      {"HOLD_ALGAE", "hold_algae"},
  };
  const toml::table* mj_poses = params.at_path("kinematics.poses").as_table();
  const toml::table* super_poses =
      GetSubsystemTable(config, "superstructure", "poses");
  ASSERT_NE(mj_poses, nullptr);
  ASSERT_NE(super_poses, nullptr);
  for (const auto& [upper_name, lower_name] : pose_pairs) {
    SCOPED_TRACE(lower_name);
    const toml::table* mj_pose = (*mj_poses)[upper_name].as_table();
    const toml::table* super_pose = (*super_poses)[lower_name].as_table();
    ASSERT_NE(mj_pose, nullptr);
    ASSERT_NE(super_pose, nullptr);
    EXPECT_DOUBLE_EQ(*(*mj_pose)["shoulder_rad"].value<double>(),
                     *(*super_pose)["shoulder_angle_rad"].value<double>());
    EXPECT_DOUBLE_EQ(*(*mj_pose)["extension_m"].value<double>(),
                     *(*super_pose)["extension_length_m"].value<double>());
    EXPECT_DOUBLE_EQ(*(*mj_pose)["wrist_rad"].value<double>(),
                     *(*super_pose)["wrist_angle_rad"].value<double>());
  }
}

// REQ-DEV-27
TEST(ConfigTest, AutonomousFeedbackExceedsDrivetrainHoldSpeed) {
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    const toml::table* autonomous = GetSubsystemTable(config, "autonomous");
    ASSERT_NE(autonomous, nullptr);
    const double kp_xy = (*autonomous)["xy_feedback_per_m_mps"].value_or(0.0);
    const double kp_yaw =
        (*autonomous)["yaw_feedback_per_rad_radps"].value_or(0.0);
    const double position_tolerance_m =
        (*autonomous)["position_tolerance_m"].value_or(0.0);
    const double yaw_tolerance_rad =
        (*autonomous)["yaw_tolerance_rad"].value_or(0.0);
    const auto geometry = drivetrain::BuildSwerveGeometry(config, "drivetrain");
    for (const auto& module : geometry.modules) {
      const double hold_mps = drivetrain::SwerveKinematics::HoldSpeed(module);
      EXPECT_GT(kp_xy * position_tolerance_m,
                kHoldSpeedSafetyMargin * hold_mps);
      EXPECT_GT(kp_yaw * yaw_tolerance_rad * std::hypot(module.x_m, module.y_m),
                kHoldSpeedSafetyMargin * hold_mps);
    }
  }
}

// REQ-DEV-27
TEST(ConfigTest, AutonomousAccelerationStaysWithinTheDrivetrainSlewLimits) {
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    const toml::table* autonomous = GetSubsystemTable(config, "autonomous");
    const toml::table* drivetrain = GetSubsystemTable(config, "drivetrain");
    ASSERT_NE(autonomous, nullptr);
    ASSERT_NE(drivetrain, nullptr);
    const std::pair<const char*, double> limits[] = {
        {"max_linear_accel_mps2", 4.0},
        {"max_angular_accel_radps2", 6.0},
    };
    for (const auto& [key, fallback] : limits) {
      SCOPED_TRACE(key);
      const double planned = (*autonomous)[key].value_or(fallback);
      const double slew = (*drivetrain)[key].value_or(0.0);
      if (slew > 0.0) {
        EXPECT_LE(planned, slew);
      }
    }
    const double linear_slew =
        (*drivetrain)["max_linear_accel_mps2"].value_or(0.0);
    if (linear_slew > 0.0) {
      const double path_planned =
          (*autonomous)["path_max_linear_accel_mps2"].value_or(
              (*autonomous)["max_linear_accel_mps2"].value_or(4.0));
      EXPECT_LE(path_planned, linear_slew);
    }
  }
}

// REQ-DEV-51, REQ-R4
TEST(ConfigTest, SuperstructureBalanceMatchesDrivetrainGeometry) {
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    const toml::table* balance =
        GetSubsystemTable(config, "superstructure", "balance");
    ASSERT_NE(balance, nullptr);
    const auto half_wheelbase_m =
        (*balance)["half_wheelbase_m"].value<double>();
    const auto half_track_m = (*balance)["half_track_m"].value<double>();
    ASSERT_TRUE(half_wheelbase_m.has_value());
    ASSERT_TRUE(half_track_m.has_value());

    const auto geometry = drivetrain::BuildSwerveGeometry(config, "drivetrain");
    ASSERT_FALSE(geometry.modules.empty());
    double min_half_wheelbase_m = std::numeric_limits<double>::infinity();
    double min_half_track_m = std::numeric_limits<double>::infinity();
    for (const auto& module : geometry.modules) {
      min_half_wheelbase_m =
          std::min(min_half_wheelbase_m, std::abs(module.x_m));
      min_half_track_m = std::min(min_half_track_m, std::abs(module.y_m));
    }
    EXPECT_DOUBLE_EQ(*half_wheelbase_m, min_half_wheelbase_m);
    EXPECT_DOUBLE_EQ(*half_track_m, min_half_track_m);
  }
}

// REQ-SAFE-34
TEST(ConfigTest, PoseEstimatorTimingFitsAutonomousSampleFreshBound) {
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    const toml::table* autonomous = GetSubsystemTable(config, "autonomous");
    const toml::table* estimator = GetSubsystemTable(config, "pose_estimator");
    ASSERT_NE(autonomous, nullptr);
    ASSERT_NE(estimator, nullptr);
    const auto robot_period_us =
        static_cast<std::int64_t>(config.hardware.period_us);
    const auto command_timeout_us =
        static_cast<std::int64_t>(config.hardware.command_timeout_us);
    const auto auto_period_us =
        (*autonomous)["period_us"].value_or(robot_period_us);
    const auto estimator_period_us =
        (*estimator)["period_us"].value_or(robot_period_us);
    const auto drivetrain_timeout_us =
        (*estimator)["drivetrain_timeout_us"].value_or(std::int64_t{100000});
    EXPECT_LE(drivetrain_timeout_us, command_timeout_us);
    EXPECT_LE(estimator_period_us, auto_period_us);
  }
}

// REQ-SAFE-34
TEST(ConfigTest, AutonomousAndPoseEstimatorAndSimStartPosesMatch) {
  for (const char* path : kDeployments) {
    SCOPED_TRACE(path);
    const auto config = ParseRobotConfig(path);
    const toml::table* estimator = GetSubsystemTable(config, "pose_estimator");
    const toml::table* autonomous = GetSubsystemTable(config, "autonomous");
    ASSERT_NE(estimator, nullptr);
    ASSERT_NE(autonomous, nullptr);

    const auto init_x = (*estimator)["initial_x_m"].value<double>();
    const auto init_y = (*estimator)["initial_y_m"].value<double>();
    const auto init_yaw = (*estimator)["initial_yaw_rad"].value<double>();
    ASSERT_TRUE(init_x.has_value() && std::isfinite(*init_x));
    ASSERT_TRUE(init_y.has_value() && std::isfinite(*init_y));
    ASSERT_TRUE(init_yaw.has_value() && std::isfinite(*init_yaw));

    if (config.simulation.start_pose.has_value()) {
      EXPECT_DOUBLE_EQ(config.simulation.start_pose->x_m, *init_x);
      EXPECT_DOUBLE_EQ(config.simulation.start_pose->y_m, *init_y);
      EXPECT_DOUBLE_EQ(config.simulation.start_pose->yaw_rad, *init_yaw);
    }

    const toml::table* routines = (*autonomous)["routine"].as_table();
    ASSERT_NE(routines, nullptr);
    for (const char* routine_name :
         {"none", "taxi", "preload_l4", "reef_coral_cycle",
          "coral_and_algae_cycle", "ground_coral_cycle"}) {
      SCOPED_TRACE(routine_name);
      const toml::table* routine = (*routines)[routine_name].as_table();
      ASSERT_NE(routine, nullptr);
      const auto start_x = (*routine)["start_x_m"].value<double>();
      const auto start_y = (*routine)["start_y_m"].value<double>();
      const auto start_yaw = (*routine)["start_yaw_rad"].value<double>();
      ASSERT_TRUE(start_x.has_value() && std::isfinite(*start_x));
      ASSERT_TRUE(start_y.has_value() && std::isfinite(*start_y));
      ASSERT_TRUE(start_yaw.has_value() && std::isfinite(*start_yaw));
      EXPECT_DOUBLE_EQ(*start_x, *init_x);
      EXPECT_DOUBLE_EQ(*start_y, *init_y);
      EXPECT_DOUBLE_EQ(*start_yaw, *init_yaw);
    }
  }
}

}  // namespace
}  // namespace talos::config
