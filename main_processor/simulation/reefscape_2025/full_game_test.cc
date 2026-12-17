// End-to-end 2025 REEFSCAPE physical gameplay tests on the generated
// reefscape_2025 field with the Team 2910-style competition robot
// (//main_processor/configuration/mujoco:robot.xml), Reefscape2025Rules,
// ManipulatorTestRule (mirroring robot_physics_sim.toml manipulators), and
// MujocoPlant (REQ-R2, REQ-R3, REQ-DEV-38, REQ-DEV-57):
//   1. Preload Coral (coral_06) claimed in coral_intake funnel -> handoff to
//      coral_roller -> elevate/wrist to CORAL_L4 -> eject -> score on Blue
//      Reef L4 branch.
//   2. Ground Coral intake (intake_pivot_hinge deployed) -> handoff -> score on
//      Blue Reef L4, plus Coral Station reserve intake -> score.
//   3. Reef Algae strip off Blue Reef L3/L2 cradle (algae_roller grasp) ->
//      drive & score into Blue Processor (6 pts) and Blue Barge Net (4 pts).

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "main_processor/simulation/reefscape_2025/rules.h"
#include "sim/sim_generated.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {
namespace {

using hardware::sim::PlantDrive;
using hardware::sim::PlantInput;
using hardware::sim::PlantMotor;
using hardware::sim::PlantRotor;
using Mode = MatchInput::Mode;

// Kraken X60 and X44 published electrical constants (talOS/dynamics/dc_motor_model.h).
constexpr double kBatteryNominalV = 12.0;
constexpr double kTau = 2.0 * std::numbers::pi;

constexpr double kX60FreeRps = 100.0;
constexpr double kX60StallA = 366.0;
constexpr double kX60FreeA = 2.0;
constexpr double kX60StallNm = 7.09;
constexpr double kX60ResistanceOhm = kBatteryNominalV / kX60StallA;
constexpr double kX60KtNmPerA = kX60StallNm / kX60StallA;
constexpr double kX60KeVPerRadps =
    (kBatteryNominalV - kX60FreeA * kX60ResistanceOhm) / (kX60FreeRps * kTau);
constexpr double kX60BmNmPerRadps =
    kX60KtNmPerA * kX60FreeA / (kX60FreeRps * kTau);

constexpr double kX44FreeRps = 7530.0 / 60.0;
constexpr double kX44StallA = 275.0;
constexpr double kX44FreeA = 2.0;
constexpr double kX44StallNm = 4.05;
constexpr double kX44ResistanceOhm = kBatteryNominalV / kX44StallA;
constexpr double kX44KtNmPerA = kX44StallNm / kX44StallA;
constexpr double kX44KeVPerRadps =
    (kBatteryNominalV - kX44FreeA * kX44ResistanceOhm) / (kX44FreeRps * kTau);
constexpr double kX44BmNmPerRadps =
    kX44KtNmPerA * kX44FreeA / (kX44FreeRps * kTau);

// 2025 robot gearing and controller gains (subsystems/*.toml, robot_params.toml).
constexpr double kDriveGear = 6.75;
constexpr double kSteerGear = 21.428571;
constexpr double kElevatorGear = 9.0;
constexpr double kElevatorMetersPerRot = 0.10;
constexpr double kWristGear = 25.0;
constexpr double kRollerGear = 2.0;
constexpr double kFunnelGear = 3.0;
constexpr double kIntakePivotGear = 30.0;
constexpr double kWheelRadiusM = 0.0508;
constexpr double kModuleOffsetM = 0.295;

constexpr double kDriveStatorLimitA = 80.0;
constexpr double kSteerStatorLimitA = 40.0;
constexpr double kMechanismStatorLimitA = 80.0;
constexpr double kRollerStatorLimitA = 60.0;

constexpr double kSteerKpVPerRot = 40.0;
constexpr double kSteerKdVPerRps = 1.0;
constexpr double kDriveKvVPerRps = 0.12;
constexpr double kDriveKpVPerRps = 0.15;
constexpr double kRollerKvVPerRps = 0.12;
constexpr double kRollerKpVPerRps = 0.25;
constexpr double kElevatorKpVPerRot = 8.0;
constexpr double kElevatorKdVPerRps = 0.2;
constexpr double kElevatorGravityFfV = 0.35;
constexpr double kWristKpVPerRot = 80.0;
constexpr double kWristKdVPerRps = 1.2;
constexpr double kIntakePivotKpVPerRot = 18.0;
constexpr double kIntakePivotKdVPerRps = 0.3;

constexpr double kTickDurationS = 0.005;
constexpr uint64_t kStepUs = 5000;

int SubstepsPerTick(const MujocoPlant& plant) {
  return std::max(1, static_cast<int>(std::lround(
                         kTickDurationS / plant.model()->opt.timestep)));
}

enum MotorIndex : std::size_t {
  kBackLeftDrive = 0,
  kBackLeftSteer = 1,
  kBackRightDrive = 2,
  kBackRightSteer = 3,
  kFrontLeftDrive = 4,
  kFrontLeftSteer = 5,
  kFrontRightDrive = 6,
  kFrontRightSteer = 7,
  kElevatorLeader = 8,
  kElevatorFollower = 9,
  kWrist = 10,
  kCoralRoller = 11,
  kAlgaeRoller = 12,
  kFunnelRoller = 13,
  kIntakePivot = 14,
  kIntakeRoller = 15,
  kMotorCount = 16,
};

enum InputIndex : std::size_t {
  kCoralBeam = 0,
  kAlgaeBeam = 1,
  kFunnelBeam = 2,
  kInputCount = 3,
};

struct PoseCmd {
  double vx_robot_mps = 0.0;
  double vy_robot_mps = 0.0;
  double omega_radps = 0.0;
  double elevator_m = 0.42;
  double wrist_rad = 1.57;
  double intake_pivot_rad = 0.0;
  double coral_roller_rps = 0.0;
  double algae_roller_rps = 0.0;
  double funnel_roller_rps = 0.0;
  double intake_roller_rps = 0.0;
};

// Superstructure poses from subsystems/superstructure.toml.
constexpr PoseCmd kPoseStow{.elevator_m = 0.42, .wrist_rad = 1.57};
constexpr PoseCmd kPoseHandoff{.elevator_m = 0.00, .wrist_rad = -0.30};
constexpr PoseCmd kPoseCoralL4{.elevator_m = 1.25, .wrist_rad = 2.10};
constexpr PoseCmd kPoseCoralStation{.elevator_m = 0.05, .wrist_rad = -0.35};
constexpr PoseCmd kPoseAlgaeReefL2{.elevator_m = 0.435, .wrist_rad = 1.92};
constexpr PoseCmd kPoseAlgaeReefL3{.elevator_m = 0.835, .wrist_rad = 1.92};
constexpr PoseCmd kPoseAlgaeProcessor{.elevator_m = 0.00, .wrist_rad = 1.92};
constexpr PoseCmd kPoseAlgaeBarge{.elevator_m = 1.55, .wrist_rad = 1.65};

std::string FieldXml() { return talos::testing::RunfileFromEnv("FIELD_XML"); }
std::string RobotXml() { return talos::testing::RunfileFromEnv("ROBOT_XML"); }

PlantMotor MakeX60(std::string_view name, double gear) {
  return PlantMotor{
      .name = name,
      .gear = gear,
      .torque_constant_nm_per_a = kX60KtNmPerA,
      .back_emf_v_per_radps = kX60KeVPerRadps,
      .resistance_ohm = kX60ResistanceOhm,
      .no_load_damping_nm_per_radps = kX60BmNmPerRadps,
  };
}

PlantMotor MakeX44(std::string_view name, double gear) {
  return PlantMotor{
      .name = name,
      .gear = gear,
      .torque_constant_nm_per_a = kX44KtNmPerA,
      .back_emf_v_per_radps = kX44KeVPerRadps,
      .resistance_ohm = kX44ResistanceOhm,
      .no_load_damping_nm_per_radps = kX44BmNmPerRadps,
  };
}

std::array<PlantMotor, kMotorCount> RobotMotors() {
  return {{
      MakeX60("back_left_drive", kDriveGear),
      MakeX44("back_left_steer", kSteerGear),
      MakeX60("back_right_drive", kDriveGear),
      MakeX44("back_right_steer", kSteerGear),
      MakeX60("front_left_drive", kDriveGear),
      MakeX44("front_left_steer", kSteerGear),
      MakeX60("front_right_drive", kDriveGear),
      MakeX44("front_right_steer", kSteerGear),
      MakeX60("elevator_leader", kElevatorGear),
      MakeX60("elevator_follower", kElevatorGear),
      MakeX60("wrist_motor", kWristGear),
      MakeX44("coral_roller", kRollerGear),
      MakeX44("algae_roller", kRollerGear),
      MakeX44("funnel_roller_motor", kFunnelGear),
      MakeX44("intake_pivot_motor", kIntakePivotGear),
      MakeX44("intake_roller_motor", kRollerGear),
  }};
}

std::array<PlantInput, kInputCount> RobotInputs() {
  return {{
      {.input = "coral_beam", .sensor = "coral_beam"},
      {.input = "algae_beam", .sensor = "algae_beam"},
      {.input = "funnel_beam", .sensor = "funnel_beam"},
  }};
}

PlantDrive VoltageDrive(double volts_v, double stator_limit_a,
                        double kt_nm_per_a) {
  const double clamped_v =
      std::clamp(volts_v, -kBatteryNominalV, kBatteryNominalV);
  const double max_torque_nm = stator_limit_a * kt_nm_per_a;
  return PlantDrive{
      .volts = clamped_v,
      .back_emf = true,
      .min_torque_nm = -max_torque_nm,
      .max_torque_nm = max_torque_nm,
  };
}

PlantDrive VelocityDrive(const PlantRotor& r, double target_rotor_rps,
                         double kv, double kp, double stator_limit_a,
                         double kt_nm_per_a) {
  const double v =
      kv * target_rotor_rps + kp * (target_rotor_rps - r.velocity_rps);
  return VoltageDrive(v, stator_limit_a, kt_nm_per_a);
}

std::array<PlantDrive, kMotorCount> ComputeDrives(const MujocoPlant& plant,
                                                  const PoseCmd& cmd) {
  std::array<PlantDrive, kMotorCount> drives{};
  struct ModuleSpec {
    std::size_t drive_idx;
    std::size_t steer_idx;
    double x_m;
    double y_m;
  };
  constexpr std::array<ModuleSpec, 4> kModules = {{
      {kBackLeftDrive, kBackLeftSteer, -kModuleOffsetM, kModuleOffsetM},
      {kBackRightDrive, kBackRightSteer, -kModuleOffsetM, -kModuleOffsetM},
      {kFrontLeftDrive, kFrontLeftSteer, kModuleOffsetM, kModuleOffsetM},
      {kFrontRightDrive, kFrontRightSteer, kModuleOffsetM, -kModuleOffsetM},
  }};
  for (const auto& mod : kModules) {
    const double mvx = cmd.vx_robot_mps - cmd.omega_radps * mod.y_m;
    const double mvy = cmd.vy_robot_mps + cmd.omega_radps * mod.x_m;
    const double speed = std::hypot(mvx, mvy);
    const PlantRotor sr = plant.rotor(mod.steer_idx);
    const double cur_rad = (sr.position_rot / kSteerGear) * kTau;
    const double cur_rps = sr.velocity_rps / kSteerGear;
    const double target_rad = speed > 1e-3 ? std::atan2(mvy, mvx) : cur_rad;
    double err_rad = std::remainder(target_rad - cur_rad, kTau);
    double dir_sign = 1.0;
    if (std::fabs(err_rad) > 0.5 * std::numbers::pi) {
      err_rad = std::remainder(err_rad + std::numbers::pi, kTau);
      dir_sign = -1.0;
    }
    drives[mod.steer_idx] = VoltageDrive(
        kSteerKpVPerRot * (err_rad / kTau) - kSteerKdVPerRps * cur_rps,
        kSteerStatorLimitA, kX44KtNmPerA);
    const double wheel_rps = (dir_sign * speed) / (kTau * kWheelRadiusM);
    drives[mod.drive_idx] = VelocityDrive(
        plant.rotor(mod.drive_idx), wheel_rps * kDriveGear, kDriveKvVPerRps,
        kDriveKpVPerRps, kDriveStatorLimitA, kX60KtNmPerA);
  }
  {
    const PlantRotor r = plant.rotor(kElevatorLeader);
    const double goal_rot =
        (cmd.elevator_m / kElevatorMetersPerRot) * kElevatorGear;
    const double v =
        kElevatorGravityFfV +
        kElevatorKpVPerRot * (goal_rot - r.position_rot) / kElevatorGear -
        kElevatorKdVPerRps * r.velocity_rps / kElevatorGear;
    const PlantDrive d = VoltageDrive(v, kMechanismStatorLimitA, kX60KtNmPerA);
    drives[kElevatorLeader] = d;
    drives[kElevatorFollower] = d;
  }
  {
    const PlantRotor r = plant.rotor(kWrist);
    const double goal_rot = (cmd.wrist_rad / kTau) * kWristGear;
    const double v =
        kWristKpVPerRot * (goal_rot - r.position_rot) / kWristGear -
        kWristKdVPerRps * r.velocity_rps / kWristGear;
    drives[kWrist] = VoltageDrive(v, kMechanismStatorLimitA, kX60KtNmPerA);
  }
  {
    const PlantRotor r = plant.rotor(kIntakePivot);
    const double goal_rot = (cmd.intake_pivot_rad / kTau) * kIntakePivotGear;
    const double v =
        kIntakePivotKpVPerRot * (goal_rot - r.position_rot) / kIntakePivotGear -
        kIntakePivotKdVPerRps * r.velocity_rps / kIntakePivotGear;
    drives[kIntakePivot] = VoltageDrive(v, kRollerStatorLimitA, kX44KtNmPerA);
  }
  drives[kCoralRoller] = VelocityDrive(
      plant.rotor(kCoralRoller), cmd.coral_roller_rps * kRollerGear,
      kRollerKvVPerRps, kRollerKpVPerRps, kRollerStatorLimitA, kX44KtNmPerA);
  drives[kAlgaeRoller] = VelocityDrive(
      plant.rotor(kAlgaeRoller), cmd.algae_roller_rps * kRollerGear,
      kRollerKvVPerRps, kRollerKpVPerRps, kRollerStatorLimitA, kX44KtNmPerA);
  drives[kFunnelRoller] = VelocityDrive(
      plant.rotor(kFunnelRoller), cmd.funnel_roller_rps * kFunnelGear,
      kRollerKvVPerRps, kRollerKpVPerRps, kRollerStatorLimitA, kX44KtNmPerA);
  drives[kIntakeRoller] = VelocityDrive(
      plant.rotor(kIntakeRoller), cmd.intake_roller_rps * kRollerGear,
      kRollerKvVPerRps, kRollerKpVPerRps, kRollerStatorLimitA, kX44KtNmPerA);
  return drives;
}

// Local WorldRules mirroring robot_physics_sim.toml's [[simulation.mujoco.manipulators]]
// contract (`coral_intake` hopper, `coral_roller` grasp, `algae_roller` grasp)
// using only public WorldRules / contact-filter APIs.
class ManipulatorTestRule final : public WorldRules {
 public:
  void Attach(const mjModel& model, mjData& data) override {
    robot_root_ = -1;
    for (int b = 1; b < model.nbody; ++b) {
      if (model.body_jntnum[b] > 0 &&
          model.jnt_type[model.body_jntadr[b]] == mjJNT_FREE) {
        const char* nm = mj_id2name(&model, mjOBJ_BODY, b);
        if (nm != nullptr &&
            std::string_view(nm).find("chassis") != std::string_view::npos) {
          robot_root_ = model.body_rootid[b];
          break;
        }
      }
    }
    if (robot_root_ <= 0) {
      throw std::invalid_argument("ManipulatorTestRule: robot root missing");
    }

    auto site = [&](const char* name) {
      const int id = mj_name2id(&model, mjOBJ_SITE, name);
      if (id < 0) {
        throw std::invalid_argument(std::string("missing site ") + name);
      }
      return id;
    };
    auto joint_qpos = [&](const char* name) {
      const int j = mj_name2id(&model, mjOBJ_JOINT, name);
      if (j < 0) {
        throw std::invalid_argument(std::string("missing joint ") + name);
      }
      return model.jnt_qposadr[j];
    };
    auto joint_dof = [&](const char* name) {
      const int j = mj_name2id(&model, mjOBJ_JOINT, name);
      if (j < 0) {
        throw std::invalid_argument(std::string("missing joint ") + name);
      }
      return model.jnt_dofadr[j];
    };

    intake_capture_site_ = site("intake_capture");
    funnel_slot_site_ = site("funnel_slot_0");
    funnel_handoff_site_ = site("funnel_handoff");
    intake_pivot_qpos_ = joint_qpos("intake_pivot_hinge");
    intake_roller_dof_ = joint_dof("intake_roller_hinge");
    funnel_roller_dof_ = joint_dof("funnel_roller_hinge");

    coral_capture_site_ = site("coral_capture");
    coral_hold_site_ = site("coral_hold");
    coral_eject_site_ = site("coral_eject");
    coral_roller_dof_ = joint_dof("coral_roller_hinge");

    algae_capture_site_ = site("algae_capture");
    algae_hold_site_ = site("algae_hold");
    algae_eject_site_ = site("algae_eject");
    algae_roller_dof_ = joint_dof("algae_roller_hinge");

    pieces_.clear();
    body_to_piece_.assign(static_cast<std::size_t>(model.nbody), -1);
    for (int b = 1; b < model.nbody; ++b) {
      if (model.body_rootid[b] == robot_root_ || model.body_jntnum[b] < 1) {
        continue;
      }
      const int j = model.body_jntadr[b];
      if (model.jnt_type[j] != mjJNT_FREE) continue;
      const char* raw = mj_id2name(&model, mjOBJ_BODY, b);
      const std::string_view nm = raw != nullptr ? std::string_view(raw) : "";
      const bool is_coral = nm.starts_with("coral_");
      const bool is_algae = nm.starts_with("algae_");
      if (!is_coral && !is_algae) continue;
      const int g = model.body_geomadr[b];
      body_to_piece_[static_cast<std::size_t>(b)] =
          static_cast<int>(pieces_.size());
      pieces_.push_back(Piece{
          .body = b,
          .geom = g,
          .qpos = model.jnt_qposadr[j],
          .dof = model.jnt_dofadr[j],
          .mass_kg = model.body_mass[b],
          .is_coral = is_coral,
      });
    }
    Reset(model, data, 0);
  }

  void Reset(const mjModel& model, mjData& data, uint64_t /*seed*/) override {
    for (const Piece& p : pieces_) {
      ClearGeomContactOverride(model, data, p.geom);
    }
    if (coral_grasp_ >= 0) {
      RemoveBodyPairContactIgnore(data, pieces_[coral_grasp_].body,
                                  model.site_bodyid[coral_hold_site_]);
    }
    if (algae_grasp_ >= 0) {
      RemoveBodyPairContactIgnore(data, pieces_[algae_grasp_].body,
                                  model.site_bodyid[algae_hold_site_]);
    }
    funnel_slot_ = -1;
    coral_grasp_ = -1;
    algae_grasp_ = -1;
    for (auto& p : pieces_) p.cooldown_until_step = 0;
    preloads_scanned_ = false;
  }

  bool IsBodyCarriedByRobot(int body_id) const noexcept override {
    if (body_id <= 0 ||
        static_cast<std::size_t>(body_id) >= body_to_piece_.size()) {
      return false;
    }
    const int idx = body_to_piece_[static_cast<std::size_t>(body_id)];
    return idx >= 0 &&
           (idx == funnel_slot_ || idx == coral_grasp_ || idx == algae_grasp_);
  }

  bool BeforeStep(mjModel& model, mjData& data, uint64_t step,
                  const MatchInput& /*input*/) override {
    if (!preloads_scanned_) {
      preloads_scanned_ = true;
      ClaimPreload(model, data);
    }
    if (funnel_slot_ >= 0) {
      const Piece& p = pieces_[static_cast<std::size_t>(funnel_slot_)];
      mjtNum* xfrc = data.xfrc_applied + 6 * p.body;
      xfrc[0] = -p.mass_kg * model.opt.gravity[0];
      xfrc[1] = -p.mass_kg * model.opt.gravity[1];
      xfrc[2] = -p.mass_kg * model.opt.gravity[2];
    }
    ApplyGraspBefore(model, data, coral_grasp_, coral_hold_site_,
                     coral_roller_dof_, 20.0, 400.0, 25.0,
                     /*eject_mps=*/2.2, coral_eject_site_, step);
    ApplyGraspBefore(model, data, algae_grasp_, algae_hold_site_,
                     algae_roller_dof_, 20.0, 450.0, 28.0,
                     /*eject_mps=*/4.8, algae_eject_site_, step);
    return true;
  }

  bool AfterStep(mjModel& model, mjData& data, uint64_t step,
                 const MatchInput& /*input*/) override {
    for (const Piece& p : pieces_) {
      std::fill_n(data.xfrc_applied + 6 * p.body, 6, 0.0);
    }

    if (funnel_slot_ >= 0) {
      const Piece& p = pieces_[static_cast<std::size_t>(funnel_slot_)];
      const mjtNum* spos = data.site_xpos + 3 * funnel_slot_site_;
      std::array<mjtNum, 6> svel{};
      mj_objectVelocity(&model, &data, mjOBJ_SITE, funnel_slot_site_,
                        svel.data(), 0);
      mjtNum* qp = data.qpos + p.qpos;
      mjtNum* qv = data.qvel + p.dof;
      qp[0] = spos[0];
      qp[1] = spos[1];
      qp[2] = spos[2];
      qv[0] = svel[3];
      qv[1] = svel[4];
      qv[2] = svel[5];
      qv[3] = qv[4] = qv[5] = 0.0;

      if (data.qvel[funnel_roller_dof_] >= 15.0) {
        const mjtNum* rpos = data.site_xpos + 3 * funnel_handoff_site_;
        const mjtNum* rmat = data.site_xmat + 9 * funnel_handoff_site_;
        std::array<mjtNum, 6> rvel{};
        mj_objectVelocity(&model, &data, mjOBJ_SITE, funnel_handoff_site_,
                          rvel.data(), 0);
        ClearGeomContactOverride(model, data, p.geom);
        qp[0] = rpos[0];
        qp[1] = rpos[1];
        qp[2] = rpos[2];
        qv[0] = rvel[3] + 1.6 * rmat[0];
        qv[1] = rvel[4] + 1.6 * rmat[3];
        qv[2] = rvel[5] + 1.6 * rmat[6];
        qv[3] = qv[4] = qv[5] = 0.0;
        funnel_slot_ = -1;
      }
    } else {
      const double gate = data.qpos[intake_pivot_qpos_];
      if (gate >= 0.80 && gate <= 1.50 &&
          data.qvel[intake_roller_dof_] >= 20.0) {
        for (std::size_t i = 0; i < pieces_.size(); ++i) {
          Piece& p = pieces_[i];
          if (!p.is_coral || static_cast<int>(i) == coral_grasp_ ||
              step < p.cooldown_until_step) {
            continue;
          }
          if (InsideBox(model, data, intake_capture_site_,
                        data.qpos + p.qpos)) {
            funnel_slot_ = static_cast<int>(i);
            SetGeomContactOverride(model, data, p.geom, 0, 0);
            break;
          }
        }
      }
    }

    StepGraspAfter(model, data, coral_grasp_, coral_capture_site_,
                   coral_hold_site_, coral_eject_site_, coral_roller_dof_,
                   /*min_radps=*/15.0, /*eject_radps=*/20.0,
                   /*eject_mps=*/2.2, /*want_coral=*/true, step);
    StepGraspAfter(model, data, algae_grasp_, algae_capture_site_,
                   algae_hold_site_, algae_eject_site_, algae_roller_dof_,
                   /*min_radps=*/15.0, /*eject_radps=*/20.0,
                   /*eject_mps=*/4.8, /*want_coral=*/false, step);
    return true;
  }

  std::string_view failure() const override { return {}; }
  int funnel_slot() const { return funnel_slot_; }
  int coral_grasp() const { return coral_grasp_; }
  int algae_grasp() const { return algae_grasp_; }

 private:
  struct Piece {
    int body{-1};
    int geom{-1};
    int qpos{-1};
    int dof{-1};
    double mass_kg{0.0};
    bool is_coral{true};
    uint64_t cooldown_until_step{0};
  };

  static bool InsideBox(const mjModel& m, const mjData& d, int site,
                        const mjtNum* point) noexcept {
    const mjtNum* orig = d.site_xpos + 3 * site;
    const mjtNum* mat = d.site_xmat + 9 * site;
    const mjtNum* half = m.site_size + 3 * site;
    const double dx = point[0] - orig[0];
    const double dy = point[1] - orig[1];
    const double dz = point[2] - orig[2];
    for (int k = 0; k < 3; ++k) {
      const double local = mat[k] * dx + mat[3 + k] * dy + mat[6 + k] * dz;
      if (!(std::fabs(local) <= half[k])) return false;
    }
    return true;
  }

  void ClaimPreload(const mjModel& model, mjData& data) noexcept {
    const mjtNum* spos = data.site_xpos + 3 * funnel_slot_site_;
    int best = -1;
    double best_d2 = 0.25 * 0.25;
    for (std::size_t i = 0; i < pieces_.size(); ++i) {
      if (!pieces_[i].is_coral) continue;
      const mjtNum* qp = data.qpos + pieces_[i].qpos;
      const double dx = qp[0] - spos[0];
      const double dy = qp[1] - spos[1];
      const double dz = qp[2] - spos[2];
      const double d2 = dx * dx + dy * dy + dz * dz;
      if (d2 < best_d2) {
        best_d2 = d2;
        best = static_cast<int>(i);
      }
    }
    if (best >= 0) {
      funnel_slot_ = best;
      SetGeomContactOverride(model, data, pieces_[best].geom, 0, 0);
    }
  }

  void ApplyGraspBefore(const mjModel& model, mjData& data, int& grasp_idx,
                        int hold_site, int roller_dof, double eject_radps,
                        double kp, double kd, double eject_mps, int eject_site,
                        uint64_t step) noexcept {
    if (grasp_idx < 0) return;
    Piece& p = pieces_[static_cast<std::size_t>(grasp_idx)];
    if (data.qvel[roller_dof] <= -eject_radps) {
      ReleaseGrasp(model, data, grasp_idx, hold_site, eject_site, eject_mps,
                   step);
      return;
    }
    const mjtNum* hpos = data.site_xpos + 3 * hold_site;
    const mjtNum* ppos = data.xpos + 3 * p.body;
    std::array<mjtNum, 6> hvel{};
    std::array<mjtNum, 6> pvel{};
    mj_objectVelocity(&model, &data, mjOBJ_SITE, hold_site, hvel.data(), 0);
    mj_objectVelocity(&model, &data, mjOBJ_XBODY, p.body, pvel.data(), 0);
    mjtNum* xfrc = data.xfrc_applied + 6 * p.body;
    for (int k = 0; k < 3; ++k) {
      const double ff = -p.mass_kg * model.opt.gravity[k];
      const double pd =
          kp * (hpos[k] - ppos[k]) + kd * (hvel[3 + k] - pvel[3 + k]);
      xfrc[k] = ff + pd;
    }
  }

  void StepGraspAfter(const mjModel& model, mjData& data, int& grasp_idx,
                      int capture_site, int hold_site, int eject_site,
                      int roller_dof, double min_radps, double eject_radps,
                      double eject_mps, bool want_coral,
                      uint64_t step) noexcept {
    if (grasp_idx >= 0) {
      if (data.qvel[roller_dof] <= -eject_radps) {
        ReleaseGrasp(model, data, grasp_idx, hold_site, eject_site, eject_mps,
                     step);
      }
      return;
    }
    if (data.qvel[roller_dof] < min_radps) return;
    for (std::size_t i = 0; i < pieces_.size(); ++i) {
      Piece& p = pieces_[i];
      if (p.is_coral != want_coral || static_cast<int>(i) == funnel_slot_ ||
          step < p.cooldown_until_step) {
        continue;
      }
      if (InsideBox(model, data, capture_site, data.qpos + p.qpos)) {
        grasp_idx = static_cast<int>(i);
        AddBodyPairContactIgnore(data, p.body, model.site_bodyid[hold_site]);
        break;
      }
    }
  }

  void ReleaseGrasp(const mjModel& model, mjData& data, int& grasp_idx,
                    int hold_site, int eject_site, double eject_mps,
                    uint64_t step) noexcept {
    Piece& p = pieces_[static_cast<std::size_t>(grasp_idx)];
    RemoveBodyPairContactIgnore(data, p.body, model.site_bodyid[hold_site]);
    ClearGeomContactOverride(model, data, p.geom);
    const mjtNum* emat = data.site_xmat + 9 * eject_site;
    mjtNum* qv = data.qvel + p.dof;
    qv[0] += eject_mps * emat[0];
    qv[1] += eject_mps * emat[3];
    qv[2] += eject_mps * emat[6];
    p.cooldown_until_step =
        step + static_cast<uint64_t>(std::lround(0.35 / model.opt.timestep));
    grasp_idx = -1;
  }

  int robot_root_{-1};
  int intake_capture_site_{-1};
  int funnel_slot_site_{-1};
  int funnel_handoff_site_{-1};
  int intake_pivot_qpos_{-1};
  int intake_roller_dof_{-1};
  int funnel_roller_dof_{-1};

  int coral_capture_site_{-1};
  int coral_hold_site_{-1};
  int coral_eject_site_{-1};
  int coral_roller_dof_{-1};

  int algae_capture_site_{-1};
  int algae_hold_site_{-1};
  int algae_eject_site_{-1};
  int algae_roller_dof_{-1};

  int funnel_slot_{-1};
  int coral_grasp_{-1};
  int algae_grasp_{-1};
  bool preloads_scanned_{false};
  std::vector<Piece> pieces_;
  std::vector<int> body_to_piece_;
};

std::unique_ptr<MujocoPlant> MakeRobotOnField(double start_x_m,
                                              double start_y_m,
                                              double start_yaw_rad,
                                              bool sleeping = true) {
  InstallMujocoProcessHandlers();
  const auto motors = RobotMotors();
  const auto inputs = RobotInputs();
  PlantModel model;
  model.field_xml = FieldXml();
  model.robot_xml = RobotXml();
  model.start_x_m = start_x_m;
  model.start_y_m = start_y_m;
  model.start_yaw_rad = start_yaw_rad;
  model.sleeping = sleeping;
  auto plant = MakePlant(model, motors);
  std::array<bool, kMotorCount> owned{};
  hardware::ConfigError error{};
  if (!plant->Bind(motors, inputs, owned, error)) {
    throw std::runtime_error(hardware::FormatConfigError(error));
  }
  for (std::size_t i = 0; i < owned.size(); ++i) {
    if (!owned[i]) {
      throw std::runtime_error("motor " + std::string(motors[i].name) +
                               " not owned");
    }
  }
  return plant;
}

void StepTicks(MujocoPlant& plant, int substeps, int& step, int count,
               Mode mode, const PoseCmd& cmd) {
  for (int i = 0; i < count; ++i) {
    MatchInput input;
    input.mode = mode;
    input.enabled = true;
    input.scheduled = true;
    input.schedule_us = static_cast<uint64_t>(step) * kStepUs;
    plant.SetMatchInput(input);
    const auto drives = ComputeDrives(plant, cmd);
    ASSERT_TRUE(plant.Step(substeps, drives)) << plant.failure();
    ++step;
  }
}

void DriveToFieldPose(MujocoPlant& plant, int substeps, int& step, Mode mode,
                      double target_x_m, double target_y_m,
                      double target_yaw_rad, const PoseCmd& base_cmd,
                      int max_ticks = 600, double pos_tol_m = 0.06,
                      double yaw_tol_rad = 0.05) {
  for (int i = 0; i < max_ticks; ++i) {
    const auto ch = plant.chassis();
    ASSERT_TRUE(ch.has_value());
    const double dx = target_x_m - ch->x_m;
    const double dy = target_y_m - ch->y_m;
    const double dyaw = std::remainder(target_yaw_rad - ch->yaw_rad, kTau);
    const double dist = std::hypot(dx, dy);
    if (dist <= pos_tol_m && std::fabs(dyaw) <= yaw_tol_rad &&
        std::hypot(ch->vx_mps, ch->vy_mps) <= 0.15) {
      break;
    }
    const double vx_f = std::clamp(3.0 * dx, -2.5, 2.5);
    const double vy_f = std::clamp(3.0 * dy, -2.5, 2.5);
    const double c = std::cos(ch->yaw_rad);
    const double s = std::sin(ch->yaw_rad);
    PoseCmd cmd = base_cmd;
    cmd.vx_robot_mps = c * vx_f + s * vy_f;
    cmd.vy_robot_mps = -s * vx_f + c * vy_f;
    cmd.omega_radps = std::clamp(4.0 * dyaw, -4.0, 4.0);
    StepTicks(plant, substeps, step, 1, mode, cmd);
  }
}

void RunHandoffSequence(MujocoPlant& plant, ManipulatorTestRule& manip,
                        int substeps, int& step, Mode mode) {
  StepTicks(plant, substeps, step, 140, mode, kPoseHandoff);
  PoseCmd feed = kPoseHandoff;
  feed.funnel_roller_rps = 12.0;
  feed.coral_roller_rps = 12.0;
  for (int i = 0; i < 160 && manip.coral_grasp() < 0; ++i) {
    StepTicks(plant, substeps, step, 1, mode, feed);
  }
}

// REQ-R2, REQ-R3: Preload Coral (coral_06) claimed in coral_intake funnel ->
// handoff to coral_roller -> elevate/wrist to CORAL_L4 -> eject -> settles and
// scores on Blue Reef L4 branch (7 pts in Auto).
TEST(FullGame2025, PreloadHandoffAndCoralL4ScoresOnBlueReef) {
  auto plant = MakeRobotOnField(5.80, 3.861, std::numbers::pi);
  const int substeps = SubstepsPerTick(*plant);
  ManipulatorTestRule manip;
  auto rules = MakeReefscape2025Rules(GameOptions{1});
  plant->AddRules(manip);
  plant->AddRules(*rules);

  int step = 0;
  StepTicks(*plant, substeps, step, 2, Mode::kAutonomous, kPoseStow);
  EXPECT_GE(manip.funnel_slot(), 0) << "preload coral_06 not claimed in funnel";
  EXPECT_TRUE(plant->input_closed(kFunnelBeam))
      << "funnel_beam did not break on preload";

  RunHandoffSequence(*plant, manip, substeps, step, Mode::kAutonomous);
  ASSERT_GE(manip.coral_grasp(), 0)
      << "coral_roller failed to grasp preload at HANDOFF";
  StepTicks(*plant, substeps, step, 40, Mode::kAutonomous, kPoseHandoff);
  EXPECT_TRUE(plant->input_closed(kCoralBeam))
      << "coral_beam did not break after handoff";

  StepTicks(*plant, substeps, step, 220, Mode::kAutonomous, kPoseCoralL4);
  PoseCmd eject = kPoseCoralL4;
  eject.coral_roller_rps = -16.0;
  StepTicks(*plant, substeps, step, 80, Mode::kAutonomous, eject);
  EXPECT_LT(manip.coral_grasp(), 0)
      << "coral_roller did not release Coral on eject";

  StepTicks(*plant, substeps, step, 240, Mode::kAutonomous, kPoseCoralL4);
  const auto snap = rules->reefscape_match_snapshot();
  EXPECT_GE(snap.blue_coral_l4_count, 1u)
      << "ejected Coral did not score on Blue Reef L4";
  EXPECT_GE(rules->match_state().blue_points_count(), 7u);
}

// REQ-R2, REQ-R3: Ground Coral intake (intake_pivot_hinge deployed) captures
// staged ground Coral -> handoff -> L4 score, and Coral Station reserve feed
// is captured in CORAL_STATION pose -> handoff/score.
TEST(FullGame2025, GroundCoralIntakeAndCoralStationReserveIntake) {
  // Part A: Ground Coral intake on Blue mark Coral (1.219, 4.026) -> drive to
  // Blue Reef L4 (5.80, 4.191, pi) -> score! Spawn at (0.55, 4.026, pi) so
  // the intake (-X_robot) sweeps +X directly onto coral_01 without hitting
  // algae_13 (1.570, 4.026) first, and preload ejects harmlessly toward x=0.
  {
    auto plant = MakeRobotOnField(0.55, 4.026, std::numbers::pi);
    const int substeps = SubstepsPerTick(*plant);
    ManipulatorTestRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{2});
    plant->AddRules(manip);
    plant->AddRules(*rules);

    int step = 0;
    RunHandoffSequence(*plant, manip, substeps, step, Mode::kTeleop);
    ASSERT_GE(manip.coral_grasp(), 0);
    PoseCmd eject_pre = kPoseStow;
    eject_pre.coral_roller_rps = -16.0;
    StepTicks(*plant, substeps, step, 80, Mode::kTeleop, eject_pre);
    ASSERT_LT(manip.coral_grasp(), 0);

    PoseCmd intake_drive = kPoseStow;
    intake_drive.intake_pivot_rad = 1.45;
    intake_drive.intake_roller_rps = 24.0;
    StepTicks(*plant, substeps, step, 60, Mode::kTeleop, intake_drive);
    intake_drive.vx_robot_mps = -1.2;
    for (int i = 0; i < 220 && manip.funnel_slot() < 0; ++i) {
      StepTicks(*plant, substeps, step, 1, Mode::kTeleop, intake_drive);
    }
    ASSERT_GE(manip.funnel_slot(), 0)
        << "ground intake did not capture mark Coral";
    RunHandoffSequence(*plant, manip, substeps, step, Mode::kTeleop);
    ASSERT_GE(manip.coral_grasp(), 0)
        << "ground Coral handoff to coral_roller failed";

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 4.49, 2.00,
                     std::numbers::pi, kPoseStow, 600, 0.15, 0.25);
    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 6.35, 4.191,
                     std::numbers::pi, kPoseStow, 600, 0.12, 0.15);
    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 5.80, 4.191,
                     std::numbers::pi, kPoseCoralL4, 600);
    StepTicks(*plant, substeps, step, 140, Mode::kTeleop, kPoseCoralL4);
    PoseCmd eject = kPoseCoralL4;
    eject.coral_roller_rps = -16.0;
    StepTicks(*plant, substeps, step, 80, Mode::kTeleop, eject);
    StepTicks(*plant, substeps, step, 240, Mode::kTeleop, kPoseCoralL4);
    EXPECT_GE(rules->reefscape_match_snapshot().blue_coral_l4_count, 1u)
        << "ground-intaked Coral did not score on Blue Reef L4";
  }

  // Part B: Coral Station reserve intake at Blue Coral Station 12 (1.15, 1.06, 0.942478).
  {
    auto plant = MakeRobotOnField(1.15, 1.06, 0.942478);
    const int substeps = SubstepsPerTick(*plant);
    ManipulatorTestRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{3});
    plant->AddRules(manip);
    plant->AddRules(*rules);

    int step = 0;
    RunHandoffSequence(*plant, manip, substeps, step, Mode::kTeleop);
    ASSERT_GE(manip.coral_grasp(), 0);
    PoseCmd eject_pre = kPoseStow;
    eject_pre.coral_roller_rps = -16.0;
    StepTicks(*plant, substeps, step, 80, Mode::kTeleop, eject_pre);

    PoseCmd station = kPoseCoralStation;
    station.coral_roller_rps = 12.0;
    for (int i = 0; i < 400 && manip.coral_grasp() < 0; ++i) {
      StepTicks(*plant, substeps, step, 1, Mode::kTeleop, station);
    }
    EXPECT_GE(manip.coral_grasp(), 0)
        << "coral_roller did not capture reserve Coral from Blue Coral Station 12";
  }
}

// REQ-R2, REQ-R3: Strip Reef Algae off Blue Reef L3 cradle -> drive & score
// into Blue Processor (6 pts), and strip Reef L2 Algae -> drive & score into
// Blue Barge Net (4 pts).
TEST(FullGame2025, ReefAlgaeStripScoresInBlueProcessorAndBargeNet) {
  // Part A: Strip Blue Reef face 3 L3 Algae -> drive to Blue Processor -> score 6 pts.
  {
    auto plant = MakeRobotOnField(5.85, 4.026, std::numbers::pi);
    const int substeps = SubstepsPerTick(*plant);
    ManipulatorTestRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{4});
    plant->AddRules(manip);
    plant->AddRules(*rules);

    int step = 0;
    PoseCmd strip = kPoseAlgaeReefL3;
    strip.algae_roller_rps = 14.0;
    for (int i = 0; i < 240 && manip.algae_grasp() < 0; ++i) {
      StepTicks(*plant, substeps, step, 1, Mode::kTeleop, strip);
    }
    ASSERT_GE(manip.algae_grasp(), 0)
        << "algae_roller failed to strip Reef L3 Algae";
    StepTicks(*plant, substeps, step, 40, Mode::kTeleop, kPoseAlgaeReefL3);
    EXPECT_TRUE(plant->input_closed(kAlgaeBeam))
        << "algae_beam did not break on Reef Algae";

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 6.35, 4.026,
                     std::numbers::pi, kPoseAlgaeReefL3, 250, 0.12, 0.15);
    EXPECT_GE(rules->reefscape_match_snapshot().blue_reef_algae_stripped_count,
              1u);

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 5.988, 1.15,
                     -0.5 * std::numbers::pi, kPoseAlgaeProcessor, 500, 0.10,
                     0.08);
    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 5.988, 0.55,
                     -0.5 * std::numbers::pi, kPoseAlgaeProcessor, 300, 0.05,
                     0.04);

    PoseCmd eject = kPoseAlgaeProcessor;
    eject.algae_roller_rps = -20.0;
    StepTicks(*plant, substeps, step, 40, Mode::kTeleop, eject);
    EXPECT_LT(manip.algae_grasp(), 0);
    StepTicks(*plant, substeps, step, 120, Mode::kTeleop, kPoseAlgaeProcessor);

    const auto snap = rules->reefscape_match_snapshot();
    EXPECT_EQ(snap.blue_processor_count, 1u)
        << "Algae did not score in Blue Processor";
    EXPECT_EQ(rules->match_state().blue_points_count(), 6u);
  }

  // Part B: Strip Blue Reef face 0 L2 Algae -> drive to Blue Barge Net -> score 4 pts.
  {
    auto plant = MakeRobotOnField(3.124, 4.026, 0.0);
    const int substeps = SubstepsPerTick(*plant);
    ManipulatorTestRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{5});
    plant->AddRules(manip);
    plant->AddRules(*rules);

    int step = 0;
    PoseCmd strip = kPoseAlgaeReefL2;
    strip.algae_roller_rps = 14.0;
    for (int i = 0; i < 240 && manip.algae_grasp() < 0; ++i) {
      StepTicks(*plant, substeps, step, 1, Mode::kTeleop, strip);
    }
    ASSERT_GE(manip.algae_grasp(), 0)
        << "algae_roller failed to strip Blue Reef face 0 L2 Algae";

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 2.60, 2.00, 0.0,
                     kPoseAlgaeReefL2, 400, 0.15, 0.15);
    EXPECT_GE(rules->reefscape_match_snapshot().blue_reef_algae_stripped_count,
              1u);

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 7.75, 2.00, 0.0,
                     kPoseAlgaeBarge, 600, 0.06, 0.04);
    StepTicks(*plant, substeps, step, 120, Mode::kTeleop, kPoseAlgaeBarge);

    PoseCmd eject = kPoseAlgaeBarge;
    eject.algae_roller_rps = -20.0;
    StepTicks(*plant, substeps, step, 40, Mode::kTeleop, eject);
    EXPECT_LT(manip.algae_grasp(), 0);
    StepTicks(*plant, substeps, step, 160, Mode::kTeleop, kPoseAlgaeBarge);

    const auto snap = rules->reefscape_match_snapshot();
    EXPECT_EQ(snap.blue_barge_count, 1u)
        << "Algae did not score in Blue Barge Net";
    EXPECT_EQ(rules->match_state().blue_points_count(), 4u);
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
