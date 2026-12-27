// REQ-R2, REQ-R3, REQ-DEV-38, REQ-DEV-62: 2910 Spectre's intake cycle on the
// 2025 field, with nothing but contact between the rollers and the pieces. The
// arm, wheels and rollers are driven through the plant's motors, the four
// CANranges read its rangefinders, and the control law is IntakeController, the
// one the end_effector node runs.
//
// The sweeps (GroundCoral, ReefBranch) are the seed of a training harness: a
// scenario is one struct, and Spectre steps the robot by IntakeMode, arm pose
// and chassis goal.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "end_effector/intake_controller.h"
#include "main_processor/simulation/reefscape_2025/rules.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {
namespace {

using end_effector::IntakeController;
using end_effector::IntakeMode;
using end_effector::IntakeOutput;
using end_effector::IntakeSensors;
using hardware::sim::PlantDrive;
using hardware::sim::PlantInput;
using hardware::sim::PlantMotor;
using hardware::sim::PlantRotor;
using Mode = MatchInput::Mode;

constexpr double kTau = 2.0 * std::numbers::pi;
constexpr double kMPerIn = 0.0254;
constexpr double kRadPerDeg = std::numbers::pi / 180.0;
constexpr double kBatteryV = 12.0;

// Motor datasheet points at 12 V (WCP Kraken X60 and X44).
struct MotorCurve {
  double stall_nm;
  double stall_a;
  double free_rps;
  double free_a;
  constexpr double kt() const { return stall_nm / stall_a; }
  constexpr double ohm() const { return kBatteryV / stall_a; }
  constexpr double ke() const {
    return (kBatteryV - free_a * ohm()) / (free_rps * kTau);
  }
  constexpr double drag() const { return kt() * free_a / (free_rps * kTau); }
};
constexpr MotorCurve kX60{7.09, 366.0, 100.0, 2.0};
constexpr MotorCurve kX44{4.05, 275.0, 125.5, 1.4};

// configuration/subsystems/*.toml: gearing, limits, gains and profiles.
constexpr double kDriveGear = 7.03125;
constexpr double kSteerGear = 33.444;
constexpr double kShoulderGear = 120.833333;
constexpr double kExtensionGear = 2.507;
constexpr double kExtensionMPerRot = 0.16;
constexpr double kWristGear = 55.709877;
constexpr double kTopRollerGear = 7.111111;
constexpr double kSideRollerGear = 9.523810;
constexpr double kWheelRadiusM = 0.04953;
constexpr double kModuleXM = 0.288925;
constexpr double kModuleYM = 0.263525;
constexpr double kArmStatorA = 80.0;
constexpr double kDriveStatorA = 80.0;
constexpr double kSteerStatorA = 40.0;
constexpr double kRollerStatorA = 100.0;
constexpr double kRollerSupplyA = 30.0;
constexpr double kRollerHoldKp = 25.0;
constexpr double kRollerHoldKd = 0.08;
constexpr double kRollerHoldLatchMaxRps = 0.5;
// end_effector.toml: back, front, front left, front right.
constexpr std::array<double, 4> kRangeDetectM = {0.05, 0.07, 0.07, 0.07};
constexpr double kRangeHysteresisM = 0.01;

constexpr double kPhysicsStepS = 0.0025;
constexpr int kStepsPerIntakeTick = 4;  // the node's 10 ms

// Blue Reef: centre to a face, and 2910's tag-to-robot-centre standoffs.
constexpr double kReefFaceM = 0.8315;
constexpr double kReefStandoffM = 22.0 * kMPerIn;
constexpr double kPieceDebounceS = 0.04;  // superstructure.toml
// The model's Coral goes over the L4 pipe from 19.5 to 22 in; 2910 used 22 in.
constexpr double kL4StandoffM = 21.5 * kMPerIn;
constexpr double kL1StandoffM = 21.0 * kMPerIn;
// 2910 took both at 18 in, hard enough in to press the ball into the pipes. The
// model's rigid ball does the same at L2; at L3 a long push nearer than 20 in
// seats it crooked and it is dropped on the way.
constexpr double kAlgaeL2StandoffM = 18.0 * kMPerIn;
constexpr double kAlgaeL3StandoffM = 20.0 * kMPerIn;
constexpr double kL1LateralM = 9.0 * kMPerIn;
constexpr double kApproachM = 0.5;
constexpr double kPreloadXM = 1.6241;

enum MotorIndex : std::size_t {
  kBackLeftDrive,
  kBackLeftSteer,
  kBackRightDrive,
  kBackRightSteer,
  kFrontLeftDrive,
  kFrontLeftSteer,
  kFrontRightDrive,
  kFrontRightSteer,
  kShoulderLeader,
  kShoulderFollower,
  kExtensionLeader,
  kExtensionFollower,
  kWrist,
  kIntakeTop,
  kIntakeLeft,
  kIntakeRight,
  kMotorCount,
};
enum RangeIndex : std::size_t {
  kBack,
  kFront,
  kFrontLeft,
  kFrontRight,
  kRangeCount,
};

PlantMotor MakeMotor(std::string_view name, const MotorCurve& c, double gear) {
  return PlantMotor{
      .name = name,
      .gear = gear,
      .torque_constant_nm_per_a = c.kt(),
      .back_emf_v_per_radps = c.ke(),
      .resistance_ohm = c.ohm(),
      .no_load_damping_nm_per_radps = c.drag(),
  };
}

std::array<PlantMotor, kMotorCount> RobotMotors() {
  return {{
      MakeMotor("back_left_drive", kX60, kDriveGear),
      MakeMotor("back_left_steer", kX44, kSteerGear),
      MakeMotor("back_right_drive", kX60, kDriveGear),
      MakeMotor("back_right_steer", kX44, kSteerGear),
      MakeMotor("front_left_drive", kX60, kDriveGear),
      MakeMotor("front_left_steer", kX44, kSteerGear),
      MakeMotor("front_right_drive", kX60, kDriveGear),
      MakeMotor("front_right_steer", kX44, kSteerGear),
      MakeMotor("shoulder_leader", kX60, kShoulderGear),
      MakeMotor("shoulder_follower", kX60, kShoulderGear),
      MakeMotor("extension_leader", kX60, kExtensionGear),
      MakeMotor("extension_follower", kX60, kExtensionGear),
      MakeMotor("wrist_motor", kX44, kWristGear),
      MakeMotor("intake_top", kX60, kTopRollerGear),
      MakeMotor("intake_left", kX44, kSideRollerGear),
      MakeMotor("intake_right", kX44, kSideRollerGear),
  }};
}

constexpr std::array<PlantInput, kRangeCount> kRanges = {{
    {.input = "coral_back", .sensor = "coral_back", .ranging = true},
    {.input = "coral_front", .sensor = "coral_front", .ranging = true},
    {.input = "coral_front_left",
     .sensor = "coral_front_left",
     .ranging = true},
    {.input = "coral_front_right",
     .sensor = "coral_front_right",
     .ranging = true},
}};

// Current at `volts` under the stator limit and, when given, the supply limit
// (battery power = supply current x 12 V), as a torque bound.
PlantDrive LimitedDrive(double volts, const MotorCurve& c,
                        const PlantRotor& rotor, double stator_a,
                        std::optional<double> supply_a = std::nullopt) {
  volts = std::clamp(volts, -kBatteryV, kBatteryV);
  double limit_a = stator_a;
  const double emf_v = c.ke() * rotor.velocity_rps * kTau;
  const double current_a = (volts - emf_v) / c.ohm();
  if (supply_a.has_value()) {
    const double power_w = kBatteryV * *supply_a;
    if (current_a * (emf_v + current_a * c.ohm()) > power_w) {
      const double along_v = std::copysign(1.0, current_a) * emf_v;
      limit_a = std::min(
          limit_a,
          (-along_v + std::sqrt(emf_v * emf_v + 4.0 * c.ohm() * power_w)) /
              (2.0 * c.ohm()));
    }
  }
  return PlantDrive{.volts = volts,
                    .back_emf = true,
                    .min_torque_nm = -limit_a * c.kt(),
                    .max_torque_nm = limit_a * c.kt()};
}

// What the battery supplies while `volts` drives the motor.
double SupplyCurrentA(double volts, const MotorCurve& c,
                      const PlantRotor& rotor) {
  const double emf_v = c.ke() * rotor.velocity_rps * kTau;
  return volts * (volts - emf_v) / (c.ohm() * kBatteryV);
}

struct ArmPose {
  double shoulder_rad{0.0};
  double extension_m{0.0};
  double wrist_rad{0.0};
};

ArmPose Pose(const std::string& name) {
  static const toml::table params = config::detail::ParseTomlFile(
      talos::testing::RunfileFromEnv("ROBOT_PARAMS"));
  const auto pose = params.at_path("kinematics.poses." + name);
  return {pose["shoulder_rad"].value<double>().value(),
          pose["extension_m"].value<double>().value(),
          pose["wrist_rad"].value<double>().value()};
}

// A motor's own motion profile (TalonFX Motion Magic), in mechanism units.
struct Profile {
  double cruise;
  double accel;
  double position{0.0};
  double velocity{0.0};

  void Step(double goal) {
    const double error = goal - position;
    const double want = std::copysign(
        std::min(cruise, std::sqrt(2.0 * accel * std::fabs(error))), error);
    const double dv = accel * kPhysicsStepS;
    velocity += std::clamp(want - velocity, -dv, dv);
    if (std::fabs(error) <= std::fabs(velocity * kPhysicsStepS) + 1e-6) {
      position = goal;
      velocity = 0.0;
    } else {
      position += velocity * kPhysicsStepS;
    }
  }
};

struct FieldPose {
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};

  // `forward_m` along the robot's heading, `left_m` to its left.
  FieldPose Offset(double forward_m, double left_m = 0.0) const {
    return {x_m + std::cos(yaw_rad) * forward_m - std::sin(yaw_rad) * left_m,
            y_m + std::sin(yaw_rad) * forward_m + std::cos(yaw_rad) * left_m,
            yaw_rad};
  }
};

int Id(const mjModel& m, mjtObj type, const std::string& name) {
  const int id = mj_name2id(&m, type, name.c_str());
  if (id < 0) throw std::invalid_argument("no element '" + name + "'");
  return id;
}

std::string Numbered(const char* prefix, int index) {
  return std::string(prefix) + (index < 10 ? "0" : "") + std::to_string(index);
}

// Moves pieces before the next step.
class Placer final : public WorldRules {
 public:
  void Attach(const mjModel_& /*model*/, mjData_& /*data*/) override {}
  bool BeforeStep(mjModel_& model, mjData_& data, uint64_t /*step*/,
                  const MatchInput& /*input*/) override {
    for (const auto& [body, qpos] : moves_) {
      const int joint = model.body_jntadr[body];
      std::copy(qpos.begin(), qpos.end(), data.qpos + model.jnt_qposadr[joint]);
      std::fill_n(data.qvel + model.jnt_dofadr[joint], 6, 0.0);
    }
    moves_.clear();
    return true;
  }
  bool AfterStep(mjModel_& /*model*/, mjData_& /*data*/, uint64_t /*step*/,
                 const MatchInput& /*input*/) override {
    return true;
  }
  std::string_view failure() const override { return {}; }

  // The body's local z (a Coral's axis) points along `axis`.
  void Move(int body, const std::array<double, 3>& pos,
            const std::array<double, 3>& axis = {0.0, 0.0, 1.0}) {
    std::array<double, 7> qpos{pos[0], pos[1], pos[2]};
    mju_quatZ2Vec(qpos.data() + 3, axis.data());
    moves_.emplace_back(body, qpos);
  }
  void MoveTo(int body, const std::array<double, 7>& qpos) {
    moves_.emplace_back(body, qpos);
  }

 private:
  std::vector<std::pair<int, std::array<double, 7>>> moves_;
};

// The whole robot on the field, holding a preloaded Coral (coral_06).
class Spectre {
 public:
  explicit Spectre(const FieldPose& start, Mode period = Mode::kAutonomous)
      : goal_{start}, period_{period} {
    InstallMujocoProcessHandlers();
    PlantModel model;
    model.field_xml = talos::testing::RunfileFromEnv("FIELD_XML");
    model.robot_xml = talos::testing::RunfileFromEnv("ROBOT_XML");
    model.start_x_m = start.x_m;
    model.start_y_m = start.y_m;
    model.start_yaw_rad = start.yaw_rad;
    const auto motors = RobotMotors();
    plant_ = MakePlant(model, motors);
    std::array<bool, kMotorCount> owned{};
    hardware::ConfigError error{};
    if (!plant_->Bind(motors, kRanges, owned, error)) {
      throw std::runtime_error(hardware::FormatConfigError(error));
    }
    if (!std::ranges::all_of(owned, std::identity{})) {
      throw std::runtime_error("the model does not drive every motor");
    }
    rules_ = MakeReefscape2025Rules(GameOptions{1});
    plant_->AddRules(placer_);
    plant_->AddRules(*rules_);
  }

  void Arm(const std::string& pose) { arm_ = Pose(pose); }
  void Arm(const ArmPose& pose) { arm_ = pose; }
  void Intake(IntakeMode mode) { mode_ = mode; }
  void DriveTo(const FieldPose& goal, double max_speed_mps = 1.5) {
    goal_ = goal;
    max_speed_mps_ = max_speed_mps;
  }

  // Steps until `done` (when given) or for `duration_s`; true when done, or
  // when there was no condition.
  bool Run(double duration_s, const std::function<bool()>& done = nullptr) {
    const int steps = static_cast<int>(std::lround(duration_s / kPhysicsStepS));
    for (int i = 0; i < steps; ++i) {
      Step();
      if (done && done()) return true;
    }
    return !done;
  }

  void ClearAlgaeFromReefs() {
    // Beside the Blue wall, clear of every scenario here.
    for (int k = 0; k < 12; ++k) {
      placer_.Move(Id(m(), mjOBJ_BODY, Numbered("algae_", k)),
                   {8.0, -1.5 + 0.45 * (k % 6), 0.21 + 0.45 * (k / 6)});
    }
  }
  // Follows a Coral already on the field in place of the preload, which goes
  // away.
  void FollowCoral(const std::string& name) {
    PlaceCoral({5.0, -3.0, 0.0575}, {1.0, 0.0, 0.0});
    coral_name_ = name;
  }
  void PlaceCoral(const std::array<double, 3>& pos,
                  const std::array<double, 3>& axis) {
    placer_.Move(coral(), pos, axis);
  }
  // Turns the preloaded Coral about its own axis, where it lies.
  // `pos` and `axis` in the wrist's frame.
  void PlaceCoralInClaw(const std::array<mjtNum, 3>& pos,
                        const std::array<mjtNum, 3>& axis) {
    const int wrist = Id(m(), mjOBJ_BODY, "wrist");
    std::array<mjtNum, 3> world{};
    std::array<mjtNum, 3> world_axis{};
    mju_mulMatVec3(world.data(), d().xmat + 9 * wrist, pos.data());
    mju_addTo3(world.data(), d().xpos + 3 * wrist);
    mju_mulMatVec3(world_axis.data(), d().xmat + 9 * wrist, axis.data());
    PlaceCoral(world, world_axis);
  }
  void RollCoral(double angle_rad) {
    const mjtNum* now = d().qpos + m().jnt_qposadr[m().body_jntadr[coral()]];
    std::array<double, 7> qpos{};
    std::copy_n(now, qpos.size(), qpos.begin());
    const std::array<mjtNum, 3> axis{0.0, 0.0, 1.0};
    std::array<mjtNum, 4> roll{};
    mju_axisAngle2Quat(roll.data(), axis.data(), angle_rad);
    mju_mulQuat(qpos.data() + 3, now + 3, roll.data());
    placer_.MoveTo(coral(), qpos);
  }
  FieldPose Chassis() const {
    const auto chassis = plant_->chassis().value();
    return {chassis.x_m, chassis.y_m, chassis.yaw_rad};
  }
  void PlaceAlgae(int index, const std::array<double, 3>& pos) {
    placer_.Move(Id(m(), mjOBJ_BODY, Numbered("algae_", index)), pos);
  }

  const IntakeSensors& sensors() const { return sensors_; }
  bool has_algae() const { return controller_.has_algae(); }
  Reefscape2025MatchSnapshot score() const {
    return rules_->reefscape_match_snapshot();
  }
  const mjModel& m() const { return *plant_->model(); }
  const mjData& d() const { return *plant_->data(); }
  int coral() const { return Id(m(), mjOBJ_BODY, coral_name_); }
  std::array<double, 3> Site(const std::string& name) const {
    const mjtNum* p = d().site_xpos + 3 * Id(m(), mjOBJ_SITE, name);
    return {p[0], p[1], p[2]};
  }
  // A body's centre in the claw: x out of its mouth, y left, z up.
  std::array<double, 3> InClaw(int body) const {
    const int wrist = Id(m(), mjOBJ_BODY, "wrist");
    std::array<mjtNum, 3> d_world{};
    mju_sub3(d_world.data(), d().xpos + 3 * body, d().xpos + 3 * wrist);
    std::array<mjtNum, 3> local{};
    mju_mulMatTVec3(local.data(), d().xmat + 9 * wrist, d_world.data());
    return {local[0], local[1], local[2]};
  }
  // The Coral is in the claw, off the floor, and lies along its mouth
  // (straight) or across it.
  bool HoldsCoral(bool straight) const {
    constexpr double kMaxLateralM = 2.5 * kMPerIn;
    constexpr double kMaxReachM = 14.0 * kMPerIn;
    constexpr double kOffFloorM = 0.30;
    constexpr double kMinAlignment = 0.95;
    const auto p = InClaw(coral());
    const mjtNum* cx = d().xmat + 9 * coral();
    const mjtNum* wx = d().xmat + 9 * Id(m(), mjOBJ_BODY, "wrist");
    const int along = straight ? 0 : 1;
    double dot = 0.0;
    for (int i = 0; i < 3; ++i) dot += cx[3 * i + 2] * wx[3 * i + along];
    return p[0] > 0.0 && p[0] < kMaxReachM && std::fabs(p[1]) < kMaxLateralM &&
           d().xpos[3 * coral() + 2] > kOffFloorM &&
           std::fabs(dot) > kMinAlignment;
  }
  std::string Where(int body) const {
    const auto p = InClaw(body);
    const mjtNum* w = d().xpos + 3 * body;
    const auto chassis = plant_->chassis().value();
    return "claw (" + std::to_string(p[0]) + ", " + std::to_string(p[1]) +
           ", " + std::to_string(p[2]) + "), field (" + std::to_string(w[0]) +
           ", " + std::to_string(w[1]) + ", " + std::to_string(w[2]) +
           "), robot (" + std::to_string(chassis.x_m) + ", " +
           std::to_string(chassis.y_m) + ", " +
           std::to_string(chassis.yaw_rad) + "), arm (" +
           std::to_string(Angle(kShoulderLeader, kShoulderGear)) + ", " +
           std::to_string(plant_->rotor(kExtensionLeader).position_rot /
                          kExtensionGear * kExtensionMPerRot) +
           ", " + std::to_string(Angle(kWrist, kWristGear)) + ")";
  }

 private:
  double Angle(std::size_t motor, double gear) const {
    return plant_->rotor(motor).position_rot / gear * kTau;
  }

  void Step() {
    if (steps_ % kStepsPerIntakeTick == 0) UpdateIntake();
    MatchInput input;
    input.mode = period_;
    input.enabled = true;
    input.scheduled = true;
    input.schedule_us =
        static_cast<uint64_t>(std::llround(steps_ * kPhysicsStepS * 1e6));
    plant_->SetMatchInput(input);
    std::array<PlantDrive, kMotorCount> drives{};
    DriveChassis(drives);
    DriveArm(drives);
    DriveRollers(drives);
    if (!plant_->Step(1, drives)) {
      throw std::runtime_error(std::string(plant_->failure()));
    }
    ++steps_;
  }

  void UpdateIntake() {
    std::array<bool*, kRangeCount> seen = {&sensors_.back, &sensors_.front,
                                           &sensors_.front_left,
                                           &sensors_.front_right};
    for (std::size_t i = 0; i < kRangeCount; ++i) {
      const auto distance_m = plant_->input_distance_m(i);
      *seen[i] =
          distance_m.has_value() &&
          *distance_m < kRangeDetectM[i] + (*seen[i] ? kRangeHysteresisM : 0.0);
    }
    sensors_.valid = true;
    // Positive draws a Coral in: the config's `inverted` motors turn their
    // joints negative.
    sensors_.top_rotor_rps = -plant_->rotor(kIntakeTop).velocity_rps;
    sensors_.top_supply_a = std::min(
        kRollerSupplyA,
        SupplyCurrentA(-volts_.top_v, kX60, plant_->rotor(kIntakeTop)));
    sensors_.left_rotor_rps = plant_->rotor(kIntakeLeft).velocity_rps;
    sensors_.right_rotor_rps = -plant_->rotor(kIntakeRight).velocity_rps;
    volts_ = controller_.Update(
        mode_, sensors_,
        static_cast<uint64_t>(std::llround(steps_ * kPhysicsStepS * 1e9)));
    if (volts_.hold_vertical) {
      const PlantRotor left = plant_->rotor(kIntakeLeft);
      const PlantRotor right = plant_->rotor(kIntakeRight);
      if (!vertical_hold_latched_ &&
          std::fabs(left.velocity_rps) / kSideRollerGear <=
              kRollerHoldLatchMaxRps &&
          std::fabs(right.velocity_rps) / kSideRollerGear <=
              kRollerHoldLatchMaxRps) {
        hold_left_rot_ = left.position_rot / kSideRollerGear;
        hold_right_rot_ = right.position_rot / kSideRollerGear;
        vertical_hold_latched_ = true;
      }
    } else {
      vertical_hold_latched_ = false;
    }
  }

  void DriveRollers(std::array<PlantDrive, kMotorCount>& drives) const {
    const auto roller = [&](std::size_t motor, const MotorCurve& curve,
                            double volts) {
      drives[motor] = LimitedDrive(volts, curve, plant_->rotor(motor),
                                   kRollerStatorA, kRollerSupplyA);
    };
    const auto hold_roller = [&](std::size_t motor, double goal_rot) {
      const PlantRotor r = plant_->rotor(motor);
      const double volts =
          kRollerHoldKp * (goal_rot - r.position_rot / kSideRollerGear) -
          kRollerHoldKd * (r.velocity_rps / kSideRollerGear);
      drives[motor] =
          LimitedDrive(volts, kX44, r, kRollerStatorA, kRollerSupplyA);
    };
    roller(kIntakeTop, kX60, -volts_.top_v);
    if (volts_.hold_vertical && vertical_hold_latched_) {
      hold_roller(kIntakeLeft, hold_left_rot_);
      hold_roller(kIntakeRight, hold_right_rot_);
    } else {
      roller(kIntakeLeft, kX44, volts_.left_v);
      roller(kIntakeRight, kX44, -volts_.right_v);
    }
  }

  void DriveArm(std::array<PlantDrive, kMotorCount>& drives) {
    // V per mechanism rotation and rotation/s: the config's slot0.
    const auto servo = [&](std::size_t motor, const MotorCurve& curve,
                           double gear, Profile& profile, double goal_rot,
                           double kp, double kd, double kv, double hold_v) {
      profile.Step(goal_rot);
      const PlantRotor r = plant_->rotor(motor);
      const double volts = hold_v + kv * profile.velocity +
                           kp * (profile.position - r.position_rot / gear) +
                           kd * (profile.velocity - r.velocity_rps / gear);
      return LimitedDrive(volts, curve, r, kArmStatorA);
    };
    const double shoulder_rad = Angle(kShoulderLeader, kShoulderGear);
    drives[kShoulderLeader] = drives[kShoulderFollower] =
        servo(kShoulderLeader, kX60, kShoulderGear, shoulder_,
              arm_.shoulder_rad / kTau, 450.0, 8.0, 14.5,
              0.55 * std::cos(shoulder_rad));
    drives[kExtensionLeader] = drives[kExtensionFollower] =
        servo(kExtensionLeader, kX60, kExtensionGear, extension_,
              arm_.extension_m / kExtensionMPerRot, 18.0, 0.4, 0.31,
              0.22 * std::sin(shoulder_rad));
    drives[kWrist] = servo(kWrist, kX44, kWristGear, wrist_,
                           arm_.wrist_rad / kTau, 260.0, 4.5, 6.8, 0.0);
  }

  void DriveChassis(std::array<PlantDrive, kMotorCount>& drives) const {
    constexpr double kXyGain = 4.0;
    constexpr double kYawGain = 5.0;
    constexpr double kMaxTurnRadps = 3.0;
    constexpr double kHoldSpeedMps = 0.01;
    const auto chassis = plant_->chassis().value();
    double vx = kXyGain * (goal_.x_m - chassis.x_m);
    double vy = kXyGain * (goal_.y_m - chassis.y_m);
    const double speed = std::hypot(vx, vy);
    if (speed > max_speed_mps_) {
      vx *= max_speed_mps_ / speed;
      vy *= max_speed_mps_ / speed;
    }
    const double omega = std::clamp(
        kYawGain * std::remainder(goal_.yaw_rad - chassis.yaw_rad, kTau),
        -kMaxTurnRadps, kMaxTurnRadps);
    const double c = std::cos(chassis.yaw_rad);
    const double s = std::sin(chassis.yaw_rad);
    const double forward = c * vx + s * vy;
    const double left = -s * vx + c * vy;
    struct Module {
      std::size_t drive;
      std::size_t steer;
      double x_m;
      double y_m;
    };
    constexpr std::array<Module, 4> kModules = {{
        {kBackLeftDrive, kBackLeftSteer, -kModuleXM, kModuleYM},
        {kBackRightDrive, kBackRightSteer, -kModuleXM, -kModuleYM},
        {kFrontLeftDrive, kFrontLeftSteer, kModuleXM, kModuleYM},
        {kFrontRightDrive, kFrontRightSteer, kModuleXM, -kModuleYM},
    }};
    for (const Module& mod : kModules) {
      const double mvx = forward - omega * mod.y_m;
      const double mvy = left + omega * mod.x_m;
      const double wheel_mps = std::hypot(mvx, mvy);
      const double angle_rad = Angle(mod.steer, kSteerGear);
      double error_rad =
          wheel_mps > kHoldSpeedMps
              ? std::remainder(std::atan2(mvy, mvx) - angle_rad, kTau)
              : 0.0;
      double sign = 1.0;
      if (std::fabs(error_rad) > 0.25 * kTau) {
        error_rad = std::remainder(error_rad + 0.5 * kTau, kTau);
        sign = -1.0;
      }
      const PlantRotor steer = plant_->rotor(mod.steer);
      drives[mod.steer] = LimitedDrive(
          45.0 * error_rad / kTau - steer.velocity_rps / kSteerGear, kX44,
          steer, kSteerStatorA);
      const PlantRotor drive = plant_->rotor(mod.drive);
      const double target_rps = sign * wheel_mps * std::cos(error_rad) /
                                (kTau * kWheelRadiusM) * kDriveGear;
      drives[mod.drive] = LimitedDrive(
          0.12 * target_rps + 0.15 * (target_rps - drive.velocity_rps), kX60,
          drive, kDriveStatorA);
    }
  }

  Placer placer_;
  std::unique_ptr<Reefscape2025Rules> rules_;
  std::unique_ptr<MujocoPlant> plant_;
  IntakeController controller_;
  IntakeSensors sensors_;
  IntakeOutput volts_;
  bool vertical_hold_latched_{false};
  double hold_left_rot_{0.0};
  double hold_right_rot_{0.0};
  IntakeMode mode_{IntakeMode::HOLD_CORAL_STRAIGHT};
  // cruise_velocity_rps and acceleration_rps2.
  Profile shoulder_{0.65, 2.6};
  Profile extension_{14.0, 64.0};
  Profile wrist_{1.5, 8.0};
  ArmPose arm_{};
  FieldPose goal_;
  double max_speed_mps_{1.5};
  std::string coral_name_{"coral_06"};  // the preload
  Mode period_;
  int steps_{0};
};

// Facing a Blue Reef face from `standoff_m` off it, `left_m` to the robot's
// left of the face's centre.
FieldPose AtReef(const Spectre& robot, int face, double standoff_m) {
  const auto centre = robot.Site("blue_reef");
  const auto l1 = robot.Site("blue_reef_l1_f" + std::to_string(face));
  const double out = std::atan2(l1[1] - centre[1], l1[0] - centre[0]);
  return {centre[0] + std::cos(out) * (kReefFaceM + standoff_m),
          centre[1] + std::sin(out) * (kReefFaceM + standoff_m),
          std::remainder(out + std::numbers::pi, kTau)};
}

const Spectre& Reference() {
  static const Spectre robot{{kPreloadXM, 0.0, 0.0}};
  return robot;
}

struct Branch {
  int level;
  int face;
  char column;
  double lateral_error_m{0.0};
};

FieldPose AtBranch(const Branch& b, double standoff_m) {
  const FieldPose face = AtReef(Reference(), b.face, standoff_m);
  const auto site =
      Reference().Site("blue_reef_l" + std::to_string(std::max(b.level, 2)) +
                       "_f" + std::to_string(b.face) + "_" + b.column);
  double left_m = -std::sin(face.yaw_rad) * (site[0] - face.x_m) +
                  std::cos(face.yaw_rad) * (site[1] - face.y_m);
  if (b.level == 1) left_m = std::copysign(kL1LateralM, left_m);
  return face.Offset(0.0, left_m + b.lateral_error_m);
}

uint32_t Count(const Reefscape2025MatchSnapshot& s, int level) {
  return std::array{s.blue_coral_l1_count, s.blue_coral_l2_count,
                    s.blue_coral_l3_count,
                    s.blue_coral_l4_count}[static_cast<std::size_t>(level - 1)];
}

class ReefBranch : public ::testing::TestWithParam<Branch> {};

// REQ-R2, REQ-R3: a preloaded Coral, carried up by the rollers' grip alone, is
// left on each kind of branch and in the trough, as 2910's arm poses place it.
TEST_P(ReefBranch, PreloadScores) {
  const Branch b = GetParam();
  const bool trough = b.level == 1;
  const FieldPose at = AtBranch(b, trough         ? kL1StandoffM
                                   : b.level == 4 ? kL4StandoffM
                                                  : kReefStandoffM);
  const FieldPose away = at.Offset(-kApproachM);
  Spectre robot{away};
  robot.Run(0.4);
  ASSERT_TRUE(robot.sensors().front || robot.sensors().back)
      << "preload not in the claw: " << robot.Where(robot.coral());
  robot.Arm("CORAL_L" + std::to_string(b.level));
  // As SuperstructureNode sends them: held for the swing, then moved to the
  // mouth.
  robot.Intake(trough ? IntakeMode::INDEX_CORAL_BACKWARD
                      : IntakeMode::HOLD_CORAL_STRAIGHT);
  robot.Run(1.6);
  if (!trough) {
    robot.Intake(IntakeMode::INDEX_CORAL_FORWARD);
    robot.Run(0.3);
  }
  EXPECT_TRUE(robot.HoldsCoral(/*straight=*/true))
      << robot.Where(robot.coral());
  robot.DriveTo(at);
  robot.Run(1.3);
  EXPECT_EQ(Count(robot.score(), b.level), 0u) << "scored while still held";
  robot.Intake(trough ? IntakeMode::EJECT_CORAL_L1
                      : IntakeMode::EJECT_CORAL_BACKWARD);
  robot.Run(0.6);
  robot.DriveTo(away);
  robot.Run(1.2);
  EXPECT_EQ(Count(robot.score(), b.level), 1u) << robot.Where(robot.coral());
}

// L2 and L3 on faces without an Algae staged at that level, which stands in the
// claw's way on the real field too.
INSTANTIATE_TEST_SUITE_P(Blue, ReefBranch,
                         ::testing::Values(Branch{1, 0, 'a'}, Branch{1, 3, 'b'},
                                           Branch{2, 0, 'a'}, Branch{2, 4, 'b'},
                                           Branch{3, 3, 'a'}, Branch{3, 1, 'b'},
                                           Branch{4, 0, 'b'}, Branch{4, 3, 'a'},
                                           Branch{4, 3, 'a', 0.0254},
                                           Branch{4, 3, 'a', -0.0254}),
                         [](const auto& info) {
                           const Branch& b = info.param;
                           return "L" + std::to_string(b.level) + "Face" +
                                  std::to_string(b.face) + b.column +
                                  (b.lateral_error_m > 0.0   ? "Left"
                                   : b.lateral_error_m < 0.0 ? "Right"
                                                             : "");
                         });

struct RolledCoral {
  const char* name;
  double roll_deg;
  double standoff_m;
  double lateral_error_m;
};

class L4Release : public ::testing::TestWithParam<RolledCoral> {};

// REQ-R2, REQ-R3: let go of as the robot arrives, whichever way the Coral is
// rolled, it leaves the claw. A Coral tilted by the pipe used to wedge between
// the claw's lower guides.
TEST_P(L4Release, CoralDoesNotWedgeInTheClaw) {
  constexpr double kArrivedM = 0.02;  // autonomous.toml position_tolerance_m
  const RolledCoral& c = GetParam();
  const FieldPose at = AtBranch({4, 3, 'a', c.lateral_error_m}, c.standoff_m);
  const FieldPose away = at.Offset(-kApproachM);
  Spectre robot{away};
  robot.RollCoral(c.roll_deg * std::numbers::pi / 180.0);
  robot.Run(0.4);
  robot.Arm("CORAL_L4");
  robot.Intake(IntakeMode::HOLD_CORAL_STRAIGHT);
  robot.Run(1.6);
  robot.Intake(IntakeMode::INDEX_CORAL_FORWARD);
  robot.Run(0.3);
  robot.DriveTo(at);
  ASSERT_TRUE(robot.Run(3.0, [&] {
    const FieldPose now = robot.Chassis();
    return std::hypot(now.x_m - at.x_m, now.y_m - at.y_m) < kArrivedM;
  }));
  robot.Intake(IntakeMode::EJECT_CORAL_BACKWARD);
  robot.Run(0.45);  // autonomous.toml eject_duration_us
  EXPECT_FALSE(robot.sensors().back || robot.sensors().front)
      << robot.Where(robot.coral());
  robot.DriveTo(away);
  robot.Run(1.2);
  EXPECT_EQ(Count(robot.score(), 4), 1u) << robot.Where(robot.coral());
}

INSTANTIATE_TEST_SUITE_P(
    Blue, L4Release,
    ::testing::Values(RolledCoral{"Roll0", 0.0, 21.0 * kMPerIn, -0.004},
                      RolledCoral{"Roll8", 8.0, 21.0 * kMPerIn, 0.004},
                      RolledCoral{"Roll22", 22.0, 20.5 * kMPerIn, -0.004},
                      RolledCoral{"Roll26", 26.0, 21.0 * kMPerIn, 0.004}),
    [](const auto& info) { return std::string(info.param.name); });

// REQ-R3: a Coral on its way out, its outer end down between the claw's lower
// guides, is pushed on through: the pipe gives. Between rigid guides it stuck.
class GuideWedge : public ::testing::TestWithParam<int> {};

TEST_P(GuideWedge, EjectingFreesTheCoral) {
  const double tilt = GetParam() * kRadPerDeg;
  Spectre robot{{5.6, 1.6, 0.0}, Mode::kTeleop};
  robot.Arm("CORAL_L4");
  robot.Intake(IntakeMode::OFF);
  robot.Run(2.0);
  robot.PlaceCoralInClaw({0.005, 0.0, -0.113},
                         {std::cos(tilt), 0.0, -std::sin(tilt)});
  robot.Intake(IntakeMode::EJECT_CORAL_BACKWARD);
  robot.Run(0.45);  // autonomous.toml eject_duration_us
  EXPECT_FALSE(robot.sensors().back || robot.sensors().front)
      << robot.Where(robot.coral());
}

INSTANTIATE_TEST_SUITE_P(Tilt, GuideWedge, ::testing::Range(15, 20));

struct GroundCoral {
  const char* name;
  bool crosswise;
  double lateral_m;
  double yaw_deg;
};

class GroundIntake : public ::testing::TestWithParam<GroundCoral> {};

// REQ-R3, REQ-CONTRACT-47: the robot drives at a Coral lying on the carpet, off
// centre and turned, and the CANranges steer the three motors until it is
// seated; lifted, it stays in the claw.
TEST_P(GroundIntake, SeatsAndLiftsTheCoral) {
  constexpr double kGapM = 0.30;
  constexpr double kReachM = 1.05;  // chassis centre to the claw's mouth, down
  constexpr double kOnCarpetM = 0.0575;
  const GroundCoral& c = GetParam();
  const FieldPose start{5.6, 1.6, 0.0};
  Spectre robot{start, Mode::kTeleop};
  robot.Arm(c.crosswise ? "CORAL_GROUND_HORIZONTAL" : "CORAL_GROUND_INTAKE");
  robot.PlaceCoral(
      {start.x_m + kReachM + kGapM, start.y_m + c.lateral_m, kOnCarpetM},
      {std::cos(c.yaw_deg * kRadPerDeg), std::sin(c.yaw_deg * kRadPerDeg),
       0.0});
  robot.Intake(c.crosswise ? IntakeMode::COLLECT_CORAL_HORIZONTAL
                           : IntakeMode::COLLECT_CORAL_STRAIGHT);
  robot.Run(0.8);
  ASSERT_FALSE(robot.sensors().straight()) << "seen before it was reached";
  robot.DriveTo(start.Offset(1.2));
  const auto seated = [&] {
    return c.crosswise ? robot.sensors().horizontal() : robot.sensors().back;
  };
  ASSERT_TRUE(robot.Run(3.0, seated)) << robot.Where(robot.coral());
  robot.Intake(c.crosswise ? IntakeMode::HOLD_CORAL_HORIZONTAL
                           : IntakeMode::HOLD_CORAL_STRAIGHT);
  robot.Run(kPieceDebounceS);
  robot.Arm(c.crosswise ? "CORAL_L1" : "HOLD_CORAL");
  robot.Run(1.2);
  EXPECT_TRUE(robot.HoldsCoral(!c.crosswise)) << robot.Where(robot.coral());
}

INSTANTIATE_TEST_SUITE_P(
    Carpet, GroundIntake,
    ::testing::Values(
        GroundCoral{"Straight", false, 0.0, 0.0},
        GroundCoral{"StraightLeft", false, 2.0 * kMPerIn, 0.0},
        GroundCoral{"StraightRight", false, -2.0 * kMPerIn, 0.0},
        GroundCoral{"Turned30", false, 0.0, 30.0},
        GroundCoral{"Turned45Right", false, -1.0 * kMPerIn, 45.0},
        GroundCoral{"TurnedMinus60", false, 0.0, -60.0},
        GroundCoral{"Crosswise", true, 0.0, 90.0},
        GroundCoral{"CrosswiseLeftTurned", true, 1.5 * kMPerIn, 75.0},
        GroundCoral{"CrosswiseRightTurned", true, -1.5 * kMPerIn, 105.0}),
    [](const auto& info) { return info.param.name; });

struct MarkApproach {
  const char* name;
  double lateral_m;
  double yaw_deg;
};

class MarkIntake : public ::testing::TestWithParam<MarkApproach> {};

// REQ-R3, REQ-CONTRACT-47: a Coral stands on its mark with an Algae on top. As
// ground_coral_cycle does, the raised claw knocks it over with its rollers off,
// backs off for it to fall flat, and drops behind it to take it in on the move.
// It comes up to L4 as the robot backs away, and leaves the claw when ejected.
TEST_P(MarkIntake, TipsTakesAndReleasesTheCoral) {
  constexpr double kMarkXM = 7.5549;
  constexpr double kMarkYM = 1.8288;
  constexpr double kDriveMps = 1.52;  // 2910's 5 ft/s
  constexpr double kApproachM = 1.55;
  constexpr double kPunchM = 0.60;
  constexpr double kClearM = 0.80;
  constexpr double kPastMarkM = 0.15;
  constexpr double kBackOffM = 0.35;
  constexpr double kArriveM = 0.03;
  constexpr double kLowerClawS = 0.2;
  // The claw's guides carry the Coral at -0.135 m. Taken in while it leans, it
  // hangs under them from the wheels alone, and jams when ejected.
  constexpr double kSeatedLowestM = -0.145;
  const MarkApproach& c = GetParam();
  const FieldPose mark{kMarkXM, kMarkYM + c.lateral_m, c.yaw_deg * kRadPerDeg};
  Spectre robot{mark.Offset(-kApproachM), Mode::kAutonomous};
  robot.FollowCoral("coral_00");
  robot.Arm("MARK_PUNCH");
  robot.Intake(IntakeMode::OFF);
  robot.Run(0.8);
  const auto drive_to = [&](const FieldPose& goal) {
    robot.DriveTo(goal, kDriveMps);
    return robot.Run(3.0, [&] {
      const FieldPose at = robot.Chassis();
      return std::hypot(goal.x_m - at.x_m, goal.y_m - at.y_m) < kArriveM;
    });
  };
  ASSERT_TRUE(drive_to(mark.Offset(-kPunchM)));
  ASSERT_TRUE(drive_to(mark.Offset(-kClearM)));
  robot.Arm("CORAL_GROUND_INTAKE");
  robot.Intake(IntakeMode::COLLECT_CORAL_STRAIGHT);
  robot.Run(kLowerClawS);
  robot.DriveTo(mark.Offset(kPastMarkM), kDriveMps);
  double seen_s = 0.0;
  ASSERT_TRUE(robot.Run(3.0, [&] {
    const IntakeSensors& s = robot.sensors();
    seen_s = s.back && !s.skewed() ? seen_s + kPhysicsStepS : 0.0;
    return seen_s >= kPieceDebounceS;
  })) << robot.Where(robot.coral());
  robot.Intake(IntakeMode::HOLD_CORAL_STRAIGHT);
  EXPECT_TRUE(drive_to(mark.Offset(-kBackOffM)));  // clear of the Algae
  robot.Arm("CORAL_L4");
  robot.DriveTo(mark.Offset(-kApproachM));
  robot.Run(2.0);
  EXPECT_TRUE(robot.HoldsCoral(/*straight=*/true))
      << robot.Where(robot.coral());
  EXPECT_GT(robot.InClaw(robot.coral())[2], kSeatedLowestM)
      << robot.Where(robot.coral());
  robot.Intake(IntakeMode::EJECT_CORAL_FORWARD);
  robot.Run(0.6);
  EXPECT_FALSE(robot.sensors().back || robot.sensors().front)
      << "still in the claw: " << robot.Where(robot.coral());
}

INSTANTIATE_TEST_SUITE_P(Blue, MarkIntake,
                         ::testing::Values(MarkApproach{"Square", 0.0, 0.0},
                                           MarkApproach{"Left", 0.03, 0.0},
                                           MarkApproach{"Right", -0.03, 0.0},
                                           MarkApproach{"TurnedLeft", 0.0, 2.0},
                                           MarkApproach{"TurnedRight", 0.0,
                                                        -2.0}),
                         [](const auto& info) { return info.param.name; });

// REQ-R3: nothing but the rollers takes a piece: unpowered, the claw drives
// over the same Coral and lifts away without it.
TEST(FullGame2025, UnpoweredRollersDoNotPickUpACoral) {
  const FieldPose start{5.6, 1.6, 0.0};
  Spectre robot{start, Mode::kTeleop};
  robot.Arm("CORAL_GROUND_INTAKE");
  robot.PlaceCoral({start.x_m + 1.35, start.y_m, 0.0575}, {1.0, 0.0, 0.0});
  robot.Intake(IntakeMode::OFF);
  robot.Run(0.8);
  robot.DriveTo(start.Offset(1.2));
  robot.Run(1.8);
  robot.Arm("HOLD_CORAL");
  robot.Run(1.2);
  EXPECT_FALSE(robot.HoldsCoral(/*straight=*/true));
}

// REQ-R2, REQ-R3: a Coral the human player drops down the chute is drawn in and
// carried off, with the robot where it should stop and a little short of there.
class StationIntake : public ::testing::TestWithParam<int> {};

TEST_P(StationIntake, FeedsTheClaw) {
  // The end of reef_a_to_station.path.json: 0.42 m off the station's wall.
  const FieldPose station{7.6761, 3.0308, 0.942478};
  const FieldPose at = station.Offset(-0.01 * GetParam());
  Spectre robot{at.Offset(-0.8), Mode::kTeleop};
  robot.PlaceCoral({5.0, -3.0, 0.0575}, {1.0, 0.0, 0.0});  // no preload
  robot.Arm("CORAL_STATION");
  robot.Intake(IntakeMode::COLLECT_CORAL_STATION);
  robot.Run(0.8);
  robot.DriveTo(at);
  ASSERT_TRUE(robot.Run(5.0, [&] { return robot.sensors().back; }));
  robot.Intake(IntakeMode::HOLD_CORAL_STRAIGHT);
  robot.Run(0.2);
  robot.DriveTo(at.Offset(-0.8));
  robot.Arm("HOLD_CORAL");
  robot.Run(1.5);
  EXPECT_TRUE(robot.sensors().straight());
  EXPECT_GE(robot.score().held_coral_count, 1u);
}

INSTANTIATE_TEST_SUITE_P(CmShort, StationIntake, ::testing::Values(0, 1, 2, 3));

// The shoulder goes first, as SuperstructureNode sends it: the wrist turning
// under a ball at full reach throws it.
void LiftAlgae(Spectre& robot, ArmPose from, const std::string& to) {
  const ArmPose goal = Pose(to);
  robot.Arm(ArmPose{goal.shoulder_rad, 0.0, from.wrist_rad});
  robot.Run(0.8);
  robot.Arm(goal);
  robot.Run(1.4);
}

struct ReefAlgae {
  int face;
  int level;
};
class AlgaeCycle : public ::testing::TestWithParam<ReefAlgae> {};

// REQ-R2, REQ-R3: the top rollers take a Reef Algae, the stall of their motor
// reports it, and it is carried to the Processor.
TEST_P(AlgaeCycle, ReefToProcessor) {
  const auto [face, level] = GetParam();
  const std::string pose = "ALGAE_REEF_L" + std::to_string(level);
  const double standoff_m = level == 2 ? kAlgaeL2StandoffM : kAlgaeL3StandoffM;
  const FieldPose at = AtReef(Reference(), face, standoff_m);
  const FieldPose away = at.Offset(-0.6);
  Spectre robot{away, Mode::kTeleop};
  robot.PlaceCoral({5.0, -3.0, 0.0575}, {1.0, 0.0, 0.0});
  robot.Arm(pose);
  robot.Intake(IntakeMode::COLLECT_ALGAE);
  robot.Run(1.5);
  ASSERT_FALSE(robot.has_algae());
  robot.DriveTo(at);
  robot.Run(1.5);  // arrive, as autonomous does, before trusting the stall
  ASSERT_TRUE(robot.Run(1.5, [&] { return robot.has_algae(); }));
  robot.DriveTo(at.Offset(-0.9));
  robot.Run(1.0);
  LiftAlgae(robot, Pose(pose), "HOLD_ALGAE");
  EXPECT_TRUE(robot.has_algae());
  EXPECT_EQ(robot.score().held_algae_count, 1u);
  EXPECT_EQ(robot.score().blue_reef_algae_stripped_count, 1u);

  const auto processor = robot.Site("blue_processor_score");
  constexpr double kProcessorStandoffM = 0.50;
  constexpr double kWallYM = 4.0259;
  const FieldPose score{processor[0], kWallYM - kProcessorStandoffM,
                        0.25 * kTau};
  // Round the Blue wall's side of the Reef, which is in the way from face 1.
  robot.DriveTo(AtReef(Reference(), 0, standoff_m + 0.9));
  robot.Run(2.5);
  robot.DriveTo(score.Offset(-0.9));
  robot.Run(5.0);
  robot.Arm("ALGAE_PROCESSOR");
  robot.Run(1.5);
  ASSERT_TRUE(robot.has_algae());
  robot.DriveTo(score);
  robot.Run(1.5);
  robot.Intake(IntakeMode::EJECT_ALGAE_PROCESSOR);
  robot.Run(1.0);
  robot.DriveTo(score.Offset(-0.9));
  robot.Run(1.0);
  EXPECT_EQ(robot.score().blue_processor_count, 1u);
}

INSTANTIATE_TEST_SUITE_P(Blue, AlgaeCycle,
                         ::testing::Values(ReefAlgae{1, 2}, ReefAlgae{0, 3}),
                         [](const auto& info) {
                           return "L" + std::to_string(info.param.level);
                         });

// REQ-R2, REQ-R3: an Algae off the carpet is thrown into the Net.
TEST(FullGame2025, GroundAlgaeScoresInTheNet) {
  constexpr int kAlgae = 12;
  constexpr double kNetStandoffM = 0.85;
  const auto net = Reference().Site("blue_barge_score");
  const FieldPose start{3.6, net[1], std::numbers::pi};
  Spectre robot{start, Mode::kTeleop};
  robot.PlaceCoral({5.0, -3.0, 0.0575}, {1.0, 0.0, 0.0});
  robot.PlaceAlgae(kAlgae, {start.x_m - 1.35, start.y_m, 0.206});
  robot.Arm("ALGAE_GROUND");
  robot.Intake(IntakeMode::COLLECT_ALGAE);
  robot.Run(1.0);
  robot.DriveTo(start.Offset(0.8));
  ASSERT_TRUE(robot.Run(3.0, [&] { return robot.has_algae(); }));
  robot.Run(0.3);
  LiftAlgae(robot, Pose("ALGAE_GROUND"), "HOLD_ALGAE");
  ASSERT_TRUE(robot.has_algae());
  robot.DriveTo({net[0] + kNetStandoffM, net[1], std::numbers::pi});
  robot.Run(2.5);
  robot.Arm("ALGAE_BARGE");
  robot.Run(1.8);
  ASSERT_TRUE(robot.has_algae());
  robot.Intake(IntakeMode::EJECT_ALGAE_NET);
  robot.Run(2.0);
  EXPECT_EQ(robot.score().blue_barge_count, 1u);
}

}  // namespace
}  // namespace talos::simulation::mujoco
