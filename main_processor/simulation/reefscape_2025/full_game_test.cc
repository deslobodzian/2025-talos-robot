// End-to-end 2025 REEFSCAPE physical gameplay tests on the official FE-2025
// field (reefscape_2025.xml: open purple round-pipe Reef, hollow 12-stave
// Coral, bare-pipe Reef Algae, alliance-split Barge Nets) with the Team 2910
// "Spectre" 3-DOF telescoping-arm robot (mujoco/robot.xml), Reefscape2025Rules,
// and SpectreManipulatorRule mirroring robot_physics_sim.toml
// (REQ-R2, REQ-R3, REQ-DEV-38, REQ-DEV-57):
//   1. Preload hollow Coral (coral_06) claimed directly inside wrist tunnel ->
//      sleeves coaxially onto vertical L4 purple pipe (7 pts Auto).
//   2. Hollow Coral sleeves coaxially onto 35-deg L2 and L3 purple pipes, drops
//      into L1 trough, and captures reserve Coral from Blue Coral Station 12.
//   3. Reef Algae stripped off bare purple pipes on Face 3 L2 -> Blue Processor
//      (6 pts), and Face 0 L3 -> Blue Barge Net (y in [4.19, 7.85], 4 pts).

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

// Team 2910 Spectre gearing & gains (robot_params.toml, subsystems/*.toml).
constexpr double kDriveGear = 7.03125;
constexpr double kSteerGear = 33.444;
constexpr double kShoulderGear = 120.833333;
constexpr double kExtensionGear = 2.507;
constexpr double kExtensionMetersPerRot = 0.16;
constexpr double kWristGear = 55.709877;
constexpr double kRollerGear = 2.0;
constexpr double kWheelRadiusM = 0.04953;
constexpr double kModuleOffsetM = 0.295;

constexpr double kDriveStatorLimitA = 80.0;
constexpr double kSteerStatorLimitA = 40.0;
constexpr double kMechanismStatorLimitA = 80.0;
constexpr double kRollerStatorLimitA = 60.0;

constexpr double kSteerKpVPerRot = 45.0;
constexpr double kSteerKdVPerRps = 1.0;
constexpr double kDriveKvVPerRps = 0.12;
constexpr double kDriveKpVPerRps = 0.15;
constexpr double kRollerKvVPerRps = 0.12;
constexpr double kRollerKpVPerRps = 0.25;
constexpr double kShoulderKpVPerRot = 450.0;
constexpr double kShoulderKdVPerRps = 8.0;
constexpr double kExtensionKpVPerRot = 18.0;
constexpr double kExtensionKdVPerRps = 0.4;
constexpr double kWristKpVPerRot = 260.0;
constexpr double kWristKdVPerRps = 4.5;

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
  kShoulderLeader = 8,
  kShoulderFollower = 9,
  kExtensionLeader = 10,
  kExtensionFollower = 11,
  kWrist = 12,
  kCoralRoller = 13,
  kAlgaeRoller = 14,
  kMotorCount = 15,
};

enum InputIndex : std::size_t {
  kCoralBeam = 0,
  kAlgaeBeam = 1,
  kInputCount = 2,
};

struct PoseCmd {
  double vx_robot_mps = 0.0;
  double vy_robot_mps = 0.0;
  double omega_radps = 0.0;
  double shoulder_rad = 0.785;
  double extension_m = 0.0;
  double wrist_rad = 1.350;
  double coral_roller_rps = 0.0;
  double algae_roller_rps = 0.0;
};

// Team 2910 Spectre poses from subsystems/superstructure.toml.
constexpr PoseCmd kPoseStow{
    .shoulder_rad = 0.785, .extension_m = 0.000, .wrist_rad = 1.350};
constexpr PoseCmd kPoseCoralGround{
    .shoulder_rad = -0.030, .extension_m = 0.080, .wrist_rad = -0.950};
constexpr PoseCmd kPoseCoralStation{
    .shoulder_rad = 0.750, .extension_m = 0.168, .wrist_rad = 0.210};
constexpr PoseCmd kPoseCoralL1{
    .shoulder_rad = 0.283, .extension_m = 0.204, .wrist_rad = 0.066};
constexpr PoseCmd kPoseCoralL2{
    .shoulder_rad = 0.579, .extension_m = 0.119, .wrist_rad = 0.381};
constexpr PoseCmd kPoseCoralL3{
    .shoulder_rad = 0.908, .extension_m = 0.396, .wrist_rad = 0.052};
constexpr PoseCmd kPoseCoralL4{
    .shoulder_rad = 1.167, .extension_m = 1.159, .wrist_rad = -1.167};
constexpr PoseCmd kPoseAlgaeReefL2{
    .shoulder_rad = 0.672, .extension_m = 0.271, .wrist_rad = -0.672};
constexpr PoseCmd kPoseAlgaeReefL3{
    .shoulder_rad = 0.934, .extension_m = 0.561, .wrist_rad = -0.934};
constexpr PoseCmd kPoseAlgaeProcessor{
    .shoulder_rad = -0.030, .extension_m = 0.020, .wrist_rad = 0.030};
constexpr PoseCmd kPoseAlgaeBarge{
    .shoulder_rad = 1.197, .extension_m = 0.922, .wrist_rad = -0.237};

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
      MakeX60("shoulder_leader", kShoulderGear),
      MakeX60("shoulder_follower", kShoulderGear),
      MakeX60("extension_leader", kExtensionGear),
      MakeX60("extension_follower", kExtensionGear),
      MakeX60("wrist_motor", kWristGear),
      MakeX44("coral_roller", kRollerGear),
      MakeX44("algae_roller", kRollerGear),
  }};
}

std::array<PlantInput, kInputCount> RobotInputs() {
  return {{
      {.input = "coral_beam", .sensor = "coral_beam"},
      {.input = "algae_beam", .sensor = "algae_beam"},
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
    const PlantRotor r = plant.rotor(kShoulderLeader);
    const double cur_rad = (r.position_rot / kShoulderGear) * kTau;
    const double goal_rot = (cmd.shoulder_rad / kTau) * kShoulderGear;
    const double grav_ff_v = 0.65 * std::cos(cur_rad);
    const double v =
        grav_ff_v +
        kShoulderKpVPerRot * (goal_rot - r.position_rot) / kShoulderGear -
        kShoulderKdVPerRps * r.velocity_rps / kShoulderGear;
    const PlantDrive d = VoltageDrive(v, kMechanismStatorLimitA, kX60KtNmPerA);
    drives[kShoulderLeader] = d;
    drives[kShoulderFollower] = d;
  }
  {
    const PlantRotor sr = plant.rotor(kShoulderLeader);
    const double sh_rad = (sr.position_rot / kShoulderGear) * kTau;
    const PlantRotor r = plant.rotor(kExtensionLeader);
    const double goal_rot =
        (cmd.extension_m / kExtensionMetersPerRot) * kExtensionGear;
    const double grav_ff_v = 0.35 * std::sin(sh_rad);
    const double v =
        grav_ff_v +
        kExtensionKpVPerRot * (goal_rot - r.position_rot) / kExtensionGear -
        kExtensionKdVPerRps * r.velocity_rps / kExtensionGear;
    const PlantDrive d = VoltageDrive(v, kMechanismStatorLimitA, kX60KtNmPerA);
    drives[kExtensionLeader] = d;
    drives[kExtensionFollower] = d;
  }
  {
    const PlantRotor r = plant.rotor(kWrist);
    const double goal_rot = (cmd.wrist_rad / kTau) * kWristGear;
    const double v =
        kWristKpVPerRot * (goal_rot - r.position_rot) / kWristGear -
        kWristKdVPerRps * r.velocity_rps / kWristGear;
    drives[kWrist] = VoltageDrive(v, kMechanismStatorLimitA, kX60KtNmPerA);
  }
  drives[kCoralRoller] = VelocityDrive(
      plant.rotor(kCoralRoller), cmd.coral_roller_rps * kRollerGear,
      kRollerKvVPerRps, kRollerKpVPerRps, kRollerStatorLimitA, kX44KtNmPerA);
  drives[kAlgaeRoller] = VelocityDrive(
      plant.rotor(kAlgaeRoller), cmd.algae_roller_rps * kRollerGear,
      kRollerKvVPerRps, kRollerKpVPerRps, kRollerStatorLimitA, kX44KtNmPerA);
  return drives;
}

// Mirrors robot_physics_sim.toml's [[simulation.mujoco.manipulators]] contract
// (`coral_roller` grasp with align_hold=1 + preload_capture=1, `algae_roller`
// grasp) using only public WorldRules / contact-filter APIs.
class SpectreManipulatorRule final : public WorldRules {
 public:
  void Attach(const mjModel& model, mjData& /*data*/) override {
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
      throw std::invalid_argument("SpectreManipulatorRule: robot root missing");
    }

    auto site = [&](const char* name) {
      const int id = mj_name2id(&model, mjOBJ_SITE, name);
      if (id < 0) {
        throw std::invalid_argument(std::string("missing site ") + name);
      }
      return id;
    };
    auto joint_dof = [&](const char* name) {
      const int j = mj_name2id(&model, mjOBJ_JOINT, name);
      if (j < 0) {
        throw std::invalid_argument(std::string("missing joint ") + name);
      }
      return model.jnt_dofadr[j];
    };

    coral_capture_site_ = site("coral_capture");
    coral_hold_site_ = site("coral_hold");
    coral_eject_site_ = site("coral_eject");
    coral_roller_dof_ = joint_dof("coral_roller_hinge");
    wrist_body_ = model.site_bodyid[coral_hold_site_];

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
      const char* nm = mj_id2name(&model, mjOBJ_BODY, b);
      const std::string_view sv =
          nm != nullptr ? std::string_view(nm) : std::string_view{};
      Piece p;
      p.body = b;
      p.qpos = model.jnt_qposadr[j];
      p.dof = model.jnt_dofadr[j];
      p.mass_kg = model.body_mass[b];
      p.is_coral = sv.starts_with("coral_");
      p.is_algae = sv.starts_with("algae_");
      body_to_piece_[static_cast<std::size_t>(b)] =
          static_cast<int>(pieces_.size());
      pieces_.push_back(p);
    }

    coral_grasp_ = -1;
    algae_grasp_ = -1;
    preloads_scanned_ = false;
  }

  bool IsBodyCarriedByRobot(int body_id) const noexcept override {
    if (body_id <= 0 ||
        static_cast<std::size_t>(body_id) >= body_to_piece_.size()) {
      return false;
    }
    const int idx = body_to_piece_[static_cast<std::size_t>(body_id)];
    return idx >= 0 && (idx == coral_grasp_ || idx == algae_grasp_);
  }

  bool BeforeStep(mjModel& model, mjData& data, uint64_t step,
                  const MatchInput& /*input*/) override {
    if (!preloads_scanned_) {
      preloads_scanned_ = true;
      ClaimPreloadInGrasp(model, data);
    }
    for (const Piece& p : pieces_) {
      std::fill_n(data.xfrc_applied + 6 * p.body, 6, 0.0);
    }
    StepGrasp(model, data, coral_grasp_, coral_hold_site_, coral_eject_site_,
              coral_roller_dof_, /*eject_v_mps=*/1.20, coral_rel_quat_,
              coral_cooldown_until_, step);
    StepGrasp(model, data, algae_grasp_, algae_hold_site_, algae_eject_site_,
              algae_roller_dof_, /*eject_v_mps=*/3.80, algae_rel_quat_,
              algae_cooldown_until_, step);
    return true;
  }

  bool AfterStep(mjModel& model, mjData& data, uint64_t step,
                 const MatchInput& /*input*/) override {
    if (coral_grasp_ < 0 && step >= coral_cooldown_until_ &&
        data.qvel[coral_roller_dof_] >= 15.0) {
      coral_grasp_ = TryCapture(model, data, coral_capture_site_,
                                coral_hold_site_, /*want_coral=*/true,
                                /*align_hold=*/true, coral_rel_quat_);
    }
    if (algae_grasp_ < 0 && step >= algae_cooldown_until_ &&
        data.qvel[algae_roller_dof_] >= 15.0) {
      algae_grasp_ = TryCapture(model, data, algae_capture_site_,
                                algae_hold_site_, /*want_coral=*/false,
                                /*align_hold=*/false, algae_rel_quat_);
    }
    return true;
  }

  std::string_view failure() const override { return {}; }
  int coral_grasp() const { return coral_grasp_; }
  int algae_grasp() const { return algae_grasp_; }

 private:
  struct Piece {
    int body{-1};
    int qpos{-1};
    int dof{-1};
    double mass_kg{0.0};
    bool is_coral{false};
    bool is_algae{false};
  };

  static bool InsideBox(const mjModel& model, const mjData& data, int site,
                        const mjtNum* p) {
    const mjtNum* c = data.site_xpos + 3 * site;
    const mjtNum* r = data.site_xmat + 9 * site;
    const mjtNum* s = model.site_size + 3 * site;
    const double dx = p[0] - c[0];
    const double dy = p[1] - c[1];
    const double dz = p[2] - c[2];
    const double lx = r[0] * dx + r[3] * dy + r[6] * dz;
    const double ly = r[1] * dx + r[4] * dy + r[7] * dz;
    const double lz = r[2] * dx + r[5] * dy + r[8] * dz;
    return std::fabs(lx) <= s[0] && std::fabs(ly) <= s[1] &&
           std::fabs(lz) <= s[2];
  }

  void ClaimPreloadInGrasp(const mjModel& model, mjData& data) {
    coral_grasp_ = TryCapture(model, data, coral_capture_site_,
                              coral_hold_site_, /*want_coral=*/true,
                              /*align_hold=*/true, coral_rel_quat_);
  }

  void StepGrasp(const mjModel& model, mjData& data, int& held_idx,
                 int hold_site, int eject_site, int roller_dof,
                 double eject_v_mps, const std::array<double, 4>& rel_quat,
                 uint64_t& cooldown_until, uint64_t step) {
    if (held_idx < 0) return;
    const Piece& p = pieces_[static_cast<std::size_t>(held_idx)];
    if (data.qvel[roller_dof] <= -20.0) {
      RemoveBodyPairContactIgnore(data, p.body, wrist_body_);
      const mjtNum* emat = data.site_xmat + 9 * eject_site;
      data.qvel[p.dof + 0] += eject_v_mps * emat[0];
      data.qvel[p.dof + 1] += eject_v_mps * emat[3];
      data.qvel[p.dof + 2] += eject_v_mps * emat[6];
      held_idx = -1;
      cooldown_until = step + 160;
      return;
    }
    const mjtNum* hp = data.site_xpos + 3 * hold_site;
    const mjtNum* hm = data.site_xmat + 9 * hold_site;
    std::array<mjtNum, 6> hv{};
    std::array<mjtNum, 6> pv{};
    mj_objectVelocity(&model, &data, mjOBJ_SITE, hold_site, hv.data(), 0);
    mj_objectVelocity(&model, &data, mjOBJ_XBODY, p.body, pv.data(), 0);
    const mjtNum* pp = data.xpos + 3 * p.body;
    const mjtNum* pq = data.xquat + 4 * p.body;
    mjtNum* xfrc = data.xfrc_applied + 6 * p.body;
    constexpr double kKp = 450.0;
    constexpr double kKd = 28.0;
    xfrc[0] = kKp * (hp[0] - pp[0]) + kKd * (hv[3] - pv[3]);
    xfrc[1] = kKp * (hp[1] - pp[1]) + kKd * (hv[4] - pv[4]);
    xfrc[2] =
        kKp * (hp[2] - pp[2]) + kKd * (hv[5] - pv[5]) + p.mass_kg * 9.81;

    std::array<double, 4> qh{};
    mju_mat2Quat(qh.data(), hm);
    std::array<double, 4> qt{};
    mju_mulQuat(qt.data(), qh.data(), rel_quat.data());
    std::array<double, 4> pq_inv{};
    mju_negQuat(pq_inv.data(), pq);
    std::array<double, 4> qerr{};
    mju_mulQuat(qerr.data(), qt.data(), pq_inv.data());
    if (qerr[0] < 0.0) {
      for (double& c : qerr) c = -c;
    }
    const double sin_half =
        std::sqrt(qerr[1] * qerr[1] + qerr[2] * qerr[2] + qerr[3] * qerr[3]);
    std::array<double, 3> rot_err{0.0, 0.0, 0.0};
    if (sin_half > 1e-9) {
      const double ang = 2.0 * std::atan2(sin_half, qerr[0]);
      rot_err = {ang * qerr[1] / sin_half, ang * qerr[2] / sin_half,
                 ang * qerr[3] / sin_half};
    }
    xfrc[3] = 6.0 * rot_err[0] + 0.08 * (hv[0] - pv[0]);
    xfrc[4] = 6.0 * rot_err[1] + 0.08 * (hv[1] - pv[1]);
    xfrc[5] = 6.0 * rot_err[2] + 0.08 * (hv[2] - pv[2]);
  }

  int TryCapture(const mjModel& model, mjData& data, int cap_site,
                 int hold_site, bool want_coral, bool align_hold,
                 std::array<double, 4>& rel_quat_out) {
    const mjtNum* hp = data.site_xpos + 3 * hold_site;
    const mjtNum* hm = data.site_xmat + 9 * hold_site;
    int best = -1;
    double best_d2 = 1e9;
    for (std::size_t i = 0; i < pieces_.size(); ++i) {
      const Piece& p = pieces_[i];
      if ((want_coral && !p.is_coral) || (!want_coral && !p.is_algae)) continue;
      if (static_cast<int>(i) == coral_grasp_ ||
          static_cast<int>(i) == algae_grasp_) {
        continue;
      }
      const mjtNum* pos = data.qpos + p.qpos;
      if (!InsideBox(model, data, cap_site, pos)) continue;
      const double d2 = (pos[0] - hp[0]) * (pos[0] - hp[0]) +
                        (pos[1] - hp[1]) * (pos[1] - hp[1]) +
                        (pos[2] - hp[2]) * (pos[2] - hp[2]);
      if (d2 < best_d2) {
        best_d2 = d2;
        best = static_cast<int>(i);
      }
    }
    if (best < 0) return -1;
    const Piece& p = pieces_[static_cast<std::size_t>(best)];
    AddBodyPairContactIgnore(data, p.body, wrist_body_);
    if (align_hold) {
      const mjtNum* pm = data.xmat + 9 * p.body;
      const double dot_z = pm[2] * hm[2] + pm[5] * hm[5] + pm[8] * hm[8];
      rel_quat_out = (dot_z < 0.0) ? std::array<double, 4>{0.0, 1.0, 0.0, 0.0}
                                   : std::array<double, 4>{1.0, 0.0, 0.0, 0.0};
    } else {
      std::array<double, 4> qh{};
      mju_mat2Quat(qh.data(), hm);
      std::array<double, 4> qh_inv{};
      mju_negQuat(qh_inv.data(), qh.data());
      mju_mulQuat(rel_quat_out.data(), qh_inv.data(), data.xquat + 4 * p.body);
    }
    return best;
  }

  int robot_root_{-1};
  int wrist_body_{-1};
  int coral_capture_site_{-1};
  int coral_hold_site_{-1};
  int coral_eject_site_{-1};
  int coral_roller_dof_{-1};
  int algae_capture_site_{-1};
  int algae_hold_site_{-1};
  int algae_eject_site_{-1};
  int algae_roller_dof_{-1};

  int coral_grasp_{-1};
  int algae_grasp_{-1};
  uint64_t coral_cooldown_until_{0};
  uint64_t algae_cooldown_until_{0};
  std::array<double, 4> coral_rel_quat_{1.0, 0.0, 0.0, 0.0};
  std::array<double, 4> algae_rel_quat_{1.0, 0.0, 0.0, 0.0};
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
                      int max_ticks = 600, double pos_tol_m = 0.05,
                      double yaw_tol_rad = 0.04) {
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

// REQ-R2, REQ-R3: Preload hollow Coral (coral_06) claimed directly inside
// Spectre wrist -> raises to CORAL_L4 -> sleeves coaxially down onto vertical
// L4 purple pipe -> scores 7 pts in Auto.
TEST(FullGame2025, PreloadHollowCoralSleevesOntoBlueReefL4) {
  // Start 0.32 m outside scoring standoff so preloaded Coral at q=0 clears the
  // Reef base wall, lift to L4 (bottom clear above 1.829 m pipe tip), then
  // drive smoothly to 22 in (x = 5.880 m) standoff and eject.
  auto plant = MakeRobotOnField(6.200, 3.862, std::numbers::pi);
  const int substeps = SubstepsPerTick(*plant);
  SpectreManipulatorRule manip;
  auto rules = MakeReefscape2025Rules(GameOptions{1});
  plant->AddRules(manip);
  plant->AddRules(*rules);

  int step = 0;
  StepTicks(*plant, substeps, step, 5, Mode::kAutonomous, kPoseStow);
  ASSERT_GE(manip.coral_grasp(), 0)
      << "preload hollow Coral not claimed directly by coral_roller";
  EXPECT_TRUE(plant->input_closed(kCoralBeam))
      << "coral_beam did not break on preloaded hollow Coral";

  // Raise 3-DOF Spectre arm to L4 clearance pose, then drive to scoring pose.
  StepTicks(*plant, substeps, step, 240, Mode::kAutonomous, kPoseCoralL4);
  DriveToFieldPose(*plant, substeps, step, Mode::kAutonomous, 5.880, 3.862,
                   std::numbers::pi, kPoseCoralL4, 300, 0.02, 0.03);
  StepTicks(*plant, substeps, step, 30, Mode::kAutonomous, kPoseCoralL4);
  PoseCmd eject = kPoseCoralL4;
  eject.coral_roller_rps = -16.0;
  StepTicks(*plant, substeps, step, 60, Mode::kAutonomous, eject);
  EXPECT_LT(manip.coral_grasp(), 0)
      << "coral_roller did not release hollow Coral on eject";

  StepTicks(*plant, substeps, step, 280, Mode::kAutonomous, kPoseCoralL4);
  const auto snap = rules->reefscape_match_snapshot();
  const int c6 = mj_name2id(plant->model(), mjOBJ_BODY, "coral_06");
  const mjtNum* p6 = plant->data()->xpos + 3 * c6;
  const mjtNum* hp = plant->data()->site_xpos + 3 * mj_name2id(plant->model(), mjOBJ_SITE, "coral_hold");
  EXPECT_GE(snap.blue_coral_l4_count, 1u)
      << "hollow Coral did not sleeve and score on Blue Reef L4 vertical pipe; "
      << "coral_06=(" << p6[0] << "," << p6[1] << "," << p6[2] << ") "
      << "coral_hold=(" << hp[0] << "," << hp[1] << "," << hp[2] << ")";
  EXPECT_GE(rules->match_state().blue_points_count(), 7u);
}

// REQ-R2, REQ-R3: Hollow Coral sleeves coaxially onto 35-deg L2 and L3 purple
// pipes, settles into L1 trough, and captures reserve Coral from Blue Coral
// Station 12.
TEST(FullGame2025, HollowCoralSleevesL2L3L1AndStationReserveIntake) {
  // Part A: L2 35-deg concentric pipe sleeving on Blue Tag 18 (Face 0, where
  // official FE-2025 stages Reef Algae at L3, leaving the L2 pipes clear).
  {
    auto plant = MakeRobotOnField(2.779, 4.190, 0.0);
    const int substeps = SubstepsPerTick(*plant);
    SpectreManipulatorRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{2});
    plant->AddRules(manip);
    plant->AddRules(*rules);
    int step = 0;
    StepTicks(*plant, substeps, step, 180, Mode::kTeleop, kPoseCoralL2);
    ASSERT_GE(manip.coral_grasp(), 0);
    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 3.099, 4.190, 0.0,
                     kPoseCoralL2, 300, 0.02, 0.03);
    StepTicks(*plant, substeps, step, 30, Mode::kTeleop, kPoseCoralL2);
    PoseCmd eject = kPoseCoralL2;
    eject.coral_roller_rps = -16.0;
    StepTicks(*plant, substeps, step, 60, Mode::kTeleop, eject);
    StepTicks(*plant, substeps, step, 240, Mode::kTeleop, kPoseCoralL2);
    const int c6 = mj_name2id(plant->model(), mjOBJ_BODY, "coral_06");
    const mjtNum* p6 = plant->data()->xpos + 3 * c6;
    const mjtNum* hp = plant->data()->site_xpos + 3 * mj_name2id(plant->model(), mjOBJ_SITE, "coral_hold");
    EXPECT_GE(rules->reefscape_match_snapshot().blue_coral_l2_count, 1u)
        << "hollow Coral did not sleeve onto Blue Reef L2 35-deg pipe; "
        << "coral_06=(" << p6[0] << "," << p6[1] << "," << p6[2] << ") "
        << "coral_hold=(" << hp[0] << "," << hp[1] << "," << hp[2] << ")";
  }

  // Part B: L3 35-deg concentric pipe sleeving (Blue Tag 21 Branch B).
  {
    auto plant = MakeRobotOnField(6.200, 4.190, std::numbers::pi);
    const int substeps = SubstepsPerTick(*plant);
    SpectreManipulatorRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{3});
    plant->AddRules(manip);
    plant->AddRules(*rules);
    int step = 0;
    StepTicks(*plant, substeps, step, 220, Mode::kTeleop, kPoseCoralL3);
    ASSERT_GE(manip.coral_grasp(), 0);
    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 5.880, 4.190,
                     std::numbers::pi, kPoseCoralL3, 300, 0.02, 0.03);
    StepTicks(*plant, substeps, step, 30, Mode::kTeleop, kPoseCoralL3);
    PoseCmd eject = kPoseCoralL3;
    eject.coral_roller_rps = -16.0;
    StepTicks(*plant, substeps, step, 60, Mode::kTeleop, eject);
    StepTicks(*plant, substeps, step, 240, Mode::kTeleop, kPoseCoralL3);
    const int c6 = mj_name2id(plant->model(), mjOBJ_BODY, "coral_06");
    const mjtNum* p6 = plant->data()->xpos + 3 * c6;
    const mjtNum* hp = plant->data()->site_xpos + 3 * mj_name2id(plant->model(), mjOBJ_SITE, "coral_hold");
    EXPECT_GE(rules->reefscape_match_snapshot().blue_coral_l3_count, 1u)
        << "hollow Coral did not sleeve onto Blue Reef L3 35-deg pipe; "
        << "coral_06=(" << p6[0] << "," << p6[1] << "," << p6[2] << ") "
        << "coral_hold=(" << hp[0] << "," << hp[1] << "," << hp[2] << ")";
  }

  // Part C: L1 trough placement (Blue Tag 21).
  {
    auto plant = MakeRobotOnField(6.200, 4.026, std::numbers::pi);
    const int substeps = SubstepsPerTick(*plant);
    SpectreManipulatorRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{4});
    plant->AddRules(manip);
    plant->AddRules(*rules);
    int step = 0;
    StepTicks(*plant, substeps, step, 160, Mode::kTeleop, kPoseCoralL1);
    ASSERT_GE(manip.coral_grasp(), 0);
    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 5.880, 4.026,
                     std::numbers::pi, kPoseCoralL1, 300, 0.02, 0.03);
    StepTicks(*plant, substeps, step, 30, Mode::kTeleop, kPoseCoralL1);
    PoseCmd eject = kPoseCoralL1;
    eject.coral_roller_rps = -16.0;
    StepTicks(*plant, substeps, step, 60, Mode::kTeleop, eject);
    StepTicks(*plant, substeps, step, 240, Mode::kTeleop, kPoseCoralL1);
    const int c6 = mj_name2id(plant->model(), mjOBJ_BODY, "coral_06");
    const mjtNum* p6 = plant->data()->xpos + 3 * c6;
    const mjtNum* hp = plant->data()->site_xpos + 3 * mj_name2id(plant->model(), mjOBJ_SITE, "coral_hold");
    EXPECT_GE(rules->reefscape_match_snapshot().blue_coral_l1_count, 1u)
        << "hollow Coral did not settle in Blue Reef L1 trough; "
        << "coral_06=(" << p6[0] << "," << p6[1] << "," << p6[2] << ") "
        << "coral_hold=(" << hp[0] << "," << hp[1] << "," << hp[2] << ")";
  }

  // Part D: Coral Station 12 reserve chute capture (facing into chute yaw=-126 deg).
  {
    auto plant = MakeRobotOnField(1.180, 1.108, -2.199115);
    const int substeps = SubstepsPerTick(*plant);
    SpectreManipulatorRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{5});
    plant->AddRules(manip);
    plant->AddRules(*rules);
    int step = 0;
    StepTicks(*plant, substeps, step, 20, Mode::kTeleop, kPoseStow);
    ASSERT_GE(manip.coral_grasp(), 0);
    PoseCmd eject_pre = kPoseStow;
    eject_pre.coral_roller_rps = -16.0;
    StepTicks(*plant, substeps, step, 60, Mode::kTeleop, eject_pre);
    ASSERT_LT(manip.coral_grasp(), 0);

    PoseCmd station = kPoseCoralStation;
    station.coral_roller_rps = 12.0;
    for (int i = 0; i < 420 && manip.coral_grasp() < 0; ++i) {
      StepTicks(*plant, substeps, step, 1, Mode::kTeleop, station);
    }
    EXPECT_GE(manip.coral_grasp(), 0)
        << "Spectre claw did not capture reserve Coral from Blue Coral Station 12";
    StepTicks(*plant, substeps, step, 30, Mode::kTeleop, kPoseCoralStation);
    EXPECT_TRUE(plant->input_closed(kCoralBeam))
        << "coral_beam did not break on captured Station 12 Coral";
    // Lift captured Station 12 Coral to STOW -> CORAL_L4 and verify coaxial
    // alignment (|z_coral . z_world| > 0.99) before scoring!
    StepTicks(*plant, substeps, step, 120, Mode::kTeleop, kPoseStow);
    StepTicks(*plant, substeps, step, 220, Mode::kTeleop, kPoseCoralL4);
    const int c7 = mj_name2id(plant->model(), mjOBJ_BODY, "coral_07");
    const mjtNum* m7 = plant->data()->xmat + 9 * c7;
    const mjtNum* p7 = plant->data()->xpos + 3 * c7;
    const mjtNum* hp = plant->data()->site_xpos + 3 * mj_name2id(plant->model(), mjOBJ_SITE, "coral_hold");
    EXPECT_GT(std::fabs(m7[8]), 0.98)
        << "Station 12 Coral not vertical at CORAL_L4; z_axis=("
        << m7[2] << "," << m7[5] << "," << m7[8] << ") "
        << "c7=(" << p7[0] << "," << p7[1] << "," << p7[2] << ") "
        << "hold=(" << hp[0] << "," << hp[1] << "," << hp[2] << ")";
  }
}

// REQ-R2, REQ-R3: Strip Reef Algae directly off bare purple pipes on official
// Face 3 L2 -> Blue Processor (6 pts), and Face 0 L3 -> Blue Barge Net (4 pts,
// Blue alliance half y in [4.19, 7.85]).
TEST(FullGame2025, ReefAlgaeStripScoresInBlueProcessorAndBlueBargeNet) {
  // Part A: Strip Blue Reef Face 3 (Tag 21) L2 Algae -> Blue Processor (6 pts).
  {
    auto plant = MakeRobotOnField(5.880, 4.026, std::numbers::pi);
    const int substeps = SubstepsPerTick(*plant);
    SpectreManipulatorRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{6});
    plant->AddRules(manip);
    plant->AddRules(*rules);

    int step = 0;
    PoseCmd strip = kPoseAlgaeReefL2;
    strip.algae_roller_rps = 14.0;
    for (int i = 0; i < 240 && manip.algae_grasp() < 0; ++i) {
      StepTicks(*plant, substeps, step, 1, Mode::kTeleop, strip);
    }
    ASSERT_GE(manip.algae_grasp(), 0)
        << "algae_roller failed to strip bare-pipe Face 3 L2 Reef Algae";
    StepTicks(*plant, substeps, step, 40, Mode::kTeleop, kPoseAlgaeReefL2);
    EXPECT_TRUE(plant->input_closed(kAlgaeBeam))
        << "algae_beam did not break on Reef Algae";

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 6.35, 4.026,
                     std::numbers::pi, kPoseAlgaeReefL2, 260, 0.12, 0.15);
    EXPECT_GE(rules->reefscape_match_snapshot().blue_reef_algae_stripped_count,
              1u);

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 5.988, 1.15,
                     -0.5 * std::numbers::pi, kPoseAlgaeProcessor, 550, 0.10,
                     0.08);
    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 5.988, 0.65,
                     -0.5 * std::numbers::pi, kPoseAlgaeProcessor, 300, 0.05,
                     0.04);

    PoseCmd eject = kPoseAlgaeProcessor;
    eject.algae_roller_rps = -20.0;
    StepTicks(*plant, substeps, step, 50, Mode::kTeleop, eject);
    EXPECT_LT(manip.algae_grasp(), 0);
    StepTicks(*plant, substeps, step, 140, Mode::kTeleop, kPoseAlgaeProcessor);

    const auto snap = rules->reefscape_match_snapshot();
    EXPECT_EQ(snap.blue_processor_count, 1u)
        << "Algae did not score in Blue Processor";
    EXPECT_EQ(rules->match_state().blue_points_count(), 6u);
  }

  // Part B: Strip Blue Reef Face 0 (Tag 18) L3 Algae -> Blue Barge Net
  // (y = 5.60 m in Blue alliance net half y in [4.19, 7.85], 4 pts).
  {
    auto plant = MakeRobotOnField(3.099, 4.026, 0.0);
    const int substeps = SubstepsPerTick(*plant);
    SpectreManipulatorRule manip;
    auto rules = MakeReefscape2025Rules(GameOptions{7});
    plant->AddRules(manip);
    plant->AddRules(*rules);

    int step = 0;
    PoseCmd strip = kPoseAlgaeReefL3;
    strip.algae_roller_rps = 14.0;
    for (int i = 0; i < 260 && manip.algae_grasp() < 0; ++i) {
      StepTicks(*plant, substeps, step, 1, Mode::kTeleop, strip);
    }
    ASSERT_GE(manip.algae_grasp(), 0)
        << "algae_roller failed to strip bare-pipe Face 0 L3 Reef Algae";

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 2.50, 5.60, 0.0,
                     kPoseAlgaeReefL3, 450, 0.15, 0.15);
    EXPECT_GE(rules->reefscape_match_snapshot().blue_reef_algae_stripped_count,
              1u);

    DriveToFieldPose(*plant, substeps, step, Mode::kTeleop, 7.65, 5.60, 0.0,
                     kPoseAlgaeBarge, 650, 0.06, 0.04);
    StepTicks(*plant, substeps, step, 160, Mode::kTeleop, kPoseAlgaeBarge);

    PoseCmd eject = kPoseAlgaeBarge;
    eject.algae_roller_rps = -20.0;
    StepTicks(*plant, substeps, step, 50, Mode::kTeleop, eject);
    EXPECT_LT(manip.algae_grasp(), 0);
    StepTicks(*plant, substeps, step, 180, Mode::kTeleop, kPoseAlgaeBarge);

    const auto snap = rules->reefscape_match_snapshot();
    const int a0 = mj_name2id(plant->model(), mjOBJ_BODY, "algae_00");
    const mjtNum* pa = plant->data()->xpos + 3 * a0;
    const mjtNum* ha = plant->data()->site_xpos + 3 * mj_name2id(plant->model(), mjOBJ_SITE, "algae_hold");
    EXPECT_EQ(snap.blue_barge_count, 1u)
        << "Algae did not score in Blue Barge Net (Blue half y in [4.19, 7.85]); "
        << "algae_00=(" << pa[0] << "," << pa[1] << "," << pa[2] << ") "
        << "algae_hold=(" << ha[0] << "," << ha[1] << "," << ha[2] << ")";
    EXPECT_EQ(rules->match_state().blue_points_count(), 4u);
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
