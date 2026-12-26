// REQ-R2: Audits the compiled 2025 REEFSCAPE robot (mujoco/robot.xml) mounted
// on reefscape_2025.xml via //talOS/simulation/mujoco:model_audit (static
// AuditCompiledModel plus dynamic scenarios S1 drop/settle, S2 dual-axis tilt
// sweep, S3 push & passive energy monotonicity, S6 joint articulation sweep,
// and S10 high-speed thin-slab non-tunneling).

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/process/runfile_test_support.h"
#include "talOS/simulation/mujoco/model_audit.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

constexpr double kRobotStartXM = 1.6241;
constexpr double kRobotStartYM = 0.0;
constexpr double kMaxInitialPenetrationM = 0.002;
constexpr double kDropDurationS = 1.0;
// The robot as it was disabled in ground_coral_cycle: arm in, shoulder still
// up.
constexpr double kStowingShoulderRad = 1.3;
constexpr double kStowedWristRad = 2.181662;
constexpr double kWristFallS = 2.0;
constexpr double kMinWristFallRad = 0.05;
constexpr double kCadClawMeetsRailsRad = 2.375;  // 136 deg
// 2910's L4_CORAL_BACK: 40.5 in, 100 deg, 146 deg.
constexpr double kBackL4ExtensionM = 1.0287;
constexpr double kBackL4ShoulderRad = 1.745329;
constexpr double kBackL4WristRad = 2.548181;
constexpr double kMaxTiltDeg = 60.0;
constexpr double kTiltStepDeg = 2.0;
constexpr double kMinRobotStaticMu = 0.85;
constexpr double kMaxRobotStaticMu = 1.35;
constexpr double kMaxTiltIsotropySpread = 0.15;
constexpr double kPushSpeedMps = 2.0;
constexpr double kPushDurationS = 1.5;
constexpr double kMaxEnergyIncreaseJ = 0.05;
constexpr double kMinSpeedDecayFraction = 0.05;
constexpr double kMaxSelfPenetrationM = 0.005;
constexpr double kThinSlabSpeedMps = 18.0;
constexpr double kAlgaeThinSlabSpeedMps = 10.0;
constexpr double kAlgaeRadiusM = 0.2032;
constexpr double kAlgaeMassKg = 0.60;
constexpr double kThinSlabThicknessM = 0.01;

constexpr double kDriveGear = 7.03125;
constexpr double kSteerGear = 33.444;
constexpr double kShoulderGear = 120.833333;
constexpr double kExtensionGear = 2.507;
constexpr double kWristGear = 55.709877;
constexpr double kTopRollerGear = 7.111111;
constexpr double kSideRollerGear = 9.523810;

constexpr double kWindingResistanceOhm = 0.0328;
constexpr double kTorqueConstantNmPerA = 0.01937;
constexpr double kBackEmfConstantVPerRadS = 0.01899;
constexpr double kNoLoadDragNmPerRadS = 2e-4;

hardware::sim::PlantMotor Motor(std::string_view name, double gear) {
  return hardware::sim::PlantMotor{
      name,
      gear,
      kTorqueConstantNmPerA,
      kBackEmfConstantVPerRadS,
      kWindingResistanceOhm,
      kNoLoadDragNmPerRadS,
  };
}

std::vector<hardware::sim::PlantMotor> RobotMotors() {
  return {
      Motor("back_left_drive", kDriveGear),
      Motor("back_left_steer", kSteerGear),
      Motor("back_right_drive", kDriveGear),
      Motor("back_right_steer", kSteerGear),
      Motor("front_left_drive", kDriveGear),
      Motor("front_left_steer", kSteerGear),
      Motor("front_right_drive", kDriveGear),
      Motor("front_right_steer", kSteerGear),
      Motor("shoulder_leader", kShoulderGear),
      Motor("shoulder_follower", kShoulderGear),
      Motor("extension_leader", kExtensionGear),
      Motor("extension_follower", kExtensionGear),
      Motor("wrist_motor", kWristGear),
      Motor("intake_top", kTopRollerGear),
      Motor("intake_left", kSideRollerGear),
      Motor("intake_right", kSideRollerGear),
  };
}

std::unique_ptr<MujocoPlant> MakeCombinedPlant() {
  InstallMujocoProcessHandlers();
  PlantModel model;
  model.field_xml = talos::testing::RunfileFromEnv("FIELD_XML");
  model.robot_xml = talos::testing::RunfileFromEnv("ROBOT_XML");
  model.start_x_m = kRobotStartXM;
  model.start_y_m = kRobotStartYM;
  model.start_yaw_rad = 0.0;
  model.sleeping = false;
  return MakePlant(model, RobotMotors());
}

class RobotModelAuditTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (Shared()) return;
    Shared() = MakeCombinedPlant();
  }

  static std::unique_ptr<MujocoPlant>& Shared() {
    static std::unique_ptr<MujocoPlant> plant;
    return plant;
  }

  static const MujocoPlant& plant() { return *Shared(); }
};

// REQ-R2
TEST_F(RobotModelAuditTest, StaticCompiledAuditPassesWithZeroFindings) {
  StaticAuditOptions opts;
  opts.max_initial_penetration_m = kMaxInitialPenetrationM;
  const StaticAuditReport report = AuditCompiledModel(*plant().model(), opts);
  EXPECT_TRUE(report.ok()) << report.Summary();
  EXPECT_LE(report.max_initial_penetration_m, kMaxInitialPenetrationM);
}

// REQ-R2
TEST_F(RobotModelAuditTest, DynamicS1DropAndSettlePasses) {
  const int robot_root = plant().robot_root_body();
  ASSERT_GT(robot_root, 0);
  const DropSettleReport s1 = RunDropSettleAudit(
      *plant().model(),
      {.target_body = robot_root, .duration_s = kDropDurationS});
  EXPECT_TRUE(s1.passed) << s1.failure;
}

// REQ-R2
TEST_F(RobotModelAuditTest, DynamicS2TiltSweepIsIsotropicAndCalibrated) {
  const int robot_root = plant().robot_root_body();
  ASSERT_GT(robot_root, 0);
  const TiltSweepReport s2 =
      RunTiltSweepAudit(*plant().model(), {.target_body = robot_root,
                                           .max_tilt_deg = kMaxTiltDeg,
                                           .step_tilt_deg = kTiltStepDeg});
  EXPECT_TRUE(s2.passed) << s2.failure;
  for (double mu : s2.implied_mu) {
    EXPECT_GE(mu, kMinRobotStaticMu);
    EXPECT_LE(mu, kMaxRobotStaticMu);
  }
  const auto [min_mu, max_mu] =
      std::minmax_element(s2.implied_mu.begin(), s2.implied_mu.end());
  EXPECT_LE(*max_mu - *min_mu, kMaxTiltIsotropySpread);
}

// REQ-R2
TEST_F(RobotModelAuditTest, DynamicS3PushAndPassiveEnergyMonotonicity) {
  const mjModel& m = *plant().model();
  const int algae_mark = mj_name2id(&m, mjOBJ_BODY, "algae_12");
  ASSERT_GT(algae_mark, 0);
  const PushEnergyReport s3 = RunPushAndEnergyAudit(
      m, {.target_body = algae_mark,
          .push_speed_mps = kPushSpeedMps,
          .duration_s = kPushDurationS,
          .max_energy_increase_j = kMaxEnergyIncreaseJ,
          .min_speed_decay_fraction = kMinSpeedDecayFraction});
  EXPECT_TRUE(s3.passed) << s3.failure;
  EXPECT_LE(s3.peak_energy_j, s3.initial_energy_j + kMaxEnergyIncreaseJ);
}

// REQ-R2
TEST_F(RobotModelAuditTest, DynamicS6ArticulationSweepAcrossLimitedJoints) {
  const int robot_root = plant().robot_root_body();
  ASSERT_GT(robot_root, 0);
  const ArticulationSweepReport s6 = RunArticulationSweepAudit(
      *plant().model(), {.root_body = robot_root,
                         .max_self_penetration_m = kMaxSelfPenetrationM});
  EXPECT_TRUE(s6.passed) << s6.failure;
  EXPECT_GE(s6.joints_swept, 3);
  EXPECT_LE(s6.max_self_penetration_m, kMaxSelfPenetrationM);
}

// REQ-R2
TEST_F(RobotModelAuditTest, DynamicS10HighSpeedThinSlabDoesNotTunnel) {
  const ThinSlabReport s10_default = RunThinSlabTunnelingAudit(
      *plant().model(), {.launch_speed_mps = kThinSlabSpeedMps,
                         .slab_thickness_m = kThinSlabThicknessM});
  EXPECT_TRUE(s10_default.passed) << s10_default.failure;
  EXPECT_FALSE(s10_default.tunneled);

  const ThinSlabReport s10_algae = RunThinSlabTunnelingAudit(
      *plant().model(), {.launch_speed_mps = kAlgaeThinSlabSpeedMps,
                         .piece_radius_m = kAlgaeRadiusM,
                         .piece_mass_kg = kAlgaeMassKg,
                         .slab_thickness_m = kThinSlabThicknessM});
  EXPECT_TRUE(s10_algae.passed) << s10_algae.failure;
  EXPECT_FALSE(s10_algae.tunneled);
}

// REQ-R2, REQ-R3: robot disabled while stowing. The wrist falls toward the arm
// and must stop where the claw's upper shaft meets the rails in 2910's CAD.
TEST_F(RobotModelAuditTest, UnpoweredWristStopsShortOfTheRetractedArm) {
  const mjModel* model = plant().model();
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model),
                                                         &mj_deleteData);
  ASSERT_NE(data, nullptr);
  const auto joint_id = [model](const char* joint) {
    return mj_name2id(model, mjOBJ_JOINT, joint);
  };
  // Only the wrist falls: the shoulder and the extension are held, as braked
  // motors hold them, since the stop gives way as the arm slides out.
  const auto hold = [&](const char* joint, double value) {
    data->qpos[model->jnt_qposadr[joint_id(joint)]] = value;
    data->qvel[model->jnt_dofadr[joint_id(joint)]] = 0.0;
  };
  const int wrist = model->jnt_qposadr[joint_id("wrist_hinge")];
  data->qpos[wrist] = kStowedWristRad;
  double max_wrist_rad = kStowedWristRad;
  while (data->time < kWristFallS) {
    hold("shoulder_hinge", kStowingShoulderRad);
    hold("extension_carriage_slide", 0.0);
    mj_step(model, data.get());
    max_wrist_rad = std::max(max_wrist_rad, data->qpos[wrist]);
  }
  EXPECT_GT(max_wrist_rad, kStowedWristRad + kMinWristFallRad);
  EXPECT_LT(max_wrist_rad, kCadClawMeetsRailsRad);
}

// REQ-R3: the stop gives way as the arm extends: 2910 score L4 over the back
// with the wrist folded further than it can be with the arm in.
TEST_F(RobotModelAuditTest, ExtendedArmLetsTheWristReachTheBackL4Pose) {
  const mjModel* model = plant().model();
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model),
                                                         &mj_deleteData);
  ASSERT_NE(data, nullptr);
  const auto limits_active = [&](double extension_m) {
    mj_resetData(model, data.get());
    const auto set = [&](const char* joint, double value) {
      data->qpos[model->jnt_qposadr[mj_name2id(model, mjOBJ_JOINT, joint)]] =
          value;
    };
    set("shoulder_hinge", kBackL4ShoulderRad);
    set("extension_carriage_slide", extension_m);
    set("wrist_hinge", kBackL4WristRad);
    mj_forward(model, data.get());
    return std::count_if(
        data->efc_type, data->efc_type + data->nefc, [](int type) {
          return type == mjCNSTR_LIMIT_JOINT || type == mjCNSTR_LIMIT_TENDON;
        });
  };
  EXPECT_EQ(limits_active(kBackL4ExtensionM), 0);
  EXPECT_GT(limits_active(0.0), 0);
}

}  // namespace
}  // namespace talos::simulation::mujoco
