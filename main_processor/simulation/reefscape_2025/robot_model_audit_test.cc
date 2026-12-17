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

constexpr double kRobotStartXM = 7.15;
constexpr double kRobotStartYM = 4.026;
constexpr double kMaxInitialPenetrationM = 0.002;
constexpr double kDropDurationS = 1.0;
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
constexpr double kAlgaeRadiusM = 0.206375;
constexpr double kAlgaeMassKg = 0.60;
constexpr double kThinSlabThicknessM = 0.01;

constexpr double kDriveGear = 6.75;
constexpr double kSteerGear = 21.428571;
constexpr double kElevatorGear = 9.0;
constexpr double kWristGear = 25.0;
constexpr double kRollerGear = 2.0;
constexpr double kFunnelGear = 3.0;
constexpr double kIntakePivotGear = 30.0;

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
      Motor("elevator_leader", kElevatorGear),
      Motor("elevator_follower", kElevatorGear),
      Motor("wrist_motor", kWristGear),
      Motor("coral_roller", kRollerGear),
      Motor("algae_roller", kRollerGear),
      Motor("funnel_roller_motor", kFunnelGear),
      Motor("intake_pivot_motor", kIntakePivotGear),
      Motor("intake_roller_motor", kRollerGear),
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

}  // namespace
}  // namespace talos::simulation::mujoco
