#include "superstructure/superstructure.h"

#include <gtest/gtest.h>
#include <sys/wait.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>

#include "end_effector/end_effector.h"
#include "end_effector/topics.h"
#include "extension/extension.h"
#include "extension/topics.h"
#include "shoulder/shoulder.h"
#include "shoulder/topics.h"
#include "superstructure/topics.h"
#include "talOS/devices/testing.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/contract_test_suite.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"
#include "wrist/topics.h"
#include "wrist/wrist.h"

namespace superstructure {
namespace {

using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ct = talos::testing;
namespace ds = talos::driver_station;

// Node test matrix (producer): cases 1, 2, 6, 9, and 12.
// matrix: n/a 11 (superstructure maps no operator input to disarm)

constexpr double kRadPerRot = 2.0 * std::numbers::pi;
constexpr double kMetersPerRot = 0.16;

// The configured poses the tests lean on (shoulder rad, extension m, wrist
// rad).
constexpr PoseSetpoint kStow{0.0, 0.0, 2.181662};
constexpr PoseSetpoint kGround{0.0, 0.0, -0.034907};
constexpr PoseSetpoint kL4{1.230457, 1.00965, 0.698132};
constexpr PoseSetpoint kHoldCoral{1.230457, 0.0, 1.396263};
constexpr PoseSetpoint kHoldAlgae{1.570796, 0.0, -0.349066};
constexpr double kBranchClearFrontRad = 1.308997;
constexpr double kPoseToleranceRad = 1e-3;

std::string ConfigPath() {
  return talos::testing::RunfileFromEnv("TALOS_TEST_CONFIG");
}

struct NodeRunResult {
  int status{0};
  std::string output;
};

NodeRunResult RunNode(std::string_view args) {
  const std::string bin = talos::testing::RunfileFromEnv("TALOS_TEST_NODE");
  const std::string cmd = "'" + bin + "' " + std::string{args} + " --config '" +
                          ConfigPath() + "' 2>&1";
  FILE* pipe = ::popen(cmd.c_str(), "r");
  if (pipe == nullptr) {
    throw std::runtime_error("popen failed");
  }
  NodeRunResult result;
  constexpr std::size_t kChunkBytes = 4096;
  char buf[kChunkBytes];
  while (const std::size_t n = std::fread(buf, 1, sizeof buf, pipe)) {
    result.output.append(buf, n);
  }
  const int raw = ::pclose(pipe);
  result.status = WIFEXITED(raw) ? WEXITSTATUS(raw) : -1;
  return result;
}

class SuperstructureTest : public ::testing::Test {
 protected:
  void EnableTeleop() {
    hw.enable();
    hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(20ms);
  }

  void HoldGoal(SuperstructureGoal goal,
                ManipulatorCmd coral_cmd = ManipulatorCmd::IDLE,
                ManipulatorCmd algae_cmd = ManipulatorCmd::IDLE,
                std::chrono::milliseconds duration = 60ms,
                const char* source = "teleop") {
    for (auto t = 0ms; t < duration; t += 20ms) {
      ct::PublishTarget(sim, "superstructure", source,
                        SuperstructureTarget{goal, coral_cmd, algae_cmd});
      sim.step(20ms);
    }
  }

  SuperstructureState State() const {
    const auto msg = sim.latest<SuperstructureState>(topics::kState);
    EXPECT_TRUE(msg.has_value());
    return msg.value_or(SuperstructureState{});
  }

  shoulder::ShoulderState Shoulder() const {
    return sim.latest<shoulder::ShoulderState>(shoulder::topics::kState)
        .value_or(shoulder::ShoulderState{});
  }
  extension::ExtensionState Extension() const {
    return sim.latest<extension::ExtensionState>(extension::topics::kState)
        .value_or(extension::ExtensionState{});
  }
  wrist::WristState Wrist() const {
    return sim.latest<wrist::WristState>(wrist::topics::kState)
        .value_or(wrist::WristState{});
  }
  end_effector::EndEffectorState EndEffector() const {
    return sim
        .latest<end_effector::EndEffectorState>(end_effector::topics::kState)
        .value_or(end_effector::EndEffectorState{});
  }

  void SetRange(const char* name, bool detected) {
    constexpr double kCoralDistanceM = 0.01;
    constexpr double kFloorDistanceM = 0.13;
    hw.set_canrange("end_effector", name,
                    detected ? kCoralDistanceM : kFloorDistanceM, detected);
  }

  // Puts the still arm at `pose`.
  void PlaceArm(const PoseSetpoint& pose) {
    PlaceShoulder(pose.shoulder_angle_rad);
    PlaceExtension(pose.extension_length_m);
    hw.set_motor("wrist", "wrist_motor", pose.wrist_angle_rad / kRadPerRot,
                 0.0);
    hw.set_cancoder("wrist", "wrist_encoder", pose.wrist_angle_rad / kRadPerRot,
                    0.0);
  }
  void PlaceShoulder(double rad) {
    hw.set_motor("shoulder", "shoulder_leader", rad / kRadPerRot, 0.0);
    hw.set_cancoder("shoulder", "shoulder_encoder", rad / kRadPerRot, 0.0);
  }
  void PlaceExtension(double length_m) {
    hw.set_motor("extension", "extension_leader", length_m / kMetersPerRot,
                 0.0);
  }

  double ShoulderCommandRad() const {
    const auto t =
        ct::LatestTarget<shoulder::ShoulderTarget>(sim, "shoulder", "super");
    return t.has_value() ? t->message.target_angle_rad()
                         : std::numeric_limits<double>::quiet_NaN();
  }
  double ExtensionCommandM() const {
    const auto t =
        ct::LatestTarget<extension::ExtensionTarget>(sim, "extension", "super");
    return t.has_value() ? t->message.target_length_m()
                         : std::numeric_limits<double>::quiet_NaN();
  }
  double WristCommandRad() const {
    const auto t = ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
    return t.has_value() ? t->message.target_angle_rad()
                         : std::numeric_limits<double>::quiet_NaN();
  }

  void ExpectArmAt(const PoseSetpoint& pose) const {
    EXPECT_NEAR(Shoulder().angle_rad(), pose.shoulder_angle_rad,
                kPoseToleranceRad);
    EXPECT_NEAR(Extension().length_m(), pose.extension_length_m, 1e-3);
    EXPECT_NEAR(Wrist().angle_rad(), pose.wrist_angle_rad, kPoseToleranceRad);
  }

  void ExpectAllLanesReleased() const {
    const auto s =
        ct::LatestTarget<shoulder::ShoulderTarget>(sim, "shoulder", "super");
    const auto e =
        ct::LatestTarget<extension::ExtensionTarget>(sim, "extension", "super");
    const auto w = ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    EXPECT_TRUE(!s.has_value() || s->active == 0);
    EXPECT_TRUE(!e.has_value() || e->active == 0);
    EXPECT_TRUE(!w.has_value() || w->active == 0);
    EXPECT_TRUE(!ee.has_value() || ee->active == 0);
  }

  Sim sim{ConfigPath()};
  shoulder::Shoulder& shoulder = sim.add<shoulder::Shoulder>("shoulder");
  extension::Extension& extension = sim.add<extension::Extension>("extension");
  wrist::Wrist& wrist = sim.add<wrist::Wrist>("wrist");
  end_effector::EndEffector& end_effector =
      sim.add<end_effector::EndEffector>("end_effector");
  Superstructure& superstructure = sim.add<Superstructure>("superstructure");
  SimHardware hw{sim};
};

// REQ-SAFE-50
TEST_F(SuperstructureTest, SendsAtALiveInput) {
  EnableTeleop();
  hw.ideal_motors();

  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 160ms);
  EXPECT_EQ(State().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_TRUE(State().at_goal());
  EXPECT_TRUE(State().transit_safe());
  EXPECT_TRUE(State().enabled());
  ExpectArmAt(kL4);

  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::EJECT,
           ManipulatorCmd::IDLE, 60ms);
  // Reef-facing poses put the claw's rear over the branch.
  EXPECT_EQ(EndEffector().mode(),
            end_effector::IntakeMode::EJECT_CORAL_BACKWARD);
  EXPECT_GT(hw.motor_request("end_effector", "intake_left").demand, 0.0);
  EXPECT_GT(hw.motor_request("end_effector", "intake_right").demand, 0.0);

  HoldGoal(SuperstructureGoal::ALGAE_BARGE, ManipulatorCmd::IDLE,
           ManipulatorCmd::EJECT, 160ms);
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::ALGAE_BARGE);
  EXPECT_TRUE(State().at_goal());
  EXPECT_EQ(EndEffector().mode(), end_effector::IntakeMode::EJECT_ALGAE_NET);
}

TEST_F(SuperstructureTest, NoGoalCountsAsStow) {
  EnableTeleop();
  hw.ideal_motors();
  sim.step(140ms);
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::STOW);
  EXPECT_TRUE(State().at_goal());
  ExpectArmAt(kStow);
}

// REQ-SAFE-50: coming down from an L4 branch, the shoulder first swings inboard
// at constant extension; then it holds while the extension retracts; only then
// does it slew more than 40 deg.
TEST_F(SuperstructureTest, LeavingL4ClearsTheBranchThenRetractsThenSlews) {
  EnableTeleop();
  PlaceArm(kL4);
  sim.step(20ms);
  const auto hold_ground = [&](std::chrono::milliseconds duration) {
    HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::INTAKE,
             ManipulatorCmd::IDLE, duration);
  };

  hold_ground(60ms);
  EXPECT_NEAR(ShoulderCommandRad(), kBranchClearFrontRad, 1e-6);
  EXPECT_NEAR(ExtensionCommandM(), kL4.extension_length_m, 1e-6);
  EXPECT_FALSE(State().transit_safe());
  EXPECT_FALSE(State().at_goal());
  // The rollers wait for the extension.
  EXPECT_EQ(EndEffector().mode(), end_effector::IntakeMode::OFF);

  PlaceShoulder(kBranchClearFrontRad);
  hold_ground(60ms);
  EXPECT_NEAR(ShoulderCommandRad(), kBranchClearFrontRad, 1e-6);
  EXPECT_LE(ExtensionCommandM(), 0.05);
  EXPECT_FALSE(State().transit_safe());

  // Still too long to slew: the hold angle does not follow a sagging arm.
  PlaceExtension(0.50);
  PlaceShoulder(kBranchClearFrontRad - 0.02);
  hold_ground(60ms);
  EXPECT_NEAR(ShoulderCommandRad(), kBranchClearFrontRad, 1e-6);
  EXPECT_LE(ExtensionCommandM(), 0.05);
  EXPECT_FALSE(State().transit_safe());

  PlaceExtension(0.10);
  hold_ground(60ms);
  EXPECT_TRUE(State().transit_safe());
  EXPECT_NEAR(ShoulderCommandRad(), kGround.shoulder_angle_rad, 1e-6);
  EXPECT_LE(ExtensionCommandM(), 0.05);
  EXPECT_EQ(EndEffector().mode(),
            end_effector::IntakeMode::COLLECT_CORAL_STRAIGHT);

  hw.ideal_motors();
  hold_ground(120ms);
  EXPECT_TRUE(State().at_goal());
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_GROUND_INTAKE);
  ExpectArmAt(kGround);
}

// REQ-SAFE-50: Rising from the ground to L4 must keep the extension retracted
// <= 0.05 m while the shoulder is > 40 deg away, then extend once the shoulder
// clears the threshold.
TEST_F(SuperstructureTest,
       LowToHighShoulderSlewHoldsExtensionRetractedUntilWithinThreshold) {
  EnableTeleop();
  PlaceArm(kGround);
  sim.step(20ms);

  HoldGoal(SuperstructureGoal::CORAL_L4);
  EXPECT_TRUE(State().transit_safe());
  EXPECT_NEAR(ShoulderCommandRad(), kL4.shoulder_angle_rad, 1e-6);
  EXPECT_LE(ExtensionCommandM(), 0.05);
  EXPECT_FALSE(State().at_goal());

  // |1.230 - 0.60| = 0.63 rad is inside 40 deg.
  PlaceShoulder(0.60);
  HoldGoal(SuperstructureGoal::CORAL_L4);
  EXPECT_NEAR(ExtensionCommandM(), kL4.extension_length_m, 1e-6);
  EXPECT_NEAR(WristCommandRad(), kL4.wrist_angle_rad, 1e-6);
}

// REQ-R3: a Coral at the mouth keeps the rollers drawing; once the rear
// CANrange sees it, the arm lifts it to the hold pose with the goal unchanged.
TEST_F(SuperstructureTest, GroundIntakeLiftsTheCoralOnceItIsSeated) {
  EnableTeleop();
  hw.ideal_motors();
  const auto intake = [&](std::chrono::milliseconds duration) {
    HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::INTAKE,
             ManipulatorCmd::IDLE, duration);
  };
  SetRange("coral_front", true);
  intake(160ms);
  EXPECT_FALSE(State().has_coral());
  EXPECT_EQ(EndEffector().mode(),
            end_effector::IntakeMode::COLLECT_CORAL_STRAIGHT);
  ExpectArmAt(kGround);

  SetRange("coral_back", true);
  intake(260ms);
  EXPECT_TRUE(State().has_coral());
  EXPECT_FALSE(State().has_coral_horizontal());
  EXPECT_EQ(EndEffector().mode(),
            end_effector::IntakeMode::HOLD_CORAL_STRAIGHT);
  ExpectArmAt(kHoldCoral);

  // Without an intake the claw holds the Coral down at the floor.
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 40ms);
  EXPECT_EQ(EndEffector().mode(),
            end_effector::IntakeMode::HOLD_CORAL_STRAIGHT);
  ExpectArmAt(kGround);
  intake(40ms);
  ExpectArmAt(kHoldCoral);

  // Indexed off the rear CANrange it is still held; gone from both it is not.
  SetRange("coral_back", false);
  intake(40ms);
  EXPECT_TRUE(State().has_coral());
  SetRange("coral_front", false);
  intake(40ms);
  EXPECT_FALSE(State().has_coral());
}

// REQ-CONTRACT-47: a CANrange that stops reporting is no evidence of a Coral.
TEST_F(SuperstructureTest, LostRangeFailsClosedOnHasCoral) {
  EnableTeleop();
  hw.ideal_motors();
  SetRange("coral_back", true);
  HoldGoal(SuperstructureGoal::STOW);
  EXPECT_TRUE(State().has_coral());
  hw.set_connected("end_effector", "coral_front_left", false);
  HoldGoal(SuperstructureGoal::STOW);
  EXPECT_FALSE(State().has_coral());
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, DisconnectedSubsystemReleasesAllTargetLanes) {
  EnableTeleop();
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 160ms);
  ASSERT_TRUE(State().enabled());

  hw.set_connected("wrist", "wrist_motor", false);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 40ms);
  EXPECT_FALSE(State().enabled());
  EXPECT_FALSE(State().transit_safe());
  EXPECT_FALSE(State().at_goal());
  ExpectAllLanesReleased();
}

// REQ-SAFE-02
TEST_F(SuperstructureTest, DisabledRobotReleasesItsLanes) {
  EnableTeleop();
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 160ms);
  ASSERT_TRUE(State().enabled());

  hw.enable(false);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 40ms);
  EXPECT_FALSE(State().enabled());
  ExpectAllLanesReleased();
}

// REQ-SAFE-07
TEST_F(SuperstructureTest, DriverStationLossReleasesItsLanes) {
  EnableTeleop();
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 160ms);
  ASSERT_TRUE(State().enabled());
  ASSERT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);

  hw.stop_driver_station();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 140ms);
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  EXPECT_FALSE(State().at_goal());
  EXPECT_FALSE(Shoulder().enabled());
  EXPECT_FALSE(Extension().enabled());
  EXPECT_FALSE(Wrist().enabled());
  EXPECT_FALSE(EndEffector().enabled());
  const auto e =
      ct::LatestTarget<extension::ExtensionTarget>(sim, "extension", "super");
  ASSERT_TRUE(e.has_value());
  EXPECT_EQ(e->mode_since_us(), 0u);
  EXPECT_EQ(hw.motor_request("shoulder", "shoulder_leader").mode,
            Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("extension", "extension_leader").mode,
            Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("wrist", "wrist_motor").mode, Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("end_effector", "intake_top").mode,
            Mode::kNeutral);
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, StaleSubsystemReleasesAllTargetLanes) {
  EnableTeleop();
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 160ms);
  ASSERT_TRUE(State().enabled());

  hw.set_connected("shoulder", "shoulder_leader", false);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 40ms);
  EXPECT_FALSE(State().enabled());
  ExpectAllLanesReleased();
}

// REQ-SAFE-07
TEST_F(SuperstructureTest, OtherModesLaneIsIgnored) {
  EnableTeleop();
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 140ms, "auto");
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  ct::ReleaseTarget<SuperstructureTarget>(sim, "superstructure", "auto");

  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(20ms);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 140ms, "teleop");
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 160ms, "auto");
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);
}

// What the end effector reports holding.
struct Piece {
  bool back{false};
  bool front{false};
  bool horizontal{false};
  bool algae{false};
};

class SuperstructureAloneTest : public ::testing::Test {
 protected:
  void EnableTeleop() {
    hw.enable();
    hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(20ms);
  }

  void PublishAllHealthy(const Piece& piece = {},
                         const PoseSetpoint& pose = kStow) {
    const double sh_rad = pose.shoulder_angle_rad;
    const double ext_m = pose.extension_length_m;
    const double wrist_rad = pose.wrist_angle_rad;
    sim.publish(
        shoulder::topics::kState,
        shoulder::ShoulderState{0, sh_rad, sh_rad, 0.0, true, true, true});
    sim.publish(
        extension::topics::kState,
        extension::ExtensionState{0, ext_m, ext_m, 0.0, true, true, true});
    sim.publish(wrist::topics::kState,
                wrist::WristState{0, wrist_rad, wrist_rad, true, true, true});
    sim.publish(
        end_effector::topics::kState,
        end_effector::EndEffectorState{
            0, 0.0, 0.0, 0.0, end_effector::IntakeMode::OFF,
            end_effector::IntakeAction::NEUTRAL, piece.back, piece.front,
            piece.horizontal, piece.horizontal, true, piece.back || piece.front,
            piece.horizontal, piece.algae, true, true});
  }

  // The intake mode sent for a target while holding `piece`.
  end_effector::IntakeMode ModeSent(SuperstructureGoal goal,
                                    ManipulatorCmd coral_cmd,
                                    ManipulatorCmd algae_cmd,
                                    const Piece& piece) {
    for (int i = 0; i < 2; ++i) {
      PublishAllHealthy(piece);
      ct::PublishTarget(sim, "superstructure", "teleop",
                        SuperstructureTarget{goal, coral_cmd, algae_cmd});
      sim.step(20ms);
    }
    const auto t = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    EXPECT_TRUE(t.has_value() && t->active != 0);
    return t.has_value() ? t->message.mode() : end_effector::IntakeMode::OFF;
  }

  void ExpectAllLanesReleased() const {
    const auto s =
        ct::LatestTarget<shoulder::ShoulderTarget>(sim, "shoulder", "super");
    const auto e =
        ct::LatestTarget<extension::ExtensionTarget>(sim, "extension", "super");
    const auto w = ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    EXPECT_TRUE(!s.has_value() || s->active == 0);
    EXPECT_TRUE(!e.has_value() || e->active == 0);
    EXPECT_TRUE(!w.has_value() || w->active == 0);
    EXPECT_TRUE(!ee.has_value() || ee->active == 0);
  }

  Sim sim{ConfigPath()};
  Superstructure& superstructure = sim.add<Superstructure>("superstructure");
  SimHardware hw{sim};
};

// REQ-R3: 2910's sequencing of the intake by goal, command and held piece.
TEST_F(SuperstructureAloneTest, PicksTheIntakeModeByGoalAndPiece) {
  using enum SuperstructureGoal;
  using end_effector::IntakeMode;
  constexpr ManipulatorCmd kIdle = ManipulatorCmd::IDLE;
  constexpr ManipulatorCmd kIntake = ManipulatorCmd::INTAKE;
  constexpr ManipulatorCmd kEject = ManipulatorCmd::EJECT;
  constexpr Piece kNone{};
  constexpr Piece kEntering{.front = true};
  constexpr Piece kStraight{.back = true, .front = true};
  constexpr Piece kAcross{.front = true, .horizontal = true};
  constexpr Piece kAlgae{.algae = true};
  struct Case {
    SuperstructureGoal goal;
    ManipulatorCmd coral;
    ManipulatorCmd algae;
    Piece piece;
    IntakeMode mode;
  };
  const Case cases[] = {
      {STOW, kIdle, kIdle, kNone, IntakeMode::OFF},
      {STOW, kIdle, kIdle, kStraight, IntakeMode::HOLD_CORAL_STRAIGHT},
      {STOW, kIdle, kIdle, kAcross, IntakeMode::HOLD_CORAL_HORIZONTAL},
      {STOW, kIdle, kIdle, kAlgae, IntakeMode::COLLECT_ALGAE},
      {CORAL_GROUND_INTAKE, kIntake, kIdle, kNone,
       IntakeMode::COLLECT_CORAL_STRAIGHT},
      {CORAL_GROUND_INTAKE, kIntake, kIdle, kEntering,
       IntakeMode::COLLECT_CORAL_STRAIGHT},
      {CORAL_GROUND_INTAKE, kIntake, kIdle, kStraight,
       IntakeMode::HOLD_CORAL_STRAIGHT},
      {CORAL_GROUND_INTAKE, kIdle, kIdle, kStraight,
       IntakeMode::HOLD_CORAL_STRAIGHT},
      {CORAL_STATION, kIntake, kIdle, kNone, IntakeMode::COLLECT_CORAL_STATION},
      {CORAL_GROUND_HORIZONTAL, kIntake, kIdle, kNone,
       IntakeMode::COLLECT_CORAL_HORIZONTAL},
      {CORAL_GROUND_HORIZONTAL, kIntake, kIdle, kStraight,
       IntakeMode::COLLECT_CORAL_HORIZONTAL},
      {CORAL_GROUND_HORIZONTAL, kIntake, kIdle, kAcross,
       IntakeMode::HOLD_CORAL_HORIZONTAL},
      {CORAL_GROUND_HORIZONTAL, kIdle, kIdle, kAcross,
       IntakeMode::HOLD_CORAL_HORIZONTAL},
      {CORAL_L3, kIdle, kIdle, kStraight, IntakeMode::HOLD_CORAL_STRAIGHT},
      {CORAL_L1, kIdle, kIdle, kStraight, IntakeMode::INDEX_CORAL_BACKWARD},
      {CORAL_L2, kEject, kIdle, kStraight, IntakeMode::EJECT_CORAL_BACKWARD},
      {CORAL_L1, kEject, kIdle, kStraight, IntakeMode::EJECT_CORAL_L1},
      {CORAL_L4, kEject, kIdle, kAcross, IntakeMode::EJECT_CORAL_L1},
      {STOW, kEject, kIdle, kStraight, IntakeMode::EJECT_CORAL_FORWARD},
      {ALGAE_REEF_L2, kIdle, kIntake, kNone, IntakeMode::COLLECT_ALGAE},
      {ALGAE_PROCESSOR, kEject, kEject, kAlgae,
       IntakeMode::EJECT_ALGAE_PROCESSOR},
      {ALGAE_BARGE, kEject, kEject, kAlgae, IntakeMode::EJECT_ALGAE_NET},
      {CORAL_L4, kEject, kEject, kStraight, IntakeMode::EJECT_CORAL_BACKWARD},
  };
  EnableTeleop();
  for (const Case& c : cases) {
    SCOPED_TRACE(std::string{EnumNameSuperstructureGoal(c.goal)} + " -> " +
                 end_effector::EnumNameIntakeMode(c.mode));
    // Let go of the last case's piece and eject.
    static_cast<void>(ModeSent(STOW, kIdle, kIdle, kNone));
    EXPECT_EQ(ModeSent(c.goal, c.coral, c.algae, c.piece), c.mode);
  }
}

// REQ-R3: as 2910's, the Coral is held for the swing and moved out to the mouth
// once the arm is at the branch; a knock to the arm does not draw it back in.
TEST_F(SuperstructureAloneTest, IndexesTheCoralOnceTheArmArrives) {
  using end_effector::IntakeMode;
  constexpr Piece kStraight{.back = true, .front = true};
  const auto mode_at = [&](SuperstructureGoal goal, const PoseSetpoint& arm) {
    for (int i = 0; i < 2; ++i) {
      PublishAllHealthy(kStraight, arm);
      ct::PublishTarget(sim, "superstructure", "teleop",
                        SuperstructureTarget{goal, ManipulatorCmd::IDLE,
                                             ManipulatorCmd::IDLE});
      sim.step(20ms);
    }
    const auto t = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    return t.has_value() ? t->message.mode() : IntakeMode::OFF;
  };
  PoseSetpoint knocked = kL4;
  knocked.shoulder_angle_rad += 0.1;
  EnableTeleop();
  EXPECT_EQ(mode_at(SuperstructureGoal::CORAL_L4, kStow),
            IntakeMode::HOLD_CORAL_STRAIGHT);
  EXPECT_EQ(mode_at(SuperstructureGoal::CORAL_L4, kL4),
            IntakeMode::INDEX_CORAL_FORWARD);
  EXPECT_EQ(mode_at(SuperstructureGoal::CORAL_L4, knocked),
            IntakeMode::INDEX_CORAL_FORWARD);
  EXPECT_EQ(mode_at(SuperstructureGoal::CORAL_L2, kL4),
            IntakeMode::HOLD_CORAL_STRAIGHT);
}

// REQ-R3: both EJECT commands with an Algae held turn the rollers one way until
// the command ends, also once the Algae is no longer detected.
TEST_F(SuperstructureAloneTest, EjectKeepsItsDirectionAfterThePieceIsGone) {
  constexpr ManipulatorCmd kEject = ManipulatorCmd::EJECT;
  EnableTeleop();
  EXPECT_EQ(ModeSent(SuperstructureGoal::STOW, kEject, kEject, {.algae = true}),
            end_effector::IntakeMode::EJECT_ALGAE_PROCESSOR);
  EXPECT_EQ(ModeSent(SuperstructureGoal::STOW, kEject, kEject, {}),
            end_effector::IntakeMode::EJECT_ALGAE_PROCESSOR);
}

// REQ-R3: a held Algae rides at 2910's hold pose instead of the stow pose.
TEST_F(SuperstructureAloneTest, StowWithAlgaeHoldsItHigh) {
  EnableTeleop();
  static_cast<void>(ModeSent(SuperstructureGoal::STOW, ManipulatorCmd::IDLE,
                             ManipulatorCmd::IDLE, {.algae = true}));
  const auto t =
      ct::LatestTarget<shoulder::ShoulderTarget>(sim, "shoulder", "super");
  ASSERT_TRUE(t.has_value());
  EXPECT_NEAR(t->message.target_angle_rad(), kHoldAlgae.shoulder_angle_rad,
              1e-6);
}

// REQ-R3: an Algae is lifted by the shoulder; the wrist waits where it was, not
// where it sags to, and follows once the shoulder is nearly up.
TEST_F(SuperstructureAloneTest, LiftingAnAlgaeTheShoulderGoesBeforeTheWrist) {
  constexpr PoseSetpoint kAlgaeGround{0.558505, 0.0, -1.483530};
  constexpr PoseSetpoint kSagged{0.9, 0.0, -1.55};
  constexpr PoseSetpoint kNearlyUp{1.45, 0.0, -1.483530};
  const auto wrist_command = [&](const PoseSetpoint& arm, bool algae) {
    PublishAllHealthy({.algae = algae}, arm);
    ct::PublishTarget(
        sim, "superstructure", "teleop",
        SuperstructureTarget{SuperstructureGoal::ALGAE_GROUND,
                             ManipulatorCmd::IDLE, ManipulatorCmd::INTAKE});
    sim.step(20ms);
    const auto t = ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
    return t.has_value() ? t->message.target_angle_rad()
                         : std::numeric_limits<double>::quiet_NaN();
  };
  EnableTeleop();
  static_cast<void>(wrist_command(kAlgaeGround, false));
  static_cast<void>(wrist_command(kAlgaeGround, true));
  EXPECT_NEAR(wrist_command(kAlgaeGround, true), kAlgaeGround.wrist_angle_rad,
              1e-6);
  EXPECT_NEAR(wrist_command(kSagged, true), kAlgaeGround.wrist_angle_rad, 1e-6);
  EXPECT_NEAR(wrist_command(kNearlyUp, true), kHoldAlgae.wrist_angle_rad, 1e-6);
}

// REQ-SAFE-50
TEST_F(SuperstructureAloneTest, StaleOrNonFiniteSubsystemStateReleasesLanes) {
  EnableTeleop();
  PublishAllHealthy();
  ct::PublishTarget(
      sim, "superstructure", "teleop",
      SuperstructureTarget{SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
                           ManipulatorCmd::IDLE});
  sim.step(20ms);
  const auto live_state = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(live_state.has_value());
  EXPECT_TRUE(live_state->enabled());

  // Step past command_timeout_us (100 ms) without refreshing subsystem states.
  sim.step(120ms);
  const auto stale_state = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(stale_state.has_value());
  EXPECT_FALSE(stale_state->enabled());
  EXPECT_FALSE(stale_state->transit_safe());
  EXPECT_DOUBLE_EQ(stale_state->max_stable_accel_mps2(), 0.0);
  ExpectAllLanesReleased();

  // Refresh healthy states, then inject NaN into extension length_m.
  PublishAllHealthy();
  sim.step(20ms);
  ASSERT_TRUE(sim.latest<SuperstructureState>(topics::kState)->enabled());

  sim.publish(
      extension::topics::kState,
      extension::ExtensionState{0, std::numeric_limits<double>::quiet_NaN(),
                                0.0, 0.0, true, true, true});
  sim.step(20ms);
  const auto nan_state = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(nan_state.has_value());
  EXPECT_FALSE(nan_state->enabled());
  EXPECT_FALSE(nan_state->transit_safe());
  EXPECT_DOUBLE_EQ(nan_state->max_stable_accel_mps2(), 0.0);
  ExpectAllLanesReleased();
}

// REQ-SAFE-09
TEST_F(SuperstructureTest, EarlierGenerationTargetIsIgnored) {
  ct::VerifyEarlierGenerationTargetIgnored(
      sim, hw,
      [&] {
        EnableTeleop();
        hw.ideal_motors();
        HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
                 ManipulatorCmd::IDLE, 160ms);
      },
      [&] { return ct::DriverStationGeneration(sim); },
      ct::DsPacket(ds::kTeleop), ct::DsPacket(ds::kEnabled | ds::kTeleop),
      [&](std::uint64_t before) {
        ct::PublishTarget(
            sim, "superstructure", "teleop",
            SuperstructureTarget{SuperstructureGoal::CORAL_L4,
                                 ManipulatorCmd::IDLE, ManipulatorCmd::IDLE},
            before);
      },
      [&] { EXPECT_EQ(State().goal(), SuperstructureGoal::STOW); },
      [&] {
        HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
                 ManipulatorCmd::IDLE, 160ms);
        EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);
      });
}

// REQ-RT-06
TEST_F(SuperstructureTest, UpdateDoesNotAllocate) {
  if (const auto why = ct::AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  EnableTeleop();
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 160ms);
  ct::PublishTarget(
      sim, "superstructure", "teleop",
      SuperstructureTarget{SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
                           ManipulatorCmd::IDLE});
  ct::AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_TRUE(State().at_goal());
}

// REQ-CONTRACT-18
TEST(SuperstructureParameters, BadParameterFailsConstruction) {
  const auto make_toml = [](std::string_view extra) {
    return std::string{R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.superstructure]
)"} + std::string{extra} +
           R"(
[subsystems.shoulder.motors.shoulder_leader]
type = "TalonFX"
can_id = 19
[subsystems.extension.motors.extension_leader]
type = "TalonFX"
can_id = 11
[subsystems.wrist.motors.wrist_motor]
type = "TalonFX"
can_id = 13
[subsystems.end_effector.motors.intake_top]
type = "TalonFX"
can_id = 16
[subsystems.end_effector.motors.intake_right]
type = "TalonFX"
can_id = 17
[subsystems.end_effector.motors.intake_left]
type = "TalonFX"
can_id = 18
[subsystems.end_effector.sensors.coral_back]
type = "CANrange"
can_id = 1
[subsystems.end_effector.sensors.coral_front]
type = "CANrange"
can_id = 2
[subsystems.end_effector.sensors.coral_front_right]
type = "CANrange"
can_id = 3
[subsystems.end_effector.sensors.coral_front_left]
type = "CANrange"
can_id = 4
)";
  };

  for (const auto& [setting, key] :
       std::initializer_list<std::pair<const char*, const char*>>{
           {"target_source = \"\"", "target_source"},
           {"shoulder_retract_threshold_rad = 0.0",
            "shoulder_retract_threshold_rad"},
           {"safe_retract_extension_m = -0.1", "safe_retract_extension_m"},
           {"safe_retract_extension_m = 0.20\nmax_slew_extension_m = 0.10",
            "max_slew_extension_m"},
           {"safe_slew_wrist_min_rad = 1.5\nsafe_slew_wrist_max_rad = 1.0",
            "safe_slew_wrist_max_rad"},
           {"transit_extension_tolerance_m = 0.0",
            "transit_extension_tolerance_m"},
           {"poses.coral_l4.extension_length_m = nan",
            "poses.coral_l4.extension_length_m"},
           {"piece_debounce_s = -0.05", "piece_debounce_s"},
           {"branch_clear_front_rad = 1.6\nbranch_clear_back_rad = 1.5",
            "branch_clear_back_rad"},
           {"max_collect_extension_m = 0.0", "max_collect_extension_m"},
           {"balance.base_height_m = 0.0", "balance.base_height_m"},
           {"balance.base_height_m = -0.1", "balance.base_height_m"},
           {"balance.arm_m = -0.05", "balance.arm_m"},
           {"balance.per_extension = -0.05", "balance.per_extension"},
           {"balance.half_wheelbase_m = 0.0", "balance.half_wheelbase_m"},
           {"balance.half_wheelbase_m = -0.2", "balance.half_wheelbase_m"},
           {"balance.half_track_m = 0.0", "balance.half_track_m"},
           {"balance.half_track_m = -0.2", "balance.half_track_m"},
           {"balance.margin = 0.0", "balance.margin"},
           {"balance.margin = 1.05", "balance.margin"},
           {"balance.shoulder_vel_margin_per_radps = -0.01",
            "balance.shoulder_vel_margin_per_radps"},
           {"balance.extension_vel_margin_per_mps = -0.01",
            "balance.extension_vel_margin_per_mps"},
           {"balance.min_motion_margin = 0.0", "balance.min_motion_margin"},
           {"balance.margin = 0.50\nbalance.min_motion_margin = 0.55",
            "balance.min_motion_margin"},
           {"balance.lookahead_s = -0.1", "balance.lookahead_s"},
           {"balance.shoulder_speed_radps = 0.0",
            "balance.shoulder_speed_radps"},
           {"balance.extension_speed_mps = 0.0", "balance.extension_speed_mps"},
           {"balance.max_accel_fall_rate_mps3 = -1.0",
            "balance.max_accel_fall_rate_mps3"},
           {"balance.max_accel_rise_rate_mps3 = -1.0",
            "balance.max_accel_rise_rate_mps3"},
           {"balance.base_forward_m = 0.288925\n"
            "balance.half_wheelbase_m = 0.288925",
            "balance.base_forward_m"},
           {"balance.base_forward_m = -0.30\n"
            "balance.half_wheelbase_m = 0.288925",
            "balance.base_forward_m"},
       }) {
    SCOPED_TRACE(setting);
    auto s = Sim::FromToml(make_toml(setting));
    try {
      s.add<Superstructure>("superstructure");
      ADD_FAILURE() << "accepted invalid " << key;
    } catch (const std::invalid_argument& err) {
      EXPECT_NE(std::string{err.what()}.find(key), std::string::npos)
          << err.what();
    }
  }
}

// REQ-SAFE-50: piece_debounce_s delays has_coral after the rear CANrange trips;
// losing the Coral clears it at once.
TEST(SuperstructureDebounceTest, PieceDebounceDelaysHasCoral) {
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.shoulder]
period_us = 10000
[subsystems.shoulder.targets]
teleop = ["super"]
[subsystems.shoulder.motors.shoulder_leader]
type = "TalonFX"
can_id = 19
max_velocity_rps = 1.0
[subsystems.extension]
period_us = 10000
[subsystems.extension.targets]
teleop = ["super"]
[subsystems.extension.motors.extension_leader]
type = "TalonFX"
can_id = 11
max_velocity_rps = 35.0
[subsystems.wrist]
period_us = 10000
[subsystems.wrist.targets]
teleop = ["super"]
[subsystems.wrist.motors.wrist_motor]
type = "TalonFX"
can_id = 13
max_velocity_rps = 2.0
[subsystems.end_effector]
period_us = 10000
[subsystems.end_effector.targets]
teleop = ["super"]
[subsystems.end_effector.motors.intake_top]
type = "TalonFX"
can_id = 16
max_velocity_rps = 40.0
[subsystems.end_effector.motors.intake_right]
type = "TalonFX"
can_id = 17
max_velocity_rps = 40.0
[subsystems.end_effector.motors.intake_left]
type = "TalonFX"
can_id = 18
max_velocity_rps = 40.0
[subsystems.end_effector.sensors.coral_back]
type = "CANrange"
can_id = 1
[subsystems.end_effector.sensors.coral_front]
type = "CANrange"
can_id = 2
[subsystems.end_effector.sensors.coral_front_right]
type = "CANrange"
can_id = 3
[subsystems.end_effector.sensors.coral_front_left]
type = "CANrange"
can_id = 4
[subsystems.superstructure]
period_us = 10000
target_source = "super"
piece_debounce_s = 0.10
)");
  sim.add<shoulder::Shoulder>("shoulder");
  sim.add<extension::Extension>("extension");
  sim.add<wrist::Wrist>("wrist");
  sim.add<end_effector::EndEffector>("end_effector");
  sim.add<Superstructure>("superstructure");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kTeleop));
  hw.ideal_motors();
  sim.step(20ms);

  auto step_intake = [&](std::chrono::milliseconds dur) {
    for (auto t = 0ms; t < dur; t += 20ms) {
      ct::PublishTarget(
          sim, "superstructure", "teleop",
          SuperstructureTarget{SuperstructureGoal::CORAL_STATION,
                               ManipulatorCmd::INTAKE, ManipulatorCmd::IDLE});
      sim.step(20ms);
    }
  };

  const auto see_coral = [&](bool detected) {
    hw.set_canrange("end_effector", "coral_back", detected ? 0.01 : 0.13,
                    detected);
  };
  for (const char* name :
       {"coral_front", "coral_front_left", "coral_front_right"}) {
    hw.set_canrange("end_effector", name, 0.13, false);
  }

  see_coral(true);
  step_intake(40ms);
  const auto early = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(early.has_value());
  EXPECT_FALSE(early->has_coral());

  step_intake(100ms);
  const auto seated = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(seated.has_value());
  EXPECT_TRUE(seated->has_coral());

  see_coral(false);
  step_intake(20ms);
  EXPECT_FALSE(sim.latest<SuperstructureState>(topics::kState)->has_coral());
}

TEST(SuperstructureBinary, DescribeAndReplay) {
  const NodeRunResult desc = RunNode("--describe");
  EXPECT_EQ(desc.status, 0) << desc.output;
  EXPECT_NE(desc.output.find("/superstructure/state"), std::string::npos);

  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::string log =
      std::string{tmp != nullptr ? tmp : "/tmp"} + "/superstructure_test.tlog";
  const NodeRunResult sim_run =
      RunNode("--sim --duration-s 1 --log '" + log + "'");
  ASSERT_EQ(sim_run.status, 0) << sim_run.output;
  const NodeRunResult replay = RunNode("--replay '" + log + "'");
  EXPECT_EQ(replay.status, 0) << replay.output;
  EXPECT_NE(replay.output.find("diverged=0 clean_exit=1"), std::string::npos)
      << replay.output;
}

// REQ-R4: the robot may accelerate less hard the higher its arm is, and an arm
// commanded upward smoothly ramps its acceleration limit down ahead of the
// motion rather than cliff-dropping in a single tick.
TEST_F(SuperstructureTest, ReportsLessStableAccelerationWithTheArmUp) {
  EnableTeleop();
  constexpr double kL4TippingMps2 = 6.5;
  constexpr double kGroundTippingMps2 = 13.3;
  const PoseSetpoint kLow{};
  const PoseSetpoint kL4{1.230457, 1.009650, 0.698132};
  PlaceArm(kLow);
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE);
  const double low_mps2 = State().max_stable_accel_mps2();
  EXPECT_GT(low_mps2, kL4TippingMps2);
  EXPECT_LT(low_mps2, kGroundTippingMps2);

  // Immediately after commanding L4, lookahead + slew limiting begins ramping
  // downward smoothly without jumping straight to the L4 limit in one tick.
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 20ms);
  const double early_raising_mps2 = State().max_stable_accel_mps2();
  EXPECT_LT(early_raising_mps2, low_mps2);
  EXPECT_GT(early_raising_mps2, MaxStableAccelMps2(Balance{}, kL4.shoulder_angle_rad,
                                                   kL4.extension_length_m));

  // Continued command ramps cleanly below the L4 tipping threshold.
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 300ms);
  const double settled_raising_mps2 = State().max_stable_accel_mps2();
  EXPECT_LT(settled_raising_mps2, kL4TippingMps2);
  EXPECT_GT(settled_raising_mps2, 0.5 * kL4TippingMps2);

  PlaceArm(kL4);
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE);
  EXPECT_LT(State().max_stable_accel_mps2(), kL4TippingMps2);
}

// REQ-R4: arm velocity derates max_stable_accel_mps2 while shoulder or
// extension is moving fast, and disabling resets slew state cleanly.
TEST_F(SuperstructureAloneTest,
       DynamicArmVelocityDeratesAndSlewResetsOnDisable) {
  EnableTeleop();
  const auto step_with_vel = [&](const PoseSetpoint& pose,
                                 SuperstructureGoal goal, double sh_vel,
                                 double ext_vel, int ticks) {
    for (int i = 0; i < ticks; ++i) {
      sim.publish(shoulder::topics::kState,
                  shoulder::ShoulderState{0, pose.shoulder_angle_rad,
                                          pose.shoulder_angle_rad, sh_vel, true,
                                          true, true});
      sim.publish(extension::topics::kState,
                  extension::ExtensionState{0, pose.extension_length_m,
                                            pose.extension_length_m, ext_vel,
                                            true, true, true});
      sim.publish(wrist::topics::kState,
                  wrist::WristState{0, pose.wrist_angle_rad,
                                    pose.wrist_angle_rad, true, true, true});
      sim.publish(
          end_effector::topics::kState,
          end_effector::EndEffectorState{
              0, 0.0, 0.0, 0.0, end_effector::IntakeMode::OFF,
              end_effector::IntakeAction::NEUTRAL, false, false, false, false,
              true, false, false, false, true, true});
      ct::PublishTarget(sim, "superstructure", "teleop",
                        SuperstructureTarget{goal, ManipulatorCmd::IDLE,
                                             ManipulatorCmd::IDLE});
      sim.step(10ms);
    }
    const auto st = sim.latest<SuperstructureState>(topics::kState);
    EXPECT_TRUE(st.has_value());
    return st ? st->max_stable_accel_mps2() : 0.0;
  };

  const double static_stow =
      step_with_vel(kStow, SuperstructureGoal::STOW, 0.0, 0.0, 4);
  ASSERT_GT(static_stow, 0.0);

  // Fast shoulder + extension velocity ramps the limit down below static.
  const double moving_stow =
      step_with_vel(kStow, SuperstructureGoal::STOW, 3.5, 2.5, 40);
  EXPECT_LT(moving_stow, static_stow - 1.0);
  EXPECT_GT(moving_stow, kMinStableAccelMps2);

  // Stopping the arm relaxes the limit gently (does not snap back in 1 tick).
  const double first_relax_tick =
      step_with_vel(kStow, SuperstructureGoal::STOW, 0.0, 0.0, 1);
  EXPECT_GT(first_relax_tick, moving_stow);
  EXPECT_LT(first_relax_tick, static_stow);

  // Disabling resets slew history so re-enabling initializes directly to the
  // current static limit rather than ramping up from zero or stale state.
  hw.enable(false);
  const double disabled_accel =
      step_with_vel(kStow, SuperstructureGoal::STOW, 0.0, 0.0, 2);
  EXPECT_DOUBLE_EQ(disabled_accel, 0.0);

  hw.enable(true);
  const double reenabled_accel =
      step_with_vel(kStow, SuperstructureGoal::STOW, 0.0, 0.0, 2);
  EXPECT_NEAR(reenabled_accel, static_stow, 1e-6);
}

// REQ-R4, REQ-SAFE-50: unhealthy or disabled superstructure publishes 0.0 so
// consumers know live balance acceleration is unavailable.
TEST_F(SuperstructureTest,
       ReportsZeroStableAccelerationWhenDisabledOrUnhealthy) {
  EnableTeleop();
  PlaceArm(kStow);
  HoldGoal(SuperstructureGoal::STOW);
  ASSERT_GT(State().max_stable_accel_mps2(), 0.0);

  hw.enable(false);
  HoldGoal(SuperstructureGoal::STOW);
  EXPECT_FALSE(State().enabled());
  EXPECT_DOUBLE_EQ(State().max_stable_accel_mps2(), 0.0);

  hw.enable(true);
  HoldGoal(SuperstructureGoal::STOW);
  ASSERT_TRUE(State().enabled());
  ASSERT_GT(State().max_stable_accel_mps2(), 0.0);

  hw.set_connected("wrist", "wrist_motor", false);
  HoldGoal(SuperstructureGoal::STOW);
  EXPECT_FALSE(State().enabled());
  EXPECT_DOUBLE_EQ(State().max_stable_accel_mps2(), 0.0);
}

// REQ-R4: direct unit coverage of Balance / MaxStableAccelMps2 edge inputs,
// isotropic lateral half-track binding, and unstable-vs-unknown separation.
TEST(BalanceTest, MaxStableAccelHandlesEdgeInputsAndIsotropicBounds) {
  constexpr double kGravityMps2 = 9.81;
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const Balance balance{};

  // Negative extension clamps to 0.0.
  EXPECT_DOUBLE_EQ(MaxStableAccelMps2(balance, 0.5, -0.3),
                   MaxStableAccelMps2(balance, 0.5, 0.0));

  // Negative shoulder clamps sin(shoulder_rad) to 0.0 for height while still
  // projecting forward_m with cos(shoulder_rad).
  const double neg_shoulder = -0.3;
  const double expected_forward =
      balance.base_forward_m + balance.arm_m * std::cos(neg_shoulder);
  const double expected_lever =
      std::min(balance.half_wheelbase_m - std::abs(expected_forward),
               balance.half_track_m);
  EXPECT_DOUBLE_EQ(
      MaxStableAccelMps2(balance, neg_shoulder, 0.0),
      balance.margin * kGravityMps2 * expected_lever / balance.base_height_m);

  // Non-finite inputs and invalid balance structs return the 0.0 unknown
  // sentinel.
  EXPECT_DOUBLE_EQ(MaxStableAccelMps2(balance, kNan, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(MaxStableAccelMps2(balance, 0.0, kNan), 0.0);
  EXPECT_DOUBLE_EQ(MaxStableAccelMps2(balance, kInf, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(MaxStableAccelMps2(balance, 0.0, kInf), 0.0);
  {
    Balance bad = balance;
    bad.base_height_m = 0.0;
    EXPECT_DOUBLE_EQ(MaxStableAccelMps2(bad, 0.0, 0.0), 0.0);
  }
  {
    Balance bad = balance;
    bad.half_track_m = 0.0;
    EXPECT_DOUBLE_EQ(MaxStableAccelMps2(bad, 0.0, 0.0), 0.0);
  }
  {
    Balance bad = balance;
    bad.margin = 1.5;
    EXPECT_DOUBLE_EQ(MaxStableAccelMps2(bad, 0.0, 0.0), 0.0);
  }

  // Statically unstable poses (lever_m <= 0.0) return the minimal positive
  // floor rather than 0.0 so consumers never fall back upward.
  const double unstable_accel = MaxStableAccelMps2(balance, 0.0, 5.0);
  EXPECT_DOUBLE_EQ(unstable_accel, kMinStableAccelMps2);
  EXPECT_GT(unstable_accel, 0.0);

  // When |forward_m| is small, lateral half_track_m binds instead of
  // half_wheelbase_m (e.g. L4 pose and zero-forward-offset pose).
  const double centered_shoulder =
      std::acos(-balance.base_forward_m / balance.arm_m);
  const double centered_height =
      balance.base_height_m + balance.arm_m * std::sin(centered_shoulder);
  const double centered_accel =
      MaxStableAccelMps2(balance, centered_shoulder, 0.0);
  EXPECT_DOUBLE_EQ(centered_accel, balance.margin * kGravityMps2 *
                                       balance.half_track_m / centered_height);

  Balance wider_wheelbase = balance;
  wider_wheelbase.half_wheelbase_m = 0.50;
  EXPECT_DOUBLE_EQ(MaxStableAccelMps2(wider_wheelbase, centered_shoulder, 0.0),
                   centered_accel);

  Balance narrower_track = balance;
  narrower_track.half_track_m = 0.20;
  EXPECT_LT(MaxStableAccelMps2(narrower_track, centered_shoulder, 0.0),
            centered_accel);
}

// REQ-R4: dynamic arm-motion derate, lookahead pose prediction, and asymmetric
// slew-rate limiting behave monotonically and clamp safely.
TEST(BalanceTest, DynamicMotionDerateLookaheadAndSlewLimiting) {
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  const Balance balance{};

  // Velocity derates effective margin symmetrically in sign and floors at
  // min_motion_margin.
  const double static_a = MaxStableAccelMps2(balance, 1.0, 0.2, 0.0, 0.0);
  const double moving_sh_pos = MaxStableAccelMps2(balance, 1.0, 0.2, 3.0, 0.0);
  const double moving_sh_neg = MaxStableAccelMps2(balance, 1.0, 0.2, -3.0, 0.0);
  const double moving_both = MaxStableAccelMps2(balance, 1.0, 0.2, 3.0, 2.0);
  const double clamped_fast =
      MaxStableAccelMps2(balance, 1.0, 0.2, 100.0, 100.0);
  EXPECT_DOUBLE_EQ(moving_sh_pos, moving_sh_neg);
  EXPECT_LT(moving_sh_pos, static_a);
  EXPECT_LT(moving_both, moving_sh_pos);
  EXPECT_NEAR(clamped_fast,
              static_a * (balance.min_motion_margin / balance.margin), 1e-12);
  EXPECT_DOUBLE_EQ(MaxStableAccelMps2(balance, 1.0, 0.2, kNan, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(MaxStableAccelMps2(balance, 1.0, 0.2, 0.0, kNan), 0.0);

  // Lookahead tightens raising STOW -> L4 ahead of the arm without jumping
  // straight to the full L4 static limit, and does not relax early on retract.
  const double stow_a = MaxStableAccelMps2(balance, 0.0, 0.0);
  const double l4_a = MaxStableAccelMps2(balance, 1.230457, 1.009650);
  const double raise_target = TargetStableAccelMps2(
      balance, /*shoulder_rad=*/0.0, /*extension_m=*/0.0, 0.0, 0.0,
      /*cmd_shoulder_rad=*/1.230457, /*cmd_extension_m=*/0.05,
      /*desired_shoulder_rad=*/1.230457, /*desired_extension_m=*/1.009650,
      /*shoulder_retract_threshold_rad=*/0.698132);
  EXPECT_LT(raise_target, stow_a);
  EXPECT_GT(raise_target, l4_a);

  const double retract_target = TargetStableAccelMps2(
      balance, /*shoulder_rad=*/1.230457, /*extension_m=*/1.009650, 0.0, 0.0,
      /*cmd_shoulder_rad=*/1.230457, /*cmd_extension_m=*/0.05,
      /*desired_shoulder_rad=*/0.0, /*desired_extension_m=*/0.0,
      /*shoulder_retract_threshold_rad=*/0.698132);
  EXPECT_DOUBLE_EQ(retract_target, l4_a);

  // Asymmetric slew-rate limiter enforces fall vs rise rates and holds the
  // previous limit on non-positive or non-finite dt_s.
  EXPECT_DOUBLE_EQ(SlewStableAccelMps2(balance, 6.0, 3.0, 0.05),
                   6.0 - balance.max_accel_fall_rate_mps3 * 0.05);
  EXPECT_DOUBLE_EQ(SlewStableAccelMps2(balance, 3.0, 6.0, 0.05),
                   3.0 + balance.max_accel_rise_rate_mps3 * 0.05);
  EXPECT_DOUBLE_EQ(SlewStableAccelMps2(balance, 3.0, 6.0, 0.0), 3.0);
  EXPECT_DOUBLE_EQ(SlewStableAccelMps2(balance, 6.0, 3.0, 0.0), 6.0);
  EXPECT_DOUBLE_EQ(SlewStableAccelMps2(balance, 3.0, 6.0, -0.01), 3.0);
  EXPECT_DOUBLE_EQ(SlewStableAccelMps2(balance, 3.0, 6.0, kNan), 3.0);
  EXPECT_DOUBLE_EQ(SlewStableAccelMps2(balance, 0.0, 4.5, 0.05), 4.5);
  EXPECT_DOUBLE_EQ(SlewStableAccelMps2(balance, 4.5, 0.0, 0.05), 0.0);
}

}  // namespace
}  // namespace superstructure
