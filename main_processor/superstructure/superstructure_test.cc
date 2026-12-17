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

#include "coral_intake/coral_intake.h"
#include "coral_intake/topics.h"
#include "elevator/elevator.h"
#include "elevator/topics.h"
#include "end_effector/end_effector.h"
#include "end_effector/topics.h"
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
constexpr double kMetersPerRot = 0.10;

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

  elevator::ElevatorState Elevator() const {
    return sim.latest<elevator::ElevatorState>(elevator::topics::kState)
        .value_or(elevator::ElevatorState{});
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
  coral_intake::CoralIntakeState Intake() const {
    return sim
        .latest<coral_intake::CoralIntakeState>(coral_intake::topics::kState)
        .value_or(coral_intake::CoralIntakeState{});
  }

  void ExpectAllLanesReleased() const {
    const auto e =
        ct::LatestTarget<elevator::ElevatorTarget>(sim, "elevator", "super");
    const auto w = ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    const auto ci = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
        sim, "coral_intake", "super");
    EXPECT_TRUE(!e.has_value() || e->active == 0);
    EXPECT_TRUE(!w.has_value() || w->active == 0);
    EXPECT_TRUE(!ee.has_value() || ee->active == 0);
    EXPECT_TRUE(!ci.has_value() || ci->active == 0);
  }

  Sim sim{ConfigPath()};
  elevator::Elevator& elevator = sim.add<elevator::Elevator>("elevator");
  wrist::Wrist& wrist = sim.add<wrist::Wrist>("wrist");
  end_effector::EndEffector& end_effector =
      sim.add<end_effector::EndEffector>("end_effector");
  coral_intake::CoralIntake& coral_intake =
      sim.add<coral_intake::CoralIntake>("coral_intake");
  Superstructure& superstructure = sim.add<Superstructure>("superstructure");
  SimHardware hw{sim};
};

// REQ-SAFE-50
TEST_F(SuperstructureTest, SendsAtALiveInput) {
  EnableTeleop();
  hw.ideal_motors();

  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 120ms);
  EXPECT_EQ(State().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_TRUE(State().at_goal());
  EXPECT_TRUE(State().transit_safe());
  EXPECT_TRUE(State().enabled());
  EXPECT_NEAR(Elevator().height_m(), 1.45, 1e-3);
  EXPECT_NEAR(Wrist().angle_rad(), 1.15, 1e-3);
  EXPECT_NEAR(Intake().angle_rad(), 0.0, 1e-3);

  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::EJECT,
           ManipulatorCmd::IDLE, 60ms);
  EXPECT_LT(EndEffector().coral_velocity_rps(), 0.0);

  HoldGoal(SuperstructureGoal::ALGAE_BARGE, ManipulatorCmd::IDLE,
           ManipulatorCmd::EJECT, 120ms);
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::ALGAE_BARGE);
  EXPECT_TRUE(State().at_goal());
  EXPECT_LT(EndEffector().algae_velocity_rps(), 0.0);
}

TEST_F(SuperstructureTest, NoGoalCountsAsStow) {
  EnableTeleop();
  hw.ideal_motors();
  sim.step(100ms);
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::STOW);
  EXPECT_TRUE(State().at_goal());
  EXPECT_NEAR(Elevator().height_m(), 0.05, 1e-3);
  EXPECT_NEAR(Wrist().angle_rad(), 1.35, 1e-3);
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, FrameClearanceTransitWaitsForWristBeforeLowering) {
  EnableTeleop();
  // Start high (1.20 m) with wrist outside safe transit range (2.20 rad
  // > 1.85).
  hw.set_motor("elevator", "elevator_leader", 1.20 / kMetersPerRot, 0.0);
  hw.set_motor("wrist", "wrist_motor", 2.20 / kRadPerRot, 0.0);
  hw.set_cancoder("wrist", "wrist_encoder", 2.20 / kRadPerRot, 0.0);
  hw.set_motor("coral_intake", "intake_pivot_motor", 0.0, 0.0);
  sim.step(20ms);

  // Command ALGAE_GROUND (0.05 m, -0.25 rad) while wrist is still at 2.20 rad.
  // Wrist must be clamped into [0.20, 1.85] and elevator must hold >= 0.42 m.
  HoldGoal(SuperstructureGoal::ALGAE_GROUND, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  const auto elev_hold =
      ct::LatestTarget<elevator::ElevatorTarget>(sim, "elevator", "super");
  const auto wrist_clamp =
      ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
  ASSERT_TRUE(elev_hold.has_value());
  ASSERT_TRUE(wrist_clamp.has_value());
  EXPECT_GE(elev_hold->message.target_height_m(), 0.42);
  EXPECT_GE(wrist_clamp->message.target_angle_rad(), 0.20);
  EXPECT_LE(wrist_clamp->message.target_angle_rad(), 1.85);
  EXPECT_FALSE(State().transit_safe());

  // Move wrist inside [0.20, 1.85]: elevator is now permitted to descend to
  // 0.05 m.
  hw.set_motor("wrist", "wrist_motor", 1.00 / kRadPerRot, 0.0);
  HoldGoal(SuperstructureGoal::ALGAE_GROUND, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  EXPECT_TRUE(State().transit_safe());
  const auto elev_descend =
      ct::LatestTarget<elevator::ElevatorTarget>(sim, "elevator", "super");
  ASSERT_TRUE(elev_descend.has_value());
  EXPECT_DOUBLE_EQ(elev_descend->message.target_height_m(), 0.05);

  // Once elevator arrives at 0.05 m, wrist is allowed to reach final -0.25 rad.
  hw.set_motor("elevator", "elevator_leader", 0.05 / kMetersPerRot, 0.0);
  HoldGoal(SuperstructureGoal::ALGAE_GROUND, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  const auto wrist_final =
      ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
  ASSERT_TRUE(wrist_final.has_value());
  EXPECT_DOUBLE_EQ(wrist_final->message.target_angle_rad(), -0.25);
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, RisingFromLowWaitsForWristClearanceBeforeAscending) {
  EnableTeleop();
  // Start at ALGAE_GROUND (0.05 m, -0.25 rad < 0.20 rad).
  hw.set_motor("elevator", "elevator_leader", 0.05 / kMetersPerRot, 0.0);
  hw.set_motor("wrist", "wrist_motor", -0.25 / kRadPerRot, 0.0);
  hw.set_cancoder("wrist", "wrist_encoder", -0.25 / kRadPerRot, 0.0);
  hw.set_motor("coral_intake", "intake_pivot_motor", 0.0, 0.0);
  sim.step(20ms);

  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  const auto elev_hold =
      ct::LatestTarget<elevator::ElevatorTarget>(sim, "elevator", "super");
  ASSERT_TRUE(elev_hold.has_value());
  EXPECT_NEAR(elev_hold->message.target_height_m(), 0.05, 1e-6);
  EXPECT_FALSE(State().transit_safe());

  hw.set_motor("wrist", "wrist_motor", 0.30 / kRadPerRot, 0.0);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  EXPECT_TRUE(State().transit_safe());
  const auto elev_go =
      ct::LatestTarget<elevator::ElevatorTarget>(sim, "elevator", "super");
  ASSERT_TRUE(elev_go.has_value());
  EXPECT_DOUBLE_EQ(elev_go->message.target_height_m(), 1.45);
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, IntakeDeployGuardStowsWristBeforeRetractingIntake) {
  EnableTeleop();
  // Intake deployed (1.30 rad > 0.15), wrist too low (0.10 rad < 0.50).
  hw.set_motor("elevator", "elevator_leader", 0.05 / kMetersPerRot, 0.0);
  hw.set_motor("wrist", "wrist_motor", 0.10 / kRadPerRot, 0.0);
  hw.set_cancoder("wrist", "wrist_encoder", 0.10 / kRadPerRot, 0.0);
  hw.set_motor("coral_intake", "intake_pivot_motor", 1.30 / kRadPerRot, 0.0);
  sim.step(20ms);

  // Request ALGAE_GROUND (intake_angle_rad = 0.0): intake must stay deployed
  // while wrist raises above wrist_intake_clearance_rad (0.50 rad).
  HoldGoal(SuperstructureGoal::ALGAE_GROUND, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  const auto intake_hold = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
      sim, "coral_intake", "super");
  const auto wrist_clear =
      ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
  ASSERT_TRUE(intake_hold.has_value());
  ASSERT_TRUE(wrist_clear.has_value());
  EXPECT_GE(intake_hold->message.target_angle_rad(), 1.30);
  EXPECT_GE(wrist_clear->message.target_angle_rad(), 0.50);
  EXPECT_FALSE(State().transit_safe());

  // Once wrist clears 0.50 rad, intake retracts to 0.0 rad.
  hw.set_motor("wrist", "wrist_motor", 0.65 / kRadPerRot, 0.0);
  HoldGoal(SuperstructureGoal::ALGAE_GROUND, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  const auto intake_retract = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
      sim, "coral_intake", "super");
  ASSERT_TRUE(intake_retract.has_value());
  EXPECT_DOUBLE_EQ(intake_retract->message.target_angle_rad(), 0.0);
}

// REQ-SAFE-50: Regression test for disabled gravity-droop retract deadlock:
// starting with intake_rad = 1.40, wrist_rad = -0.30 and commanding HANDOFF
// or CORAL_L4 must raise wrist above clearance, command intake to 0.0 without
// chattering while holding wrist >= wrist_intake_clearance_rad_ until
// intake_rad <= 0.15, and only then allow wrist to move to its final target.
TEST_F(SuperstructureTest,
       RetractFromGravityDroopHoldsWristClearWithoutChatter) {
  EnableTeleop();
  // Case A: HANDOFF with final wrist target -0.15 rad (< clearance 0.50).
  hw.set_motor("elevator", "elevator_leader", 0.18 / kMetersPerRot, 0.0);
  hw.set_motor("wrist", "wrist_motor", -0.30 / kRadPerRot, 0.0);
  hw.set_cancoder("wrist", "wrist_encoder", -0.30 / kRadPerRot, 0.0);
  hw.set_motor("coral_intake", "intake_pivot_motor", 1.40 / kRadPerRot, 0.0);
  hw.set_digital_input("coral_intake", "funnel_beam", true);
  hw.set_digital_input("end_effector", "coral_beam", false);
  sim.step(40ms);

  // While wrist < 0.47, intake holds >= 1.40 and wrist commands >= 0.50.
  HoldGoal(SuperstructureGoal::STOW, ManipulatorCmd::IDLE, ManipulatorCmd::IDLE,
           40ms);
  EXPECT_GE(ct::LatestTarget<coral_intake::CoralIntakeTarget>(
                sim, "coral_intake", "super")
                ->message.target_angle_rad(),
            1.40);
  EXPECT_GE(ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super")
                ->message.target_angle_rad(),
            0.50);
  EXPECT_FALSE(State().transit_safe());

  // Wrist just clears 0.47 rad (e.g. 0.48 rad) while intake is still 1.40 rad:
  // intake must switch to 0.0 without chattering, AND wrist must remain
  // clamped >= 0.50 across the whole retract (1.40 -> 0.50 -> 0.20).
  hw.set_motor("wrist", "wrist_motor", 0.48 / kRadPerRot, 0.0);
  for (const double intake_step_rad : {1.40, 0.90, 0.50, 0.20}) {
    hw.set_motor("coral_intake", "intake_pivot_motor",
                 intake_step_rad / kRadPerRot, 0.0);
    HoldGoal(SuperstructureGoal::STOW, ManipulatorCmd::IDLE,
             ManipulatorCmd::IDLE, 40ms);
    const auto ci = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
        sim, "coral_intake", "super");
    const auto wr = ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
    ASSERT_TRUE(ci.has_value());
    ASSERT_TRUE(wr.has_value());
    EXPECT_DOUBLE_EQ(ci->message.target_angle_rad(), 0.0);
    EXPECT_GE(wr->message.target_angle_rad(), 0.50);
    EXPECT_TRUE(State().transit_safe());
  }

  // Once intake_rad <= 0.15, wrist is released to finish descending to -0.15.
  hw.set_motor("coral_intake", "intake_pivot_motor", 0.12 / kRadPerRot, 0.0);
  HoldGoal(SuperstructureGoal::STOW, ManipulatorCmd::IDLE, ManipulatorCmd::IDLE,
           40ms);
  EXPECT_DOUBLE_EQ(ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super")
                       ->message.target_angle_rad(),
                   -0.15);

  // Case B: Deploying intake from 0.0 while wrist is low (-0.30) holds intake
  // at 0.0 until wrist clears 0.50, then deploys cleanly.
  hw.set_digital_input("coral_intake", "funnel_beam", false);
  hw.set_motor("elevator", "elevator_leader", 0.05 / kMetersPerRot, 0.0);
  hw.set_motor("coral_intake", "intake_pivot_motor", 0.0, 0.0);
  hw.set_motor("wrist", "wrist_motor", -0.30 / kRadPerRot, 0.0);
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::INTAKE,
           ManipulatorCmd::IDLE, 40ms);
  EXPECT_DOUBLE_EQ(ct::LatestTarget<coral_intake::CoralIntakeTarget>(
                       sim, "coral_intake", "super")
                       ->message.target_angle_rad(),
                   0.0);
  EXPECT_GE(ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super")
                ->message.target_angle_rad(),
            0.50);

  hw.set_motor("wrist", "wrist_motor", 0.55 / kRadPerRot, 0.0);
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::INTAKE,
           ManipulatorCmd::IDLE, 40ms);
  EXPECT_DOUBLE_EQ(ct::LatestTarget<coral_intake::CoralIntakeTarget>(
                       sim, "coral_intake", "super")
                       ->message.target_angle_rad(),
                   1.35);
}

// REQ-SAFE-50: Regression test for retracting intake from 1.40 with wrist at
// -0.30 while commanding CORAL_L4 (high wrist target 2.10 rad above
// safe_wrist_max_rad): wrist rises above clearance, intake retracts to 0.0
// without chattering, elevator rises once wrist is in [0.20, 1.85], and wrist
// finishes at 2.10 once elevator clears safe_transit_elevator_m.
TEST(SuperstructureCustomPosesTest,
     RetractDroopToCoralL4WithHighWristCompletesCleanly) {
  const std::string toml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000
status_hz = 200.0
commissioned = false

[subsystems.elevator]
period_us = 10000
[subsystems.elevator.targets]
teleop = ["super", "teleop"]
[subsystems.elevator.motors.elevator_leader]
type = "TalonFX"
can_id = 11
max_velocity_rps = 25.0

[subsystems.wrist]
period_us = 10000
[subsystems.wrist.targets]
teleop = ["super", "teleop"]
[subsystems.wrist.motors.wrist_motor]
type = "TalonFX"
can_id = 13
max_velocity_rps = 8.0

[subsystems.end_effector]
period_us = 10000
[subsystems.end_effector.targets]
teleop = ["super", "teleop"]
[subsystems.end_effector.motors.coral_roller]
type = "TalonFX"
can_id = 16
max_velocity_rps = 30.0
[subsystems.end_effector.motors.algae_roller]
type = "TalonFX"
can_id = 17
max_velocity_rps = 35.0
[subsystems.end_effector.digital_inputs.coral_beam]
dio = 2
[subsystems.end_effector.digital_inputs.algae_beam]
dio = 3

[subsystems.coral_intake]
period_us = 10000
[subsystems.coral_intake.targets]
teleop = ["super", "teleop"]
[subsystems.coral_intake.motors.intake_pivot_motor]
type = "TalonFX"
can_id = 19
max_velocity_rps = 8.0
[subsystems.coral_intake.motors.intake_roller_motor]
type = "TalonFX"
can_id = 20
max_velocity_rps = 40.0
[subsystems.coral_intake.motors.funnel_roller_motor]
type = "TalonFX"
can_id = 21
max_velocity_rps = 30.0
[subsystems.coral_intake.digital_inputs.funnel_beam]
dio = 4

[subsystems.superstructure]
period_us = 10000
[subsystems.superstructure.poses.coral_l4]
elevator_height_m = 1.45
wrist_angle_rad = 2.10
intake_angle_rad = 0.0
)";
  Sim sim = Sim::FromToml(toml);
  sim.add<elevator::Elevator>("elevator");
  sim.add<wrist::Wrist>("wrist");
  sim.add<end_effector::EndEffector>("end_effector");
  sim.add<coral_intake::CoralIntake>("coral_intake");
  sim.add<Superstructure>("superstructure");
  SimHardware hw{sim};

  hw.enable();
  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kTeleop));
  hw.set_motor("elevator", "elevator_leader", 0.05 / kMetersPerRot, 0.0);
  hw.set_motor("wrist", "wrist_motor", -0.30 / kRadPerRot, 0.0);
  hw.set_motor("coral_intake", "intake_pivot_motor", 1.40 / kRadPerRot, 0.0);
  sim.step(40ms);

  // Use ideal_motors to step closed-loop physics end-to-end without stalls.
  hw.ideal_motors();
  for (int i = 0; i < 12; ++i) {
    ct::PublishTarget(
        sim, "superstructure", "teleop",
        SuperstructureTarget{SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
                             ManipulatorCmd::IDLE});
    sim.step(20ms);
  }
  const auto state = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(state.has_value());
  EXPECT_TRUE(state->at_goal());
  EXPECT_EQ(state->achieved_goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_NEAR(sim.latest<wrist::WristState>(wrist::topics::kState)->angle_rad(),
              2.10, 1e-6);
  EXPECT_NEAR(
      sim.latest<coral_intake::CoralIntakeState>(coral_intake::topics::kState)
          ->angle_rad(),
      0.0, 1e-6);
}

// REQ-SAFE-50
TEST_F(SuperstructureTest,
       FunnelHandoffWaitsForHandoffPoseBeforeSpinningRollers) {
  EnableTeleop();
  // Start away from HANDOFF (0.18 m, -0.15 rad): non-ideal motors so elevator
  // and wrist are not yet at HANDOFF pose.
  hw.set_motor("elevator", "elevator_leader", 0.80 / kMetersPerRot, 0.0);
  hw.set_motor("wrist", "wrist_motor", 1.00 / kRadPerRot, 0.0);
  hw.set_cancoder("wrist", "wrist_encoder", 1.00 / kRadPerRot, 0.0);
  hw.set_motor("coral_intake", "intake_pivot_motor", 0.0, 0.0);
  hw.set_digital_input("coral_intake", "funnel_beam", true);
  hw.set_digital_input("end_effector", "coral_beam", false);
  sim.step(40ms);

  // Command CORAL_L4 while funnel has coral: handoff must preempt L4, drive
  // toward HANDOFF without spinning funnel or coral rollers yet.
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  EXPECT_TRUE(State().has_funnel_coral());
  EXPECT_FALSE(State().has_coral());
  EXPECT_FALSE(State().at_goal());
  {
    const auto ci = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
        sim, "coral_intake", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    ASSERT_TRUE(ci.has_value());
    ASSERT_TRUE(ee.has_value());
    EXPECT_DOUBLE_EQ(ci->message.funnel_velocity_rps(), 0.0);
    EXPECT_DOUBLE_EQ(ee->message.coral_velocity_rps(), 0.0);
  }

  // Now move elevator & wrist to HANDOFF pose (0.18 m, -0.15 rad): both are
  // at_goal on HANDOFF, so funnel_roller + coral_roller spin inward.
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 100ms);
  {
    const auto ci = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
        sim, "coral_intake", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    ASSERT_TRUE(ci.has_value());
    ASSERT_TRUE(ee.has_value());
    EXPECT_GT(ci->message.funnel_velocity_rps(), 0.0);
    EXPECT_GT(ee->message.coral_velocity_rps(), 0.0);
  }

  // Coral arrives in end-effector: handoff completes and robot climbs to L4.
  hw.set_digital_input("coral_intake", "funnel_beam", false);
  hw.set_digital_input("end_effector", "coral_beam", true);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 120ms);
  EXPECT_TRUE(State().has_coral());
  EXPECT_FALSE(State().has_funnel_coral());
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_TRUE(State().at_goal());
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, CoralGroundIntakeHoldsFunnelStoppedUntilHandoff) {
  EnableTeleop();
  hw.ideal_motors();
  hw.set_digital_input("coral_intake", "funnel_beam", false);
  hw.set_digital_input("end_effector", "coral_beam", false);

  // Deploy to CORAL_GROUND_INTAKE: intake_roller spins inward, but
  // funnel_roller must remain 0.0 while waiting for funnel_beam so a captured
  // Coral is not prematurely fed out of the funnel into a stowed wrist.
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 100ms);
  EXPECT_TRUE(State().at_goal());
  {
    const auto ci = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
        sim, "coral_intake", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    ASSERT_TRUE(ci.has_value());
    ASSERT_TRUE(ee.has_value());
    EXPECT_GT(ci->message.roller_velocity_rps(), 0.0);
    EXPECT_DOUBLE_EQ(ci->message.funnel_velocity_rps(), 0.0);
    EXPECT_DOUBLE_EQ(ee->message.coral_velocity_rps(), 0.0);
  }

  // Floor Coral enters funnel: switch to non-ideal motors so elevator/wrist
  // have not reached HANDOFF pose yet; rollers must stay stopped while moving.
  hw.ideal_motors(false);
  hw.set_digital_input("coral_intake", "funnel_beam", true);
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 40ms);
  {
    const auto ci = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
        sim, "coral_intake", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    ASSERT_TRUE(ci.has_value());
    ASSERT_TRUE(ee.has_value());
    EXPECT_DOUBLE_EQ(ci->message.roller_velocity_rps(), 0.0);
    EXPECT_DOUBLE_EQ(ci->message.funnel_velocity_rps(), 0.0);
    EXPECT_DOUBLE_EQ(ee->message.coral_velocity_rps(), 0.0);
  }

  // Once intake retracts and elevator & wrist settle at HANDOFF pose, funnel
  // and coral rollers spin inward together to hand off the Coral.
  hw.ideal_motors(true);
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 120ms);
  {
    const auto ci = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
        sim, "coral_intake", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    ASSERT_TRUE(ci.has_value());
    ASSERT_TRUE(ee.has_value());
    EXPECT_DOUBLE_EQ(ci->message.target_angle_rad(), 0.0);
    EXPECT_GT(ci->message.funnel_velocity_rps(), 0.0);
    EXPECT_GT(ee->message.coral_velocity_rps(), 0.0);
  }
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, HandoffDoesNotRunWhenBeamInvalidOrAlgaeMode) {
  EnableTeleop();
  hw.ideal_motors();
  hw.set_digital_input("coral_intake", "funnel_beam", true);
  hw.set_connected("coral_intake", "funnel_beam", false);
  sim.step(40ms);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 100ms);
  EXPECT_FALSE(State().has_funnel_coral());
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);

  hw.set_connected("coral_intake", "funnel_beam", true);
  HoldGoal(SuperstructureGoal::ALGAE_REEF_L2, ManipulatorCmd::IDLE,
           ManipulatorCmd::INTAKE, 100ms);
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::ALGAE_REEF_L2);
  EXPECT_DOUBLE_EQ(ct::LatestTarget<coral_intake::CoralIntakeTarget>(
                       sim, "coral_intake", "super")
                       ->message.funnel_velocity_rps(),
                   0.0);
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, DisconnectedSubsystemReleasesAllTargetLanes) {
  EnableTeleop();
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 100ms);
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
           ManipulatorCmd::IDLE, 100ms);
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
           ManipulatorCmd::IDLE, 100ms);
  ASSERT_TRUE(State().enabled());
  ASSERT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);

  hw.stop_driver_station();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 140ms);
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  EXPECT_FALSE(State().at_goal());
  EXPECT_FALSE(Elevator().enabled());
  EXPECT_FALSE(Wrist().enabled());
  EXPECT_FALSE(EndEffector().enabled());
  EXPECT_FALSE(Intake().enabled());
  const auto e =
      ct::LatestTarget<elevator::ElevatorTarget>(sim, "elevator", "super");
  ASSERT_TRUE(e.has_value());
  EXPECT_EQ(e->mode_since_us(), 0u);
  EXPECT_EQ(hw.motor_request("elevator", "elevator_leader").mode,
            Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("wrist", "wrist_motor").mode, Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("end_effector", "coral_roller").mode,
            Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("coral_intake", "intake_pivot_motor").mode,
            Mode::kNeutral);
}

// REQ-SAFE-50
TEST_F(SuperstructureTest, StaleSubsystemReleasesAllTargetLanes) {
  EnableTeleop();
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 100ms);
  ASSERT_TRUE(State().enabled());

  // Freeze elevator state publications by disabling elevator feedback updates
  // via disconnect -> wait past command_timeout_us or check non-fresh:
  // disconnecting any motor fails closed immediately.
  hw.set_connected("coral_intake", "intake_pivot_motor", false);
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
           ManipulatorCmd::IDLE, 100ms, "auto");
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  ct::ReleaseTarget<SuperstructureTarget>(sim, "superstructure", "auto");

  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(20ms);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 100ms, "teleop");
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 100ms, "auto");
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_L4);
}

class SuperstructureAloneTest : public ::testing::Test {
 protected:
  void EnableTeleop() {
    hw.enable();
    hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(20ms);
  }

  void PublishAllHealthy(double elev_m = 0.05, double wrist_rad = 1.35) {
    sim.publish(
        elevator::topics::kState,
        elevator::ElevatorState{0, elev_m, elev_m, 0.0, true, true, true});
    sim.publish(wrist::topics::kState,
                wrist::WristState{0, wrist_rad, wrist_rad, true, true, true});
    sim.publish(end_effector::topics::kState,
                end_effector::EndEffectorState{0, 0.0, 0.0, false, false, true,
                                               true, false, true});
    sim.publish(coral_intake::topics::kState,
                coral_intake::CoralIntakeState{0, 0.0, 0.0, 0.0, 0.0, false,
                                               true, true, true, true});
  }

  void ExpectAllLanesReleased() const {
    const auto e =
        ct::LatestTarget<elevator::ElevatorTarget>(sim, "elevator", "super");
    const auto w = ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super");
    const auto ee = ct::LatestTarget<end_effector::EndEffectorTarget>(
        sim, "end_effector", "super");
    const auto ci = ct::LatestTarget<coral_intake::CoralIntakeTarget>(
        sim, "coral_intake", "super");
    EXPECT_TRUE(!e.has_value() || e->active == 0);
    EXPECT_TRUE(!w.has_value() || w->active == 0);
    EXPECT_TRUE(!ee.has_value() || ee->active == 0);
    EXPECT_TRUE(!ci.has_value() || ci->active == 0);
  }

  Sim sim{ConfigPath()};
  Superstructure& superstructure = sim.add<Superstructure>("superstructure");
  SimHardware hw{sim};
};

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
  ExpectAllLanesReleased();

  // Refresh healthy states, then inject NaN into elevator height_m.
  PublishAllHealthy();
  sim.step(20ms);
  ASSERT_TRUE(sim.latest<SuperstructureState>(topics::kState)->enabled());

  sim.publish(
      elevator::topics::kState,
      elevator::ElevatorState{0, std::numeric_limits<double>::quiet_NaN(), 0.05,
                              0.0, true, true, true});
  sim.step(20ms);
  const auto nan_state = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(nan_state.has_value());
  EXPECT_FALSE(nan_state->enabled());
  EXPECT_FALSE(nan_state->transit_safe());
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
                 ManipulatorCmd::IDLE, 100ms);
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
                 ManipulatorCmd::IDLE, 100ms);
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
           ManipulatorCmd::IDLE, 100ms);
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
[subsystems.elevator.motors.elevator_leader]
type = "TalonFX"
can_id = 11
[subsystems.wrist.motors.wrist_motor]
type = "TalonFX"
can_id = 13
[subsystems.end_effector.motors.coral_roller]
type = "TalonFX"
can_id = 16
[subsystems.end_effector.motors.algae_roller]
type = "TalonFX"
can_id = 17
[subsystems.end_effector.digital_inputs.coral_beam]
dio = 2
[subsystems.end_effector.digital_inputs.algae_beam]
dio = 3
[subsystems.coral_intake.motors.intake_pivot_motor]
type = "TalonFX"
can_id = 19
[subsystems.coral_intake.motors.intake_roller_motor]
type = "TalonFX"
can_id = 20
[subsystems.coral_intake.motors.funnel_roller_motor]
type = "TalonFX"
can_id = 21
[subsystems.coral_intake.digital_inputs.funnel_beam]
dio = 4
)";
  };

  for (const auto& [setting, key] :
       std::initializer_list<std::pair<const char*, const char*>>{
           {"target_source = \"\"", "target_source"},
           {"safe_transit_elevator_m = -0.1", "safe_transit_elevator_m"},
           {"safe_wrist_min_rad = 1.5\nsafe_wrist_max_rad = 1.0",
            "safe_wrist_max_rad"},
           {"wrist_intake_clearance_rad = 2.0\nsafe_wrist_max_rad = 1.5",
            "wrist_intake_clearance_rad"},
           {"transit_elevator_tolerance_m = 0.0",
            "transit_elevator_tolerance_m"},
           {"poses.coral_l4.elevator_height_m = nan",
            "poses.coral_l4.elevator_height_m"},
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

}  // namespace
}  // namespace superstructure
