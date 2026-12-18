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
  EXPECT_NEAR(Shoulder().angle_rad(), 1.167, 1e-3);
  EXPECT_NEAR(Extension().length_m(), 1.159, 1e-3);
  EXPECT_NEAR(Wrist().angle_rad(), -1.167, 1e-3);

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
  sim.step(140ms);
  EXPECT_EQ(State().goal(), SuperstructureGoal::STOW);
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::STOW);
  EXPECT_TRUE(State().at_goal());
  EXPECT_NEAR(Shoulder().angle_rad(), 0.785, 1e-3);
  EXPECT_NEAR(Extension().length_m(), 0.000, 1e-3);
  EXPECT_NEAR(Wrist().angle_rad(), 1.350, 1e-3);
}

// REQ-SAFE-50: Team 2910 ArmSubsystem interlock — retract extension near zero
// before slewing shoulder > 40 deg from extended L4 down to ground intake.
TEST_F(SuperstructureTest, LargeShoulderSlewRetractsExtensionBeforeSlewing) {
  EnableTeleop();
  hw.set_motor("shoulder", "shoulder_leader", 1.167 / kRadPerRot, 0.0);
  hw.set_cancoder("shoulder", "shoulder_encoder", 1.167 / kRadPerRot, 0.0);
  hw.set_motor("extension", "extension_leader", 1.159 / kMetersPerRot, 0.0);
  hw.set_motor("wrist", "wrist_motor", -1.167 / kRadPerRot, 0.0);
  hw.set_cancoder("wrist", "wrist_encoder", -1.167 / kRadPerRot, 0.0);
  sim.step(20ms);

  // Command CORAL_GROUND_INTAKE (-0.030, 0.080, -0.950): |d_sh| = 1.197 rad
  // (> 40 deg) while extension is 1.159 m (> 0.15 m). Shoulder must hold at
  // 1.167 rad while extension retracts to <= 0.05 m.
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::INTAKE,
           ManipulatorCmd::IDLE, 60ms);
  const auto sh_hold =
      ct::LatestTarget<shoulder::ShoulderTarget>(sim, "shoulder", "super");
  const auto ext_retract =
      ct::LatestTarget<extension::ExtensionTarget>(sim, "extension", "super");
  ASSERT_TRUE(sh_hold.has_value());
  ASSERT_TRUE(ext_retract.has_value());
  EXPECT_NEAR(sh_hold->message.target_angle_rad(), 1.167, 1e-6);
  EXPECT_LE(ext_retract->message.target_length_m(), 0.05);
  EXPECT_FALSE(State().transit_safe());
  EXPECT_FALSE(State().at_goal());

  // Retract extension inside max_slew_extension_m + tol (0.12 m <= 0.15 m):
  // shoulder is now released to slew to -0.030 rad while extension stays
  // retracted.
  hw.set_motor("extension", "extension_leader", 0.10 / kMetersPerRot, 0.0);
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::INTAKE,
           ManipulatorCmd::IDLE, 60ms);
  EXPECT_TRUE(State().transit_safe());
  EXPECT_NEAR(
      ct::LatestTarget<shoulder::ShoulderTarget>(sim, "shoulder", "super")
          ->message.target_angle_rad(),
      -0.030, 1e-6);
  EXPECT_LE(
      ct::LatestTarget<extension::ExtensionTarget>(sim, "extension", "super")
          ->message.target_length_m(),
      0.05);

  // Move shoulder within 40 deg of target (-0.030) and finish smoothly.
  hw.ideal_motors();
  HoldGoal(SuperstructureGoal::CORAL_GROUND_INTAKE, ManipulatorCmd::INTAKE,
           ManipulatorCmd::IDLE, 120ms);
  EXPECT_TRUE(State().at_goal());
  EXPECT_EQ(State().achieved_goal(), SuperstructureGoal::CORAL_GROUND_INTAKE);
  EXPECT_NEAR(Shoulder().angle_rad(), -0.030, 1e-3);
  EXPECT_NEAR(Extension().length_m(), 0.080, 1e-3);
  EXPECT_NEAR(Wrist().angle_rad(), -0.950, 1e-3);
}

// REQ-SAFE-50: Rising from CORAL_GROUND_INTAKE (-0.030 rad) to CORAL_L4
// (1.167 rad, 1.159 m) must keep extension retracted <= 0.05 m while shoulder
// is > 40 deg away, then extend once shoulder clears threshold.
TEST_F(SuperstructureTest,
       LowToHighShoulderSlewHoldsExtensionRetractedUntilWithinThreshold) {
  EnableTeleop();
  hw.set_motor("shoulder", "shoulder_leader", -0.030 / kRadPerRot, 0.0);
  hw.set_cancoder("shoulder", "shoulder_encoder", -0.030 / kRadPerRot, 0.0);
  hw.set_motor("extension", "extension_leader", 0.080 / kMetersPerRot, 0.0);
  hw.set_motor("wrist", "wrist_motor", -0.950 / kRadPerRot, 0.0);
  hw.set_cancoder("wrist", "wrist_encoder", -0.950 / kRadPerRot, 0.0);
  sim.step(20ms);

  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  EXPECT_TRUE(State().transit_safe());
  EXPECT_NEAR(
      ct::LatestTarget<shoulder::ShoulderTarget>(sim, "shoulder", "super")
          ->message.target_angle_rad(),
      1.167, 1e-6);
  EXPECT_LE(
      ct::LatestTarget<extension::ExtensionTarget>(sim, "extension", "super")
          ->message.target_length_m(),
      0.05);
  EXPECT_FALSE(State().at_goal());

  // Once shoulder reaches 0.60 rad (|1.167 - 0.60| = 0.567 rad <= 40 deg),
  // extension is permitted to command full 1.159 m and wrist -1.167 rad.
  hw.set_motor("shoulder", "shoulder_leader", 0.60 / kRadPerRot, 0.0);
  HoldGoal(SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
           ManipulatorCmd::IDLE, 60ms);
  EXPECT_NEAR(
      ct::LatestTarget<extension::ExtensionTarget>(sim, "extension", "super")
          ->message.target_length_m(),
      1.159, 1e-6);
  EXPECT_NEAR(ct::LatestTarget<wrist::WristTarget>(sim, "wrist", "super")
                  ->message.target_angle_rad(),
              -1.167, 1e-6);
}

// REQ-SAFE-50: Shared-mouth beam disambiguation — Algae occluding both beams
// reports has_algae = true and has_coral = false.
TEST_F(SuperstructureTest, AlgaePresenceSuppressesOccludedCoralBeam) {
  EnableTeleop();
  hw.ideal_motors();

  hw.set_digital_input("end_effector", "coral_beam", true);
  hw.set_digital_input("end_effector", "algae_beam", false);
  HoldGoal(SuperstructureGoal::STOW, ManipulatorCmd::IDLE, ManipulatorCmd::IDLE,
           60ms);
  EXPECT_TRUE(State().has_coral());
  EXPECT_FALSE(State().has_algae());

  hw.set_digital_input("end_effector", "coral_beam", true);
  hw.set_digital_input("end_effector", "algae_beam", true);
  HoldGoal(SuperstructureGoal::STOW, ManipulatorCmd::IDLE, ManipulatorCmd::IDLE,
           60ms);
  EXPECT_TRUE(State().has_algae());
  EXPECT_FALSE(State().has_coral());

  // Disconnecting algae_beam fails closed on has_algae while keeping
  // coral_beam.
  hw.set_connected("end_effector", "algae_beam", false);
  HoldGoal(SuperstructureGoal::STOW, ManipulatorCmd::IDLE, ManipulatorCmd::IDLE,
           60ms);
  EXPECT_FALSE(State().has_algae());
  EXPECT_TRUE(State().has_coral());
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
  EXPECT_EQ(hw.motor_request("end_effector", "coral_roller").mode,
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

class SuperstructureAloneTest : public ::testing::Test {
 protected:
  void EnableTeleop() {
    hw.enable();
    hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(20ms);
  }

  void PublishAllHealthy(double sh_rad = 0.785, double ext_m = 0.0,
                         double wrist_rad = 1.350) {
    sim.publish(
        shoulder::topics::kState,
        shoulder::ShoulderState{0, sh_rad, sh_rad, 0.0, true, true, true});
    sim.publish(
        extension::topics::kState,
        extension::ExtensionState{0, ext_m, ext_m, 0.0, true, true, true});
    sim.publish(wrist::topics::kState,
                wrist::WristState{0, wrist_rad, wrist_rad, true, true, true});
    sim.publish(end_effector::topics::kState,
                end_effector::EndEffectorState{0, 0.0, 0.0, false, false, true,
                                               true, false, true});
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

// REQ-SAFE-50: Rising beam-break debounce keeps intake rollers spinning while
// a 30 cm Coral seats into the 3-roller jaw, then clears immediately on eject.
TEST(SuperstructureDebounceTest, PieceDebounceHoldsIntakeActiveUntilSeated) {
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
[subsystems.end_effector.motors.coral_roller]
type = "TalonFX"
can_id = 16
max_velocity_rps = 40.0
[subsystems.end_effector.motors.algae_roller]
type = "TalonFX"
can_id = 17
max_velocity_rps = 40.0
[subsystems.end_effector.digital_inputs.coral_beam]
dio = 2
[subsystems.end_effector.digital_inputs.algae_beam]
dio = 3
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

  // Initial nose graze for 40 ms (< 100 ms debounce): has_coral stays false
  // and coral_roller stays spinning inward at intake speed.
  hw.set_digital_input("end_effector", "coral_beam", true);
  step_intake(40ms);
  const auto mid_state = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(mid_state.has_value());
  EXPECT_FALSE(mid_state->has_coral());
  const auto mid_ee = sim.latest<end_effector::EndEffectorState>(
      end_effector::topics::kState);
  ASSERT_TRUE(mid_ee.has_value());
  EXPECT_GT(mid_ee->coral_velocity_rps(), 5.0);

  // Sustained beam break past 100 ms confirms has_coral and stops intake.
  step_intake(100ms);
  const auto seated = sim.latest<SuperstructureState>(topics::kState);
  ASSERT_TRUE(seated.has_value());
  EXPECT_TRUE(seated->has_coral());
  const auto seated_ee = sim.latest<end_effector::EndEffectorState>(
      end_effector::topics::kState);
  ASSERT_TRUE(seated_ee.has_value());
  EXPECT_FALSE(seated_ee->enabled());
  EXPECT_EQ(hw.motor_request("end_effector", "coral_roller").mode,
            Mode::kNeutral);

  // Beam clearing clears has_coral immediately.
  hw.set_digital_input("end_effector", "coral_beam", false);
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

}  // namespace
}  // namespace superstructure
