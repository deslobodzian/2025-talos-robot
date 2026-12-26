#include "end_effector/end_effector.h"

#include <gtest/gtest.h>
#include <sys/wait.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>

#include "talOS/devices/testing.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/contract_test_suite.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"

namespace end_effector {
namespace {

using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ct = talos::testing;
namespace ds = talos::driver_station;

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

constexpr double kCoralDistanceM = 0.01;
constexpr double kFloorDistanceM = 0.13;

class EndEffectorTest : public ct::ActuatorNodeFixture<EndEffector> {
 protected:
  EndEffectorTest() : ActuatorNodeFixture{ConfigPath(), "end_effector"} {}

  void Teleop() { EnableWithDs(ct::DsPacket(ds::kEnabled | ds::kTeleop)); }

  void Hold(IntakeMode mode, std::chrono::milliseconds duration,
            const char* source = "super") {
    HoldLane(duration, 20ms, [&] {
      ct::PublishTarget(sim, "end_effector", source, EndEffectorTarget{mode});
    });
  }

  void SetRanges(bool back, bool front, bool left, bool right) {
    const auto set = [&](const char* name, bool detected) {
      hw.set_canrange("end_effector", name,
                      detected ? kCoralDistanceM : kFloorDistanceM, detected);
    };
    set("coral_back", back);
    set("coral_front", front);
    set("coral_front_left", left);
    set("coral_front_right", right);
  }

  void ExpectVolts(double top_v, double left_v, double right_v) const {
    const auto expect = [&](const char* motor, double volts) {
      const auto request = hw.motor_request("end_effector", motor);
      if (volts == 0.0) {
        EXPECT_EQ(request.mode, Mode::kNeutral) << motor;
      } else {
        EXPECT_EQ(request.mode, Mode::kVoltage) << motor;
        EXPECT_DOUBLE_EQ(request.demand, volts) << motor;
      }
    };
    expect("intake_top", top_v);
    expect("intake_left", left_v);
    expect("intake_right", right_v);
  }

  EndEffectorState State() const {
    return LatestOrFail<EndEffectorState>(topics::kState);
  }

  void ExpectNeutral() const {
    ExpectMotorsNeutral({"intake_top", "intake_left", "intake_right"});
    EXPECT_FALSE(State().enabled());
  }
};

// REQ-SAFE-07
TEST_F(EndEffectorTest, DrivesAtALiveLane) {
  Teleop();
  hw.ideal_motors();
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 60ms);
  ExpectVolts(12.0, 12.0, 12.0);
  const EndEffectorState s = State();
  EXPECT_EQ(s.mode(), IntakeMode::COLLECT_CORAL_STRAIGHT);
  EXPECT_EQ(s.action(), IntakeAction::COLLECT);
  EXPECT_TRUE(s.enabled());
  EXPECT_TRUE(s.motor_connected());
  EXPECT_TRUE(s.ranges_valid());
  EXPECT_FALSE(s.has_coral());
}

// REQ-R3: the CANranges steer the rollers through the node: a Coral across
// the mouth is shifted sideways, one over the back sensor is held.
TEST_F(EndEffectorTest, RangesSteerTheRollers) {
  Teleop();
  SetRanges(false, true, true, true);
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
  ExpectVolts(12.0, 10.0, -10.0);
  EXPECT_TRUE(State().has_coral_horizontal());
  SetRanges(true, true, false, false);
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
  ExpectVolts(0.0, 0.0, 0.0);
  EXPECT_EQ(State().action(), IntakeAction::HOLD);
  EXPECT_TRUE(State().has_coral());
  EXPECT_FALSE(State().has_coral_horizontal());
}

// REQ-R3: Algae detection reads rotor speed, not roller speed.
TEST_F(EndEffectorTest, AlgaeStallIsMeasuredAtTheRotor) {
  constexpr double kGear = 3.5;
  Teleop();
  hw.set_motor("end_effector", "intake_top", 0.0, -100.0 / kGear);
  Hold(IntakeMode::COLLECT_ALGAE, 40ms);
  EXPECT_FALSE(State().has_algae());
  hw.set_motor("end_effector", "intake_top", 0.0, -10.0 / kGear);
  Hold(IntakeMode::COLLECT_ALGAE, 40ms);
  EXPECT_TRUE(State().has_algae());
  EXPECT_EQ(State().action(), IntakeAction::HOLD_ALGAE);
  ExpectVolts(-12.0, 0.0, 0.0);
}

// REQ-CONTRACT-47
TEST_F(EndEffectorTest, InvalidRangeReportsValidityHoldsLastAndStopsSteering) {
  SetRanges(true, false, false, false);
  hw.set_connected("end_effector", "coral_back", false);
  Teleop();
  EXPECT_FALSE(State().ranges_valid());
  EXPECT_FALSE(State().has_coral());

  hw.set_connected("end_effector", "coral_back", true);
  sim.step(20ms);
  EXPECT_TRUE(State().ranges_valid());
  EXPECT_TRUE(State().has_coral());

  SetRanges(false, false, false, false);
  hw.set_connected("end_effector", "coral_back", false);
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
  EXPECT_FALSE(State().ranges_valid());
  EXPECT_TRUE(State().has_coral()) << "holds the last valid reading";
  ExpectVolts(0.0, 0.0, 0.0);
  Hold(IntakeMode::EJECT_CORAL_FORWARD, 40ms);
  ExpectVolts(-12.0, -12.0, -12.0);

  hw.set_connected("end_effector", "coral_back", true);
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
  EXPECT_TRUE(State().ranges_valid());
  EXPECT_FALSE(State().has_coral());
  ExpectVolts(12.0, 12.0, 12.0);
}

// REQ-SAFE-02
TEST_F(EndEffectorTest, DisabledRobotGoesNeutral) {
  CheckDisabledNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 60ms);
        ASSERT_TRUE(State().enabled());
      },
      [&] { Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms); },
      [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(EndEffectorTest, StaleLaneGoesNeutral) {
  CheckStaleTargetNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 60ms);
      },
      120ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(EndEffectorTest, ReleasedLaneGoesNeutral) {
  CheckReleasedLaneNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 60ms);
      },
      [&] {
        ct::ReleaseTarget<EndEffectorTarget>(sim, "end_effector", "super");
      },
      20ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(EndEffectorTest, NeverSentGoesNeutral) {
  CheckNeverSentNeutrality([&] { Teleop(); }, 60ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(EndEffectorTest, DriverStationLossGoesNeutral) {
  CheckDriverStationLossNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 60ms);
      },
      [&] {
        hw.stop_driver_station();
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 140ms);
      },
      [&] { ExpectNeutral(); });
}

// REQ-CONTRACT-25
TEST_F(EndEffectorTest, DisconnectedFeedbackGoesNeutral) {
  CheckFaultNeutrality(
      "intake_top",
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 60ms);
        ASSERT_TRUE(State().motor_connected());
      },
      [&] { Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms); },
      [&] {
        ExpectNeutral();
        EXPECT_FALSE(State().motor_connected());
      },
      /*reconnect_after=*/true);
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
  EXPECT_TRUE(State().motor_connected());
  EXPECT_TRUE(State().enabled());
}

// REQ-SAFE-04
// matrix: n/a 8 (the demand is a mode, not a number; an unknown one is here)
TEST_F(EndEffectorTest, UnknownModeGoesNeutral) {
  Teleop();
  hw.ideal_motors();
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
  ASSERT_TRUE(State().enabled());
  Hold(static_cast<IntakeMode>(200), 40ms);
  ExpectNeutral();
}

// REQ-SAFE-07
TEST_F(EndEffectorTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms, "auto");
  ExpectNeutral();
  ct::ReleaseTarget<EndEffectorTarget>(sim, "end_effector", "auto");

  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(20ms);
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms, "teleop");
  ExpectNeutral();
  Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms, "auto");
  EXPECT_EQ(hw.motor_request("end_effector", "intake_top").mode,
            Mode::kVoltage);
}

// REQ-SAFE-09
TEST_F(EndEffectorTest, EarlierGenerationTargetIsIgnored) {
  ct::VerifyEarlierGenerationTargetIgnored(
      sim, hw,
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
      },
      [&] { return ct::DriverStationGeneration(sim); },
      ct::DsPacket(ds::kTeleop), ct::DsPacket(ds::kEnabled | ds::kTeleop),
      [&](std::uint64_t before) {
        ct::PublishTarget(sim, "end_effector", "super",
                          EndEffectorTarget{IntakeMode::COLLECT_CORAL_STRAIGHT},
                          before);
      },
      [&] { ExpectNeutral(); },
      [&] {
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
        EXPECT_EQ(hw.motor_request("end_effector", "intake_top").mode,
                  Mode::kVoltage);
      });
}

// REQ-RT-06
TEST_F(EndEffectorTest, UpdateDoesNotAllocate) {
  CheckUpdateDoesNotAllocate(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(IntakeMode::COLLECT_CORAL_STRAIGHT, 40ms);
        ct::PublishTarget(
            sim, "end_effector", "super",
            EndEffectorTarget{IntakeMode::COLLECT_CORAL_STRAIGHT});
      },
      [&] { EXPECT_TRUE(State().enabled()); });
}

// REQ-CONTRACT-18
TEST(EndEffectorParameters, BadParameterFailsConstruction) {
  const auto toml = [](const std::string& params) {
    std::string text = R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.end_effector]
)" + params;
    int can_id = 16;
    for (const char* motor : {"intake_top", "intake_right", "intake_left"}) {
      text += std::string{"[subsystems.end_effector.motors."} + motor +
              "]\ntype = \"TalonFX\"\ncan_id = " + std::to_string(can_id++) +
              "\n";
    }
    can_id = 1;
    for (const char* range : {"coral_back", "coral_front", "coral_front_right",
                              "coral_front_left"}) {
      text += std::string{"[subsystems.end_effector.sensors."} + range +
              "]\ntype = \"CANrange\"\ncan_id = " + std::to_string(can_id++) +
              "\n";
    }
    return text;
  };
  {
    auto good = Sim::FromToml(toml(""));
    good.add<EndEffector>("end_effector");
  }
  struct Case {
    const char* params;
    const char* names;
  };
  for (const Case& c : {Case{"[subsystems.end_effector.voltages]\n"
                             "collect_top_v = nan\n",
                             "voltages.collect_top_v"},
                        Case{"[subsystems.end_effector.unjam]\n"
                             "stall_s = -0.1\n",
                             "unjam.stall_s"},
                        Case{"[subsystems.end_effector.algae_detection]\n"
                             "captured_rps = -90.0\n",
                             "algae_detection"}}) {
    SCOPED_TRACE(c.names);
    auto s = Sim::FromToml(toml(c.params));
    try {
      s.add<EndEffector>("end_effector");
      ADD_FAILURE() << "accepted " << c.params;
    } catch (const std::invalid_argument& err) {
      EXPECT_NE(std::string{err.what()}.find(c.names), std::string::npos)
          << err.what();
    }
  }
}

TEST(EndEffectorBinary, DescribeAndReplay) {
  const NodeRunResult desc = RunNode("--describe");
  EXPECT_EQ(desc.status, 0) << desc.output;
  EXPECT_NE(desc.output.find("/end_effector/state"), std::string::npos);

  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::string log =
      std::string{tmp != nullptr ? tmp : "/tmp"} + "/end_effector_test.tlog";
  const NodeRunResult sim_run =
      RunNode("--sim --duration-s 1 --log '" + log + "'");
  ASSERT_EQ(sim_run.status, 0) << sim_run.output;
  const NodeRunResult replay = RunNode("--replay '" + log + "'");
  EXPECT_EQ(replay.status, 0) << replay.output;
  EXPECT_NE(replay.output.find("diverged=0 clean_exit=1"), std::string::npos)
      << replay.output;
}

}  // namespace
}  // namespace end_effector
