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

class EndEffectorTest : public ct::ActuatorNodeFixture<EndEffector> {
 protected:
  EndEffectorTest() : ActuatorNodeFixture{ConfigPath(), "end_effector"} {}

  void Teleop() { EnableWithDs(ct::DsPacket(ds::kEnabled | ds::kTeleop)); }

  void Hold(double coral_rps, double algae_rps,
            std::chrono::milliseconds duration, const char* source = "super") {
    HoldLane(duration, 20ms, [&] {
      ct::PublishTarget(sim, "end_effector", source,
                        EndEffectorTarget{coral_rps, algae_rps});
    });
  }

  EndEffectorState State() const {
    return LatestOrFail<EndEffectorState>(topics::kState);
  }

  void ExpectNeutral() const {
    ExpectMotorsNeutral({"coral_roller", "algae_roller"});
    EXPECT_FALSE(State().enabled());
  }
};

// REQ-SAFE-07
TEST_F(EndEffectorTest, DrivesAtALiveLane) {
  Teleop();
  hw.ideal_motors();
  Hold(15.0, -20.0, 60ms);

  const auto coral_req = hw.motor_request("end_effector", "coral_roller");
  const auto algae_req = hw.motor_request("end_effector", "algae_roller");
  EXPECT_EQ(coral_req.mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(coral_req.demand, 15.0);
  EXPECT_EQ(algae_req.mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(algae_req.demand, -20.0);

  const EndEffectorState s = State();
  EXPECT_DOUBLE_EQ(s.coral_velocity_rps(), 15.0);
  EXPECT_DOUBLE_EQ(s.algae_velocity_rps(), -20.0);
  EXPECT_TRUE(s.enabled());
  EXPECT_TRUE(s.motor_connected());
}

TEST_F(EndEffectorTest, ClampsRollerVelocitiesToMotorLimits) {
  Teleop();
  hw.ideal_motors();
  Hold(80.0, -90.0, 60ms);
  EXPECT_DOUBLE_EQ(hw.motor_request("end_effector", "coral_roller").demand,
                   30.0);
  EXPECT_DOUBLE_EQ(hw.motor_request("end_effector", "algae_roller").demand,
                   -35.0);
}

// REQ-CONTRACT-47
TEST_F(EndEffectorTest, InvalidBeamBreaksReportValidityAndHoldLastValid) {
  hw.set_digital_input("end_effector", "coral_beam", true);
  hw.set_digital_input("end_effector", "algae_beam", true);
  hw.set_connected("end_effector", "coral_beam", false);
  hw.set_connected("end_effector", "algae_beam", false);
  Teleop();
  EXPECT_FALSE(State().coral_beam_valid());
  EXPECT_FALSE(State().algae_beam_valid());
  EXPECT_FALSE(State().has_coral());
  EXPECT_FALSE(State().has_algae());

  hw.set_connected("end_effector", "coral_beam", true);
  hw.set_connected("end_effector", "algae_beam", true);
  sim.step(20ms);
  EXPECT_TRUE(State().coral_beam_valid());
  EXPECT_TRUE(State().algae_beam_valid());
  EXPECT_TRUE(State().has_coral());
  EXPECT_TRUE(State().has_algae());

  // Disconnecting while raw samples drop false must preserve the last valid
  // readings and clear validity flags.
  hw.set_digital_input("end_effector", "coral_beam", false);
  hw.set_digital_input("end_effector", "algae_beam", false);
  hw.set_connected("end_effector", "coral_beam", false);
  hw.set_connected("end_effector", "algae_beam", false);
  sim.step(20ms);
  EXPECT_FALSE(State().coral_beam_valid());
  EXPECT_FALSE(State().algae_beam_valid());
  EXPECT_TRUE(State().has_coral());
  EXPECT_TRUE(State().has_algae());

  // Reconnecting updates readings cleanly.
  hw.set_connected("end_effector", "coral_beam", true);
  hw.set_connected("end_effector", "algae_beam", true);
  sim.step(20ms);
  EXPECT_TRUE(State().coral_beam_valid());
  EXPECT_TRUE(State().algae_beam_valid());
  EXPECT_FALSE(State().has_coral());
  EXPECT_FALSE(State().has_algae());
}

// REQ-SAFE-02
TEST_F(EndEffectorTest, DisabledRobotGoesNeutral) {
  CheckDisabledNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(12.0, 12.0, 60ms);
        ASSERT_TRUE(State().enabled());
      },
      [&] { Hold(12.0, 12.0, 40ms); }, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(EndEffectorTest, StaleLaneGoesNeutral) {
  CheckStaleTargetNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(12.0, 12.0, 60ms);
      },
      120ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(EndEffectorTest, ReleasedLaneGoesNeutral) {
  CheckReleasedLaneNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(12.0, 12.0, 60ms);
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
        Hold(12.0, 12.0, 60ms);
      },
      [&] {
        hw.stop_driver_station();
        Hold(12.0, 12.0, 140ms);
      },
      [&] { ExpectNeutral(); });
}

// REQ-CONTRACT-25
TEST_F(EndEffectorTest, DisconnectedFeedbackGoesNeutral) {
  CheckFaultNeutrality(
      "coral_roller",
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(12.0, 12.0, 60ms);
        ASSERT_TRUE(State().motor_connected());
      },
      [&] { Hold(12.0, 12.0, 40ms); },
      [&] {
        ExpectNeutral();
        EXPECT_FALSE(State().motor_connected());
      },
      /*reconnect_after=*/true);
  Hold(12.0, 12.0, 40ms);
  EXPECT_TRUE(State().motor_connected());
  EXPECT_TRUE(State().enabled());
}

// REQ-SAFE-04
TEST_F(EndEffectorTest, NonFiniteDemandGoesNeutral) {
  Teleop();
  hw.ideal_motors();
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    Hold(10.0, 10.0, 40ms);
    ASSERT_TRUE(State().enabled());
    Hold(bad, 10.0, 40ms);
    ExpectNeutral();

    Hold(10.0, 10.0, 40ms);
    ASSERT_TRUE(State().enabled());
    Hold(10.0, bad, 40ms);
    ExpectNeutral();
  }
}

// REQ-SAFE-07
TEST_F(EndEffectorTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(12.0, 0.0, 40ms, "auto");
  ExpectNeutral();
  ct::ReleaseTarget<EndEffectorTarget>(sim, "end_effector", "auto");

  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(20ms);
  Hold(12.0, 0.0, 40ms, "teleop");
  ExpectNeutral();
  Hold(12.0, 0.0, 40ms, "auto");
  EXPECT_EQ(hw.motor_request("end_effector", "coral_roller").mode,
            Mode::kVelocity);
}

// REQ-SAFE-09
TEST_F(EndEffectorTest, EarlierGenerationTargetIsIgnored) {
  ct::VerifyEarlierGenerationTargetIgnored(
      sim, hw,
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(12.0, 0.0, 40ms);
      },
      [&] { return ct::DriverStationGeneration(sim); },
      ct::DsPacket(ds::kTeleop), ct::DsPacket(ds::kEnabled | ds::kTeleop),
      [&](std::uint64_t before) {
        ct::PublishTarget(sim, "end_effector", "super",
                          EndEffectorTarget{12.0, 0.0}, before);
      },
      [&] { ExpectNeutral(); },
      [&] {
        Hold(12.0, 0.0, 40ms);
        EXPECT_EQ(hw.motor_request("end_effector", "coral_roller").mode,
                  Mode::kVelocity);
      });
}

// REQ-RT-06
TEST_F(EndEffectorTest, UpdateDoesNotAllocate) {
  CheckUpdateDoesNotAllocate(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(12.0, -10.0, 40ms);
        ct::PublishTarget(sim, "end_effector", "super",
                          EndEffectorTarget{12.0, -10.0});
      },
      [&] { EXPECT_TRUE(State().enabled()); });
}

// REQ-CONTRACT-18
TEST(EndEffectorParameters, BadParameterFailsConstruction) {
  const std::string toml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.end_effector]
slot = 3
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
)";
  auto s = Sim::FromToml(toml);
  try {
    s.add<EndEffector>("end_effector");
    ADD_FAILURE() << "accepted invalid slot";
  } catch (const std::invalid_argument& err) {
    EXPECT_NE(std::string{err.what()}.find("slot"), std::string::npos)
        << err.what();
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
