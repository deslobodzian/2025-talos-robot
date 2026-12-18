#include "extension/extension.h"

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

namespace extension {
namespace {

using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::Sim;
namespace ct = talos::testing;
namespace ds = talos::driver_station;

constexpr double kMetersPerRot = 0.16;
constexpr double kGravityFfV = 0.22;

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

class ExtensionTest : public ct::ActuatorNodeFixture<Extension> {
 protected:
  ExtensionTest() : ActuatorNodeFixture{ConfigPath(), "extension"} {}

  void Teleop() { EnableWithDs(ct::DsPacket(ds::kEnabled | ds::kTeleop)); }

  void Hold(double length_m, std::chrono::milliseconds duration,
            const char* source = "super") {
    HoldLane(duration, 20ms, [&] {
      ct::PublishTarget(sim, "extension", source, ExtensionTarget{length_m});
    });
  }

  ExtensionState State() const {
    return LatestOrFail<ExtensionState>(topics::kState);
  }

  void ExpectNeutral() const {
    ExpectMotorsNeutral({"extension_leader"});
    EXPECT_DOUBLE_EQ(State().target_length_m(), 0.0);
    EXPECT_FALSE(State().at_goal());
    EXPECT_FALSE(State().enabled());
  }
};

// REQ-SAFE-07
TEST_F(ExtensionTest, DrivesAtALiveLane) {
  Teleop();
  hw.ideal_motors();
  Hold(0.85, 80ms);

  const auto req = hw.motor_request("extension", "extension_leader");
  EXPECT_EQ(req.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(req.demand, 0.85 / kMetersPerRot);
  EXPECT_DOUBLE_EQ(req.feedforward_v, kGravityFfV);
  const ExtensionState s = State();
  EXPECT_DOUBLE_EQ(s.target_length_m(), 0.85);
  EXPECT_NEAR(s.length_m(), 0.85, 1e-6);
  EXPECT_TRUE(s.at_goal());
  EXPECT_TRUE(s.enabled());
  EXPECT_TRUE(s.motor_connected());
}

TEST_F(ExtensionTest, ClampsTargetsToSoftwareLimits) {
  Teleop();
  hw.ideal_motors();
  Hold(2.50, 60ms);
  EXPECT_DOUBLE_EQ(hw.motor_request("extension", "extension_leader").demand,
                   1.18 / kMetersPerRot);
  EXPECT_DOUBLE_EQ(State().target_length_m(), 1.18);

  Hold(-0.40, 60ms);
  EXPECT_DOUBLE_EQ(hw.motor_request("extension", "extension_leader").demand,
                   0.0);
  EXPECT_DOUBLE_EQ(State().target_length_m(), 0.0);
}

// REQ-SAFE-02
TEST_F(ExtensionTest, DisabledRobotGoesNeutral) {
  CheckDisabledNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.80, 60ms);
        ASSERT_TRUE(State().enabled());
      },
      [&] { Hold(0.80, 40ms); }, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(ExtensionTest, StaleLaneGoesNeutral) {
  CheckStaleTargetNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.80, 60ms);
      },
      120ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(ExtensionTest, ReleasedLaneGoesNeutral) {
  CheckReleasedLaneNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.80, 60ms);
      },
      [&] { ct::ReleaseTarget<ExtensionTarget>(sim, "extension", "super"); },
      20ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(ExtensionTest, NeverSentGoesNeutral) {
  CheckNeverSentNeutrality([&] { Teleop(); }, 60ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(ExtensionTest, DriverStationLossGoesNeutral) {
  CheckDriverStationLossNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.80, 60ms);
      },
      [&] {
        hw.stop_driver_station();
        Hold(0.80, 140ms);
      },
      [&] { ExpectNeutral(); });
}

// REQ-CONTRACT-25
TEST_F(ExtensionTest, DisconnectedFeedbackGoesNeutral) {
  CheckFaultNeutrality(
      "extension_leader",
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.80, 60ms);
        ASSERT_TRUE(State().motor_connected());
      },
      [&] { Hold(0.80, 40ms); },
      [&] {
        ExpectNeutral();
        EXPECT_FALSE(State().motor_connected());
      },
      /*reconnect_after=*/true);
  Hold(0.80, 40ms);
  EXPECT_TRUE(State().motor_connected());
  EXPECT_TRUE(State().enabled());
}

// REQ-SAFE-04
TEST_F(ExtensionTest, NonFiniteDemandGoesNeutral) {
  Teleop();
  hw.ideal_motors();
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    Hold(0.50, 40ms);
    ASSERT_EQ(hw.motor_request("extension", "extension_leader").mode,
              Mode::kMotionMagic);
    Hold(bad, 40ms);
    ExpectNeutral();
  }
}

// REQ-SAFE-07
TEST_F(ExtensionTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(0.60, 40ms, "auto");
  ExpectNeutral();
  ct::ReleaseTarget<ExtensionTarget>(sim, "extension", "auto");

  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(20ms);
  Hold(0.60, 40ms, "teleop");
  ExpectNeutral();
  Hold(0.60, 40ms, "auto");
  EXPECT_EQ(hw.motor_request("extension", "extension_leader").mode,
            Mode::kMotionMagic);
}

// REQ-SAFE-09
TEST_F(ExtensionTest, EarlierGenerationTargetIsIgnored) {
  ct::VerifyEarlierGenerationTargetIgnored(
      sim, hw,
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.60, 40ms);
      },
      [&] { return ct::DriverStationGeneration(sim); },
      ct::DsPacket(ds::kTeleop), ct::DsPacket(ds::kEnabled | ds::kTeleop),
      [&](std::uint64_t before) {
        ct::PublishTarget(sim, "extension", "super", ExtensionTarget{0.60},
                          before);
      },
      [&] { ExpectNeutral(); },
      [&] {
        Hold(0.60, 40ms);
        EXPECT_EQ(hw.motor_request("extension", "extension_leader").mode,
                  Mode::kMotionMagic);
      });
}

// REQ-RT-06
TEST_F(ExtensionTest, UpdateDoesNotAllocate) {
  CheckUpdateDoesNotAllocate(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.75, 40ms);
        ct::PublishTarget(sim, "extension", "super", ExtensionTarget{0.75});
      },
      [&] {
        EXPECT_EQ(hw.motor_request("extension", "extension_leader").mode,
                  Mode::kMotionMagic);
        EXPECT_TRUE(State().at_goal());
      });
}

// REQ-CONTRACT-18
TEST(ExtensionParameters, BadParameterFailsConstruction) {
  const auto make_toml = [](std::string_view extra) {
    return std::string{R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.extension]
)"} + std::string{extra} +
           R"(
[subsystems.extension.motors.extension_leader]
type = "TalonFX"
can_id = 11
max_velocity_rps = 35.0
)";
  };

  for (const auto& [setting, key] :
       std::initializer_list<std::pair<const char*, const char*>>{
           {"min_length_m = nan", "min_length_m"},
           {"max_length_m = 0.0\nmin_length_m = 0.5", "max_length_m"},
           {"meters_per_rotation = 0.0", "meters_per_rotation"},
           {"meters_per_rotation = -0.1", "meters_per_rotation"},
           {"length_tolerance_m = 0.0", "length_tolerance_m"},
           {"gravity_ff_v = inf", "gravity_ff_v"},
           {"slot = 3", "slot"},
       }) {
    SCOPED_TRACE(setting);
    auto s = Sim::FromToml(make_toml(setting));
    try {
      s.add<Extension>("extension");
      ADD_FAILURE() << "accepted invalid " << key;
    } catch (const std::invalid_argument& err) {
      EXPECT_NE(std::string{err.what()}.find(key), std::string::npos)
          << err.what();
    }
  }
}

TEST(ExtensionBinary, DescribeAndReplay) {
  const NodeRunResult desc = RunNode("--describe");
  EXPECT_EQ(desc.status, 0) << desc.output;
  EXPECT_NE(desc.output.find("/extension/state"), std::string::npos);

  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::string log =
      std::string{tmp != nullptr ? tmp : "/tmp"} + "/extension_test.tlog";
  const NodeRunResult sim_run =
      RunNode("--sim --duration-s 1 --log '" + log + "'");
  ASSERT_EQ(sim_run.status, 0) << sim_run.output;
  const NodeRunResult replay = RunNode("--replay '" + log + "'");
  EXPECT_EQ(replay.status, 0) << replay.output;
  EXPECT_NE(replay.output.find("diverged=0 clean_exit=1"), std::string::npos)
      << replay.output;
}

}  // namespace
}  // namespace extension
