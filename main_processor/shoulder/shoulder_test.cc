#include "shoulder/shoulder.h"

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

#include "talOS/devices/testing.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/contract_test_suite.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"

namespace shoulder {
namespace {

using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::Sim;
namespace ct = talos::testing;
namespace ds = talos::driver_station;

constexpr double kGravityFfV = 0.28;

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

class ShoulderTest : public ct::ActuatorNodeFixture<Shoulder> {
 protected:
  ShoulderTest() : ActuatorNodeFixture{ConfigPath(), "shoulder"} {}

  void Teleop() { EnableWithDs(ct::DsPacket(ds::kEnabled | ds::kTeleop)); }

  void Hold(double angle_rad, std::chrono::milliseconds duration,
            const char* source = "super") {
    HoldLane(duration, 20ms, [&] {
      ct::PublishTarget(sim, "shoulder", source, ShoulderTarget{angle_rad});
    });
  }

  ShoulderState State() const {
    return LatestOrFail<ShoulderState>(topics::kState);
  }

  void ExpectNeutral() const {
    ExpectMotorsNeutral({"shoulder_leader"});
    EXPECT_DOUBLE_EQ(State().target_angle_rad(), 0.0);
    EXPECT_FALSE(State().at_goal());
    EXPECT_FALSE(State().enabled());
  }
};

// REQ-SAFE-07
TEST_F(ShoulderTest, DrivesAtALiveLane) {
  Teleop();
  hw.ideal_motors();
  Hold(0.85, 80ms);

  const auto req = hw.motor_request("shoulder", "shoulder_leader");
  EXPECT_EQ(req.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(req.demand, 0.85 / kRadPerRot);
  EXPECT_NEAR(req.feedforward_v, kGravityFfV * std::cos(0.85), 1e-6);
  const ShoulderState s = State();
  EXPECT_DOUBLE_EQ(s.target_angle_rad(), 0.85);
  EXPECT_NEAR(s.angle_rad(), 0.85, 1e-6);
  EXPECT_TRUE(s.at_goal());
  EXPECT_TRUE(s.enabled());
  EXPECT_TRUE(s.motor_connected());
}

TEST_F(ShoulderTest, ClampsTargetsToSoftwareLimits) {
  Teleop();
  hw.ideal_motors();
  Hold(2.80, 60ms);
  EXPECT_DOUBLE_EQ(hw.motor_request("shoulder", "shoulder_leader").demand,
                   2.05 / kRadPerRot);
  EXPECT_DOUBLE_EQ(State().target_angle_rad(), 2.05);

  Hold(-0.90, 60ms);
  EXPECT_DOUBLE_EQ(hw.motor_request("shoulder", "shoulder_leader").demand,
                   -0.04 / kRadPerRot);
  EXPECT_DOUBLE_EQ(State().target_angle_rad(), -0.04);
}

TEST_F(ShoulderTest, CancoderAbsoluteWrappedZeroingHandlesWraparound) {
  // CANcoder reports -0.75 rot (wraps to +0.25 rot = +pi/2 inside [-0.04, 2.05]
  // rad), while motor starts at raw 4.0 rot.
  hw.set_motor("shoulder", "shoulder_leader", 4.0, 0.0);
  hw.set_cancoder("shoulder", "shoulder_encoder", -0.75, 0.0);
  Teleop();
  EXPECT_NEAR(State().angle_rad(), 0.25 * kRadPerRot, 1e-6);
}

// REQ-SAFE-02
TEST_F(ShoulderTest, DisabledRobotGoesNeutral) {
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
TEST_F(ShoulderTest, StaleLaneGoesNeutral) {
  CheckStaleTargetNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.80, 60ms);
      },
      120ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(ShoulderTest, ReleasedLaneGoesNeutral) {
  CheckReleasedLaneNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.80, 60ms);
      },
      [&] { ct::ReleaseTarget<ShoulderTarget>(sim, "shoulder", "super"); },
      20ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(ShoulderTest, NeverSentGoesNeutral) {
  CheckNeverSentNeutrality([&] { Teleop(); }, 60ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(ShoulderTest, DriverStationLossGoesNeutral) {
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
TEST_F(ShoulderTest, DisconnectedFeedbackGoesNeutral) {
  CheckFaultNeutrality(
      "shoulder_leader",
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
TEST_F(ShoulderTest, NonFiniteDemandGoesNeutral) {
  Teleop();
  hw.ideal_motors();
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    Hold(0.60, 40ms);
    ASSERT_EQ(hw.motor_request("shoulder", "shoulder_leader").mode,
              Mode::kMotionMagic);
    Hold(bad, 40ms);
    ExpectNeutral();
  }
}

// REQ-SAFE-07
TEST_F(ShoulderTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(0.60, 40ms, "auto");
  ExpectNeutral();
  ct::ReleaseTarget<ShoulderTarget>(sim, "shoulder", "auto");

  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(20ms);
  Hold(0.60, 40ms, "teleop");
  ExpectNeutral();
  Hold(0.60, 40ms, "auto");
  EXPECT_EQ(hw.motor_request("shoulder", "shoulder_leader").mode,
            Mode::kMotionMagic);
}

// REQ-SAFE-09
TEST_F(ShoulderTest, EarlierGenerationTargetIsIgnored) {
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
        ct::PublishTarget(sim, "shoulder", "super", ShoulderTarget{0.60},
                          before);
      },
      [&] { ExpectNeutral(); },
      [&] {
        Hold(0.60, 40ms);
        EXPECT_EQ(hw.motor_request("shoulder", "shoulder_leader").mode,
                  Mode::kMotionMagic);
      });
}

// REQ-RT-06
TEST_F(ShoulderTest, UpdateDoesNotAllocate) {
  CheckUpdateDoesNotAllocate(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(0.95, 40ms);
        ct::PublishTarget(sim, "shoulder", "super", ShoulderTarget{0.95});
      },
      [&] {
        EXPECT_EQ(hw.motor_request("shoulder", "shoulder_leader").mode,
                  Mode::kMotionMagic);
        EXPECT_TRUE(State().at_goal());
      });
}

// REQ-CONTRACT-18
TEST(ShoulderParameters, BadParameterFailsConstruction) {
  const auto make_toml = [](std::string_view extra) {
    return std::string{R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.shoulder]
)"} + std::string{extra} +
           R"(
[subsystems.shoulder.motors.shoulder_leader]
type = "TalonFX"
can_id = 19
max_velocity_rps = 1.0
)";
  };

  for (const auto& [setting, key] :
       std::initializer_list<std::pair<const char*, const char*>>{
           {"min_angle_rad = nan", "min_angle_rad"},
           {"max_angle_rad = -0.5\nmin_angle_rad = 0.5", "max_angle_rad"},
           {"angle_tolerance_rad = 0.0", "angle_tolerance_rad"},
           {"gravity_ff_v = inf", "gravity_ff_v"},
           {"gravity_zero_rad = nan", "gravity_zero_rad"},
           {"cancoder_offset_rot = nan", "cancoder_offset_rot"},
           {"cancoder_rot_per_sensor_rot = 0.0", "cancoder_rot_per_sensor_rot"},
           {"slot = 3", "slot"},
       }) {
    SCOPED_TRACE(setting);
    auto s = Sim::FromToml(make_toml(setting));
    try {
      s.add<Shoulder>("shoulder");
      ADD_FAILURE() << "accepted invalid " << key;
    } catch (const std::invalid_argument& err) {
      EXPECT_NE(std::string{err.what()}.find(key), std::string::npos)
          << err.what();
    }
  }
}

TEST(ShoulderBinary, DescribeAndReplay) {
  const NodeRunResult desc = RunNode("--describe");
  EXPECT_EQ(desc.status, 0) << desc.output;
  EXPECT_NE(desc.output.find("/shoulder/state"), std::string::npos);

  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::string log =
      std::string{tmp != nullptr ? tmp : "/tmp"} + "/shoulder_test.tlog";
  const NodeRunResult sim_run =
      RunNode("--sim --duration-s 1 --log '" + log + "'");
  ASSERT_EQ(sim_run.status, 0) << sim_run.output;
  const NodeRunResult replay = RunNode("--replay '" + log + "'");
  EXPECT_EQ(replay.status, 0) << replay.output;
  EXPECT_NE(replay.output.find("diverged=0 clean_exit=1"), std::string::npos)
      << replay.output;
}

}  // namespace
}  // namespace shoulder
