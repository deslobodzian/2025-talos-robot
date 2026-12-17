#include "coral_intake/coral_intake.h"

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

namespace coral_intake {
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

class CoralIntakeTest : public ct::ActuatorNodeFixture<CoralIntake> {
 protected:
  CoralIntakeTest() : ActuatorNodeFixture{ConfigPath(), "coral_intake"} {}

  void Teleop() { EnableWithDs(ct::DsPacket(ds::kEnabled | ds::kTeleop)); }

  void Hold(double angle_rad, double roller_rps, double funnel_rps,
            std::chrono::milliseconds duration, const char* source = "super") {
    HoldLane(duration, 20ms, [&] {
      ct::PublishTarget(sim, "coral_intake", source,
                        CoralIntakeTarget{angle_rad, roller_rps, funnel_rps});
    });
  }

  CoralIntakeState State() const {
    return LatestOrFail<CoralIntakeState>(topics::kState);
  }

  void ExpectNeutral() const {
    ExpectMotorsNeutral(
        {"intake_pivot_motor", "intake_roller_motor", "funnel_roller_motor"});
    EXPECT_DOUBLE_EQ(State().target_angle_rad(), 0.0);
    EXPECT_FALSE(State().at_goal());
    EXPECT_FALSE(State().enabled());
  }
};

// REQ-SAFE-07
TEST_F(CoralIntakeTest, DrivesAtALiveLane) {
  Teleop();
  hw.ideal_motors();
  Hold(1.30, 24.0, 12.0, 80ms);

  const auto pivot = hw.motor_request("coral_intake", "intake_pivot_motor");
  const auto roller = hw.motor_request("coral_intake", "intake_roller_motor");
  const auto funnel = hw.motor_request("coral_intake", "funnel_roller_motor");
  EXPECT_EQ(pivot.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(pivot.demand, 1.30 / kRadPerRot);
  EXPECT_EQ(roller.mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(roller.demand, 24.0);
  EXPECT_EQ(funnel.mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(funnel.demand, 12.0);

  const CoralIntakeState s = State();
  EXPECT_DOUBLE_EQ(s.target_angle_rad(), 1.30);
  EXPECT_NEAR(s.angle_rad(), 1.30, 1e-6);
  EXPECT_TRUE(s.at_goal());
  EXPECT_TRUE(s.enabled());
  EXPECT_TRUE(s.motor_connected());
}

TEST_F(CoralIntakeTest, ClampsPivotLimitsAndRollerVelocities) {
  Teleop();
  hw.ideal_motors();
  Hold(2.20, 80.0, -70.0, 60ms);
  EXPECT_DOUBLE_EQ(
      hw.motor_request("coral_intake", "intake_pivot_motor").demand,
      1.45 / kRadPerRot);
  EXPECT_DOUBLE_EQ(
      hw.motor_request("coral_intake", "intake_roller_motor").demand, 40.0);
  EXPECT_DOUBLE_EQ(
      hw.motor_request("coral_intake", "funnel_roller_motor").demand, -30.0);

  Hold(-0.50, 0.0, 0.0, 60ms);
  EXPECT_DOUBLE_EQ(
      hw.motor_request("coral_intake", "intake_pivot_motor").demand, 0.0);
  EXPECT_EQ(hw.motor_request("coral_intake", "intake_roller_motor").mode,
            Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("coral_intake", "funnel_roller_motor").mode,
            Mode::kNeutral);
}

// REQ-CONTRACT-47
TEST_F(CoralIntakeTest, InvalidFunnelBeamReportsValidityAndHoldsLastValid) {
  hw.set_digital_input("coral_intake", "funnel_beam", true);
  hw.set_connected("coral_intake", "funnel_beam", false);
  Teleop();
  EXPECT_FALSE(State().funnel_beam_valid());
  EXPECT_FALSE(State().has_funnel_coral());

  hw.set_connected("coral_intake", "funnel_beam", true);
  sim.step(20ms);
  EXPECT_TRUE(State().funnel_beam_valid());
  EXPECT_TRUE(State().has_funnel_coral());

  hw.set_digital_input("coral_intake", "funnel_beam", false);
  hw.set_connected("coral_intake", "funnel_beam", false);
  sim.step(20ms);
  EXPECT_FALSE(State().funnel_beam_valid());
  EXPECT_TRUE(State().has_funnel_coral());

  hw.set_connected("coral_intake", "funnel_beam", true);
  sim.step(20ms);
  EXPECT_TRUE(State().funnel_beam_valid());
  EXPECT_FALSE(State().has_funnel_coral());
}

// REQ-SAFE-02
TEST_F(CoralIntakeTest, DisabledRobotGoesNeutral) {
  CheckDisabledNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(1.20, 20.0, 10.0, 60ms);
        ASSERT_TRUE(State().enabled());
      },
      [&] { Hold(1.20, 20.0, 10.0, 40ms); }, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(CoralIntakeTest, StaleLaneGoesNeutral) {
  CheckStaleTargetNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(1.20, 20.0, 10.0, 60ms);
      },
      120ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(CoralIntakeTest, ReleasedLaneGoesNeutral) {
  CheckReleasedLaneNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(1.20, 20.0, 10.0, 60ms);
      },
      [&] {
        ct::ReleaseTarget<CoralIntakeTarget>(sim, "coral_intake", "super");
      },
      20ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(CoralIntakeTest, NeverSentGoesNeutral) {
  CheckNeverSentNeutrality([&] { Teleop(); }, 60ms, [&] { ExpectNeutral(); });
}

// REQ-SAFE-07
TEST_F(CoralIntakeTest, DriverStationLossGoesNeutral) {
  CheckDriverStationLossNeutrality(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(1.20, 20.0, 10.0, 60ms);
      },
      [&] {
        hw.stop_driver_station();
        Hold(1.20, 20.0, 10.0, 140ms);
      },
      [&] { ExpectNeutral(); });
}

// REQ-CONTRACT-25
TEST_F(CoralIntakeTest, DisconnectedFeedbackGoesNeutral) {
  CheckFaultNeutrality(
      "intake_pivot_motor",
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(1.20, 20.0, 10.0, 60ms);
        ASSERT_TRUE(State().motor_connected());
      },
      [&] { Hold(1.20, 20.0, 10.0, 40ms); },
      [&] {
        ExpectNeutral();
        EXPECT_FALSE(State().motor_connected());
      },
      /*reconnect_after=*/true);
  Hold(1.20, 20.0, 10.0, 40ms);
  EXPECT_TRUE(State().motor_connected());
  EXPECT_TRUE(State().enabled());
}

// REQ-SAFE-04
TEST_F(CoralIntakeTest, NonFiniteDemandGoesNeutral) {
  Teleop();
  hw.ideal_motors();
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    Hold(1.00, 15.0, 10.0, 40ms);
    ASSERT_TRUE(State().enabled());
    Hold(bad, 15.0, 10.0, 40ms);
    ExpectNeutral();

    Hold(1.00, 15.0, 10.0, 40ms);
    ASSERT_TRUE(State().enabled());
    Hold(1.00, bad, 10.0, 40ms);
    ExpectNeutral();

    Hold(1.00, 15.0, 10.0, 40ms);
    ASSERT_TRUE(State().enabled());
    Hold(1.00, 15.0, bad, 40ms);
    ExpectNeutral();
  }
}

// REQ-SAFE-07
TEST_F(CoralIntakeTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(1.00, 15.0, 10.0, 40ms, "auto");
  ExpectNeutral();
  ct::ReleaseTarget<CoralIntakeTarget>(sim, "coral_intake", "auto");

  hw.set_driver_station(ct::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(20ms);
  Hold(1.00, 15.0, 10.0, 40ms, "teleop");
  ExpectNeutral();
  Hold(1.00, 15.0, 10.0, 40ms, "auto");
  EXPECT_EQ(hw.motor_request("coral_intake", "intake_pivot_motor").mode,
            Mode::kMotionMagic);
}

// REQ-SAFE-09
TEST_F(CoralIntakeTest, EarlierGenerationTargetIsIgnored) {
  ct::VerifyEarlierGenerationTargetIgnored(
      sim, hw,
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(1.00, 15.0, 10.0, 40ms);
      },
      [&] { return ct::DriverStationGeneration(sim); },
      ct::DsPacket(ds::kTeleop), ct::DsPacket(ds::kEnabled | ds::kTeleop),
      [&](std::uint64_t before) {
        ct::PublishTarget(sim, "coral_intake", "super",
                          CoralIntakeTarget{1.00, 15.0, 10.0}, before);
      },
      [&] { ExpectNeutral(); },
      [&] {
        Hold(1.00, 15.0, 10.0, 40ms);
        EXPECT_EQ(hw.motor_request("coral_intake", "intake_pivot_motor").mode,
                  Mode::kMotionMagic);
      });
}

// REQ-RT-06
TEST_F(CoralIntakeTest, UpdateDoesNotAllocate) {
  CheckUpdateDoesNotAllocate(
      [&] {
        Teleop();
        hw.ideal_motors();
        Hold(1.20, 20.0, 10.0, 40ms);
        ct::PublishTarget(sim, "coral_intake", "super",
                          CoralIntakeTarget{1.20, 20.0, 10.0});
      },
      [&] { EXPECT_TRUE(State().at_goal()); });
}

// REQ-CONTRACT-18
TEST(CoralIntakeParameters, BadParameterFailsConstruction) {
  const auto make_toml = [](std::string_view extra) {
    return std::string{R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.coral_intake]
)"} + std::string{extra} +
           R"(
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
)";
  };

  for (const auto& [setting, key] :
       std::initializer_list<std::pair<const char*, const char*>>{
           {"min_angle_rad = nan", "min_angle_rad"},
           {"max_angle_rad = -0.1\nmin_angle_rad = 0.5", "max_angle_rad"},
           {"angle_tolerance_rad = 0.0", "angle_tolerance_rad"},
           {"pivot_slot = 3", "pivot_slot"},
           {"roller_slot = -1", "roller_slot"},
           {"funnel_slot = 5", "funnel_slot"},
       }) {
    SCOPED_TRACE(setting);
    auto s = Sim::FromToml(make_toml(setting));
    try {
      s.add<CoralIntake>("coral_intake");
      ADD_FAILURE() << "accepted invalid " << key;
    } catch (const std::invalid_argument& err) {
      EXPECT_NE(std::string{err.what()}.find(key), std::string::npos)
          << err.what();
    }
  }
}

TEST(CoralIntakeBinary, DescribeAndReplay) {
  const NodeRunResult desc = RunNode("--describe");
  EXPECT_EQ(desc.status, 0) << desc.output;
  EXPECT_NE(desc.output.find("/coral_intake/state"), std::string::npos);

  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::string log =
      std::string{tmp != nullptr ? tmp : "/tmp"} + "/coral_intake_test.tlog";
  const NodeRunResult sim_run =
      RunNode("--sim --duration-s 1 --log '" + log + "'");
  ASSERT_EQ(sim_run.status, 0) << sim_run.output;
  const NodeRunResult replay = RunNode("--replay '" + log + "'");
  EXPECT_EQ(replay.status, 0) << replay.output;
  EXPECT_NE(replay.output.find("diverged=0 clean_exit=1"), std::string::npos)
      << replay.output;
}

}  // namespace
}  // namespace coral_intake
