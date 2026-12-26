// Drivetrain node tests: actuator node test matrix (check_node_matrix.py),
// target-lane and feedback-gate wiring, and binary --describe/--sim/--replay.
// Deep kinematics, slew, and continuity-anchor tests live in
// @talos//frc/drivetrain:swerve_drivetrain_test.

#include <gtest/gtest.h>
#include <sys/wait.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "drivetrain/drivetrain.h"
#include "drivetrain/topics.h"
#include "frc/kinematics/geometry.h"
#include "main_processor/testing/node_binary_test_support.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/devices/testing.h"
#include "talOS/introspection/describe.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"

namespace drivetrain {
namespace {

using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr double kTauRad = 2.0 * std::numbers::pi;
constexpr double kTestVxMps = 1.0;
constexpr double kDemandTolRps = 1e-9;

std::string Runfile(const char* env) {
  return talos::testing::RunfileFromEnv(env);
}

std::string ConfigPath() { return Runfile("TALOS_TEST_CONFIG"); }

talos::config::RobotConfig Config() {
  return talos::config::ParseRobotConfig(ConfigPath());
}

SwerveGeometry Geometry() {
  return BuildSwerveGeometry(Config(), "drivetrain");
}

using Result = robot_testing::NodeRunResult;

Result RunNode(const std::string& args) {
  return robot_testing::RunNodeFromEnv(args);
}

// Writes a scratch copy of testdata/robot.toml with the first `find` in
// drivetrain.toml replaced by `replace`, under TEST_TMPDIR.
std::string ConfigEdited(const std::string& find, const std::string& replace) {
  const std::filesystem::path source = ConfigPath();
  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::filesystem::path dir =
      std::filesystem::path{tmp != nullptr ? tmp : "/tmp"} /
      "drivetrain_node_config";
  std::filesystem::create_directories(dir);
  std::filesystem::remove(dir / "robot.toml");
  std::filesystem::copy_file(source, dir / "robot.toml");
  std::stringstream text;
  text << std::ifstream{source.parent_path() / "drivetrain.toml"}.rdbuf();
  std::string toml = text.str();
  const std::size_t at = toml.find(find);
  if (at == std::string::npos) {
    throw std::runtime_error("drivetrain.toml has no '" + find + "'");
  }
  toml.replace(at, find.size(), replace);
  std::ofstream{dir / "drivetrain.toml"} << toml;
  return (dir / "robot.toml").string();
}

geometry::SwerveModulePosition Module(const DrivetrainState& state,
                                      std::size_t i) {
  switch (i) {
    case 0:
      return state.module0();
    case 1:
      return state.module1();
    case 2:
      return state.module2();
    default:
      return state.module3();
  }
}

class DrivetrainTest : public ::testing::Test {
 protected:
  explicit DrivetrainTest(std::string config = ConfigPath())
      : sim{std::move(config)} {}

  void Teleop() {
    hw.enable();
    hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
  }

  void Hold(const ChassisTarget& target, std::chrono::milliseconds duration,
            const char* source = "teleop") {
    for (auto t = 0ms; t < duration; t += 20ms) {
      talos::testing::PublishTarget(sim, "drivetrain", source, target);
      sim.step(20ms);
    }
  }

  DrivetrainState State() const {
    const auto state = sim.latest<DrivetrainState>(topics::kState);
    EXPECT_TRUE(state.has_value());
    return state.value_or(DrivetrainState{});
  }

  talos::hardware::MotorRequest Request(const std::string& device) const {
    return hw.motor_request("drivetrain", device);
  }

  void ExpectNeutral() const {
    for (const SwerveModule& module : geometry.modules) {
      EXPECT_EQ(Request(module.drive).mode, Mode::kNeutral) << module.name;
      EXPECT_EQ(Request(module.steer).mode, Mode::kNeutral) << module.name;
    }
  }

  void ExpectAppliedNeutral() const {
    for (const SwerveModule& module : geometry.modules) {
      EXPECT_EQ(hw.applied_motor("drivetrain", module.drive).mode,
                Mode::kNeutral)
          << module.name;
      EXPECT_EQ(hw.applied_motor("drivetrain", module.steer).mode,
                Mode::kNeutral)
          << module.name;
    }
  }

  std::uint64_t StateCount() const {
    return talos::detail::SimAccess::message_count(sim, topics::kState,
                                                   sizeof(DrivetrainState));
  }

  void ExpectPublishedEveryTick(std::uint64_t before,
                                std::chrono::milliseconds duration) const {
    EXPECT_EQ(StateCount() - before,
              static_cast<std::uint64_t>(duration / 5ms));
  }

  Sim sim;
  Drivetrain& drivetrain = sim.add<Drivetrain>("drivetrain");
  SimHardware hw{sim};
  const SwerveGeometry geometry = Geometry();
};

// REQ-SAFE-07
TEST_F(DrivetrainTest, DrivesAtALiveLane) {
  Teleop();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  const double expected_rps =
      kTestVxMps / (kTauRad * geometry.modules[0].wheel_radius_m);
  for (const SwerveModule& module : geometry.modules) {
    EXPECT_EQ(Request(module.drive).mode, Mode::kVelocity) << module.name;
    EXPECT_NEAR(Request(module.drive).demand, expected_rps, kDemandTolRps)
        << module.name;
    EXPECT_EQ(Request(module.steer).mode, Mode::kPosition) << module.name;
    EXPECT_NEAR(Request(module.steer).demand, 0.0, kDemandTolRps)
        << module.name;
  }
  EXPECT_TRUE(State().enabled());
}

// REQ-SAFE-02
TEST_F(DrivetrainTest, DisabledRobotGoesNeutral) {
  Teleop();
  hw.enable(false);
  const std::uint64_t before = StateCount();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  ExpectNeutral();
  ExpectAppliedNeutral();
  ExpectPublishedEveryTick(before, 40ms);
  EXPECT_FALSE(State().enabled());
  EXPECT_TRUE(State().modules_valid());
  EXPECT_TRUE(State().yaw_valid());
}

// REQ-SAFE-07
TEST_F(DrivetrainTest, StaleLaneGoesNeutral) {
  Teleop();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  sim.step(75ms);  // last publication is 95 ms old: still fresh
  for (const SwerveModule& module : geometry.modules) {
    ASSERT_EQ(Request(module.drive).mode, Mode::kVelocity) << module.name;
  }
  sim.step(5ms);  // exactly command_timeout_us
  ExpectNeutral();
}

// REQ-SAFE-07
TEST_F(DrivetrainTest, ReleasedLaneGoesNeutral) {
  Teleop();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  ASSERT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
  talos::testing::ReleaseTarget<ChassisTarget>(sim, "drivetrain", "teleop");
  sim.step(5ms);
  ExpectNeutral();
}

// REQ-SAFE-07
TEST_F(DrivetrainTest, NeverSentGoesNeutral) {
  Teleop();
  sim.step(60ms);
  ExpectNeutral();
  EXPECT_TRUE(State().modules_valid());
  EXPECT_TRUE(State().enabled());
}

// REQ-SAFE-07
TEST_F(DrivetrainTest, DriverStationLossGoesNeutral) {
  Teleop();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  ASSERT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
  hw.stop_driver_station();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 160ms);
  ExpectNeutral();
}

// REQ-CONTRACT-25
TEST_F(DrivetrainTest, DisconnectedFeedbackGoesNeutral) {
  Teleop();
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    hw.set_motor("drivetrain", geometry.modules[i].drive,
                 1.0 + static_cast<double>(i), 0.0);
  }
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  ASSERT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
  const DrivetrainState valid = State();

  hw.set_connected("drivetrain", "front_left_steer", false);
  const std::uint64_t before = StateCount();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 60ms);
  EXPECT_EQ(Request("front_left_drive").mode, Mode::kNeutral);
  EXPECT_EQ(Request("front_left_steer").mode, Mode::kNeutral);
  EXPECT_EQ(Request("back_left_drive").mode, Mode::kVelocity);
  ExpectPublishedEveryTick(before, 60ms);
  const DrivetrainState state = State();
  EXPECT_TRUE(state.enabled());
  EXPECT_FALSE(state.modules_valid());
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    EXPECT_EQ(Module(state, i).distance_m(), Module(valid, i).distance_m());
  }

  hw.set_connected("drivetrain", "front_left_steer", true);
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  EXPECT_TRUE(State().modules_valid());
  EXPECT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
}

// REQ-SAFE-22: feedback at or past command_timeout_us, or of unknown age,
// neutralizes the affected module while live modules keep driving.
TEST_F(DrivetrainTest, FeedbackAtTheGatewayAgeBoundNeutralizesItsModule) {
  Teleop();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 60ms);
  constexpr std::uint32_t kUnknownAgeUs =
      std::numeric_limits<std::uint32_t>::max();
  for (const std::uint32_t age_us : {100'000U, kUnknownAgeUs}) {
    SCOPED_TRACE(age_us);
    hw.set_motor("drivetrain", geometry.modules[0].drive, 0.0, 0.0, age_us, 0U);
    Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 20ms);
    EXPECT_FALSE(State().modules_valid());
    EXPECT_EQ(Request(geometry.modules[0].drive).mode, Mode::kNeutral);
    EXPECT_EQ(Request(geometry.modules[0].steer).mode, Mode::kNeutral);
    EXPECT_EQ(Request(geometry.modules[1].drive).mode, Mode::kVelocity);
  }
  hw.set_motor("drivetrain", geometry.modules[0].drive, 0.0, 0.0);
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  EXPECT_TRUE(State().modules_valid());
  EXPECT_EQ(Request(geometry.modules[0].drive).mode, Mode::kVelocity);
}

// REQ-SAFE-04
TEST_F(DrivetrainTest, NonFiniteDemandGoesNeutral) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  Teleop();
  for (const ChassisTarget& bad :
       {ChassisTarget{kNaN, 0.0, 0.0}, ChassisTarget{0.0, kNaN, 0.0},
        ChassisTarget{0.0, 0.0, kNaN}, ChassisTarget{kInf, 0.0, 0.0},
        ChassisTarget{0.0, -kInf, 0.0}, ChassisTarget{0.0, 0.0, kInf}}) {
    SCOPED_TRACE(::testing::Message() << bad.vx_mps() << ", " << bad.vy_mps()
                                      << ", " << bad.omega_radps());
    Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
    ASSERT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
    Hold(bad, 40ms);
    ExpectNeutral();
    const DrivetrainState state = State();
    EXPECT_TRUE(std::isfinite(state.vx_mps()));
    EXPECT_TRUE(std::isfinite(state.vy_mps()));
    EXPECT_TRUE(std::isfinite(state.omega_radps()));
    EXPECT_TRUE(std::isfinite(state.yaw_rad()));
  }
}

// REQ-SAFE-07
TEST_F(DrivetrainTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms, "auto");
  ExpectNeutral();
  talos::testing::ReleaseTarget<ChassisTarget>(sim, "drivetrain", "auto");

  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(10ms);
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  ExpectNeutral();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms, "auto");
  EXPECT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
}

// REQ-SAFE-09
TEST_F(DrivetrainTest, EarlierGenerationTargetIsIgnored) {
  Teleop();
  Hold(ChassisTarget{kTestVxMps, 0.0, 0.0}, 40ms);
  ASSERT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
  const std::uint64_t before = talos::testing::DriverStationGeneration(sim);
  hw.set_driver_station(talos::testing::DsPacket(ds::kTeleop));  // disabled
  sim.step(10ms);
  sim.step(1ms);
  hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(4ms);
  ASSERT_NE(talos::testing::DriverStationGeneration(sim), before);
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{kTestVxMps, 0.0, 0.0}, before);
  sim.step(5ms);
  ExpectNeutral();
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{kTestVxMps, 0.0, 0.0});
  sim.step(5ms);
  EXPECT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
}

// REQ-RT-06
TEST_F(DrivetrainTest, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  Teleop();
  hw.ideal_motors();
  Hold(ChassisTarget{1.0, -0.5, 0.8}, 40ms);
  ASSERT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
  ASSERT_TRUE(State().modules_valid());
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{1.0, -0.5, 0.8});
  talos::testing::AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(Request("front_left_drive").mode, Mode::kVelocity);
}

// REQ-CONTRACT-18
TEST(DrivetrainParameters, BadParameterFailsConstruction) {
  struct Row {
    const char* find;
    const char* replace;
    const char* key;
  };
  for (const Row& row : {
           Row{"wheel_radius_m = 0.0508\n", "", "wheel_radius_m"},
           Row{"wheel_radius_m = 0.0508", "wheel_radius_m = 0",
               "wheel_radius_m"},
           Row{"wheel_radius_m = 0.0508", "wheel_radius_m = nan",
               "wheel_radius_m"},
           Row{"x_m = -0.3, y_m = 0.3,", "x_m = inf, y_m = 0.3,", "x_m"},
           Row{"[subsystem]\n", "[subsystem]\nmax_linear_accel_mps2 = -1\n",
               "max_linear_accel_mps2"},
           Row{"[subsystem]\n", "[subsystem]\nmax_angular_accel_radps2 = inf\n",
               "max_angular_accel_radps2"},
       }) {
    SCOPED_TRACE(row.replace);
    Sim sim{ConfigEdited(row.find, row.replace)};
    try {
      sim.add<Drivetrain>("drivetrain");
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find(row.key), std::string::npos)
          << error.what();
    }
  }
}

TEST(DrivetrainBinary, DescribeDeclaresGeometryKeysAndStateEndpoint) {
  const Result describe = RunNode("--describe");
  ASSERT_EQ(describe.status, 0) << describe.output;
  talos::introspect::Description description;
  std::string error;
  ASSERT_TRUE(talos::introspect::DescribeReader::Parse(describe.output,
                                                       description, error))
      << error << "\n"
      << describe.output;
  ASSERT_TRUE(description.params.has_value()) << describe.output;
  std::vector<std::string> declared;
  for (const auto& read : *description.params) {
    if (read.subsystem == "drivetrain") declared.push_back(read.key);
  }
  const auto config = Config();
  const toml::table* table =
      talos::config::GetSubsystemTable(config, "drivetrain", "geometry");
  ASSERT_NE(table, nullptr);
  for (const auto& [key, value] : *table) {
    if (key.str() != "modules") {
      const std::string full = "geometry." + std::string{key.str()};
      EXPECT_NE(std::find(declared.begin(), declared.end(), full),
                declared.end())
          << full;
      continue;
    }
    const toml::array& modules = *value.as_array();
    for (std::size_t i = 0; i < modules.size(); ++i) {
      for (const auto& [field, _] : *modules[i].as_table()) {
        const std::string full = "geometry.modules[" + std::to_string(i) +
                                 "]." + std::string{field.str()};
        EXPECT_NE(std::find(declared.begin(), declared.end(), full),
                  declared.end())
            << full;
      }
    }
  }
  const bool publishes_state =
      std::any_of(description.sources.begin(), description.sources.end(),
                  [](const auto& src) {
                    return src.kind == talos::event::SourceKind::SENDER &&
                           src.name == topics::kState;
                  });
  EXPECT_TRUE(publishes_state) << describe.output;
}

TEST(DrivetrainBinary, LoggedSimRunReplaysWithoutDivergence) {
  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::string log =
      std::string{tmp != nullptr ? tmp : "/tmp"} + "/drivetrain_node_test.tlog";
  const Result run = RunNode("--sim --duration-s 1 --log '" + log + "'");
  ASSERT_EQ(run.status, 0) << run.output;
  const Result replay = RunNode("--sim --replay '" + log + "'");
  EXPECT_EQ(replay.status, 0) << replay.output;
  EXPECT_NE(replay.output.find("diverged=0 clean_exit=1"), std::string::npos)
      << replay.output;
}

}  // namespace
}  // namespace drivetrain
