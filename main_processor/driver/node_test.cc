// Driver node tests: producer node test matrix (check_node_matrix.py),
// Wake::kAtDrain ordering, re-zero button wiring, and binary
// --describe/--sim/--replay. Deep stick-shaping, heading-hold, and
// field-frame tests live in @talos//frc/driver:teleop_drive_test.

#include <gtest/gtest.h>
#include <sys/wait.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "driver/driver.h"
#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "main_processor/testing/node_binary_test_support.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/introspection/describe.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"

namespace driver {
namespace {

using namespace std::chrono_literals;
using talos::testing::LatestTarget;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr double kMaxLinearMps = 4.0;
constexpr double kMaxAngularRadps = 6.0;
constexpr double kDeadbandFrac = 0.05;
constexpr double kQuarterTurnRad = std::numbers::pi / 2.0;
constexpr double kVelTolMps = 1e-9;
constexpr const char* kRobotRelative =
    "deadband_frac = 0.05\nfield_oriented = false\n";
constexpr const char* kFieldOriented =
    "deadband_frac = 0.05\nfield_oriented = true\n";
constexpr std::uint32_t kTeleopEnabled =
    ds::kEnabled | ds::kTeleop | ds::kDsAttached;

ds::JoystickData Stick(float axis0, float axis1, float axis2,
                       std::uint32_t buttons = 0, bool connected = true) {
  ds::JoystickData stick{};
  stick.connected = connected;
  stick.axis_count = 4;
  stick.button_count = 12;
  stick.pov_count = 1;
  stick.buttons = buttons;
  stick.axes[0] = axis0;
  stick.axes[1] = axis1;
  stick.axes[2] = axis2;
  return stick;
}

ds::DriverStationData DsState(std::uint32_t flags,
                              const ds::JoystickData& stick,
                              ds::Alliance alliance = ds::Alliance::kBlue) {
  ds::DriverStationData data{};
  data.fms.flags = flags;
  data.fms.alliance = alliance;
  data.joysticks[0] = stick;
  return data;
}

using Result = robot_testing::NodeRunResult;

Result RunNode(const std::string& args) {
  return robot_testing::RunNodeFromEnv(args);
}

class Harness {
 public:
  explicit Harness(std::string_view keys = "", bool prime = true,
                   int period_us = 20000)
      : sim_{Sim::FromToml(std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
)"} + "period_us = " + std::to_string(period_us) +
                           "\n" + std::string{keys})} {
    if (prime) Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  }

  void Push(const ds::DriverStationData& state) {
    hw_->set_driver_station(state);
    sim_.step(10ms);
  }
  void Silence() { hw_.reset(); }
  void LoseStates(int count) { hw_->lose_states(count); }
  void Reboot() { hw_->reboot(); }
  void Advance(talos::Duration d) { sim_.step(d); }
  void PublishHeading(double yaw_rad, bool yaw_valid = true) {
    sim_.publish(
        drivetrain::topics::kState,
        drivetrain::DrivetrainState{
            0, true, true, yaw_valid, 0, 0, 0, yaw_rad, {}, {}, {}, {}});
    sim_.step(10ms);
  }
  std::uint64_t chassis_count() const {
    return talos::detail::SimAccess::message_count(
        sim_, "/drivetrain/target/teleop",
        sizeof(talos::TargetEnvelope<drivetrain::ChassisTarget>));
  }
  std::optional<talos::TargetEnvelope<drivetrain::ChassisTarget>> chassis_lane()
      const {
    return LatestTarget<drivetrain::ChassisTarget>(sim_, "drivetrain",
                                                   "teleop");
  }
  bool chassis_active() const {
    const auto lane = chassis_lane();
    EXPECT_TRUE(lane.has_value());
    return lane.has_value() && lane->active != 0;
  }
  drivetrain::ChassisTarget chassis() const {
    const auto lane = chassis_lane();
    EXPECT_TRUE(lane.has_value() && lane->active != 0);
    return lane.has_value() ? lane->message : drivetrain::ChassisTarget{};
  }
  DriverState state() const {
    const auto s = sim_.latest<DriverState>(topics::kState);
    EXPECT_TRUE(s.has_value());
    return s.value_or(DriverState{});
  }
  DriverStatus status() const {
    const auto s = sim_.latest<DriverStatus>(topics::kStatus);
    EXPECT_TRUE(s.has_value());
    return s.value_or(DriverStatus{});
  }

 private:
  Sim sim_;
  Driver& node_ = sim_.add<Driver>("driver");
  std::unique_ptr<SimHardware> hw_ = std::make_unique<SimHardware>(sim_);
};

// Producer matrix case 1: live joystick input maps onto the chassis lane.
TEST(Driver, SendsAtALiveInput) {
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(-0.5f, -0.75f, -0.25f)));
  const auto target = harness.chassis();
  const double magnitude = std::hypot(0.75, 0.5);
  const double linear = (magnitude - kDeadbandFrac) / (1.0 - kDeadbandFrac) *
                        kMaxLinearMps / magnitude;
  EXPECT_NEAR(target.vx_mps(), 0.75 * linear, kVelTolMps);
  EXPECT_NEAR(target.vy_mps(), 0.5 * linear, kVelTolMps);
  EXPECT_NEAR(target.omega_radps(),
              (0.25 - kDeadbandFrac) / (1.0 - kDeadbandFrac) * kMaxAngularRadps,
              kVelTolMps);
}

// Verifies rezero_button_id wiring onto TeleopDrive::Step.
TEST(Driver, ConfiguredRezeroButtonLatchesForwardHeading) {
  Harness harness{std::string{kFieldOriented} + "rezero_button_id = 4\n"};
  harness.PublishHeading(kQuarterTurnRad);
  // Button 4 is bit 3 (1u << 3 = 8u).
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0, 1u << 3)));
  EXPECT_NEAR(harness.chassis().vx_mps(), kMaxLinearMps, kVelTolMps);
  EXPECT_NEAR(harness.chassis().vy_mps(), 0.0, kVelTolMps);
}

// REQ-SAFE-13
TEST(Driver, DisabledRobotReleasesItsLanes) {
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  ASSERT_TRUE(harness.chassis_active());

  harness.Push(DsState(ds::kDsAttached, Stick(0, -1.0f, 0)));
  EXPECT_FALSE(harness.chassis_active());
  const std::uint64_t after_release = harness.chassis_count();

  harness.Push(DsState(ds::kDsAttached, Stick(0, -1.0f, 0)));
  EXPECT_EQ(harness.chassis_count(), after_release);
}

// REQ-SAFE-13
TEST(Driver, DriverStationLossReleasesItsLanes) {
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  ASSERT_TRUE(harness.chassis_active());

  harness.Silence();
  harness.Advance(300ms);
  EXPECT_FALSE(harness.chassis_active());
  const std::uint64_t after_release = harness.chassis_count();
  harness.Advance(100ms);
  EXPECT_EQ(harness.chassis_count(), after_release);
}

// REQ-CONTRACT-18
TEST(Driver, BadParameterFailsConstruction) {
  const struct {
    const char* key;
    const char* setting;
  } rows[] = {
      {"max_linear_mps", "max_linear_mps = -4.0"},
      {"max_angular_radps", "max_angular_radps = 0.0"},
      {"deadband_frac", "deadband_frac = 0.049999999999999996"},
      {"deadband_frac", "deadband_frac = 1.0"},
      {"heading_hold_radps", "heading_hold_radps = -1.0"},
      {"rezero_button_id", "rezero_button_id = 33"},
      {"heading_timeout_s", "heading_timeout_s = 0.2"},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(row.setting);
    Sim sim = Sim::FromToml(std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
)"} + row.setting + "\n");
    try {
      sim.add<Driver>("driver");
      ADD_FAILURE() << "constructed";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find(row.key), std::string::npos)
          << error.what();
    }
  }
}

// REQ-SAFE-14
TEST(Driver, NewGenerationDisarms) {
  Harness harness{kRobotRelative};
  const ds::DriverStationData held = DsState(kTeleopEnabled, Stick(0, -1, 0));
  harness.Push(held);
  ASSERT_TRUE(harness.chassis_active());
  for (const bool reboot : {false, true}) {
    if (reboot) {
      harness.Reboot();
    } else {
      harness.LoseStates(2);
      harness.Push(DsState(ds::kTeleop | ds::kDsAttached, Stick(0, -1, 0)));
    }
    harness.Push(held);
    EXPECT_FALSE(harness.chassis_active());
    harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
    harness.Push(held);
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinearMps);
  }
}

// REQ-SAFE-31, REQ-SAFE-14
TEST(Driver, RestartWithHeldStickImmediatelyReleasesPreexistingLane) {
  Sim sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
period_us = 20000
deadband_frac = 0.05
field_oriented = false
)");
  sim.add<Driver>("driver");
  SimHardware hw{sim};
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  sim.step(10ms);
  const auto held = DsState(kTeleopEnabled, Stick(0, -1, 0));
  hw.set_driver_station(held);
  sim.step(10ms);
  auto lane =
      LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  ASSERT_NE(lane->active, 0);

  sim.remove("driver");
  sim.add<Driver>("driver");
  sim.step(20ms);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_EQ(lane->active, 0);

  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  sim.step(10ms);
  hw.set_driver_station(held);
  sim.step(10ms);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_NE(lane->active, 0);
  EXPECT_DOUBLE_EQ(lane->message.vx_mps(), kMaxLinearMps);
}

struct ProbedDriver {
  explicit ProbedDriver(talos::Node& node)
      : driver{node},
        probe{node.subscribe<drivetrain::ChassisTarget>("/test/probe")} {}
  void update() { driver.update(); }
  Driver driver;
  talos::Subscription<drivetrain::ChassisTarget> probe;
};

// Verifies drive_ is declared before ds_ so /drivetrain/state wakes nothing
// and drains ahead of the Driver Station callback (Wake::kAtDrain ordering).
TEST(Driver, DrivetrainStateWakesNothingAndDrainsBeforeDriverStation) {
  Sim sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
period_us = 200000
deadband_frac = 0.05
field_oriented = true
)");
  auto& probed = sim.add<ProbedDriver>("driver");
  SimHardware hw{sim};
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  sim.step(10ms);
  hw.stop_driver_station();
  sim.step(1ms);
  sim.publish("/test/probe", drivetrain::ChassisTarget{});
  for (const double yaw : {0.0, kQuarterTurnRad}) {
    sim.publish(drivetrain::topics::kState,
                drivetrain::DrivetrainState{
                    0, true, true, true, 0, 0, 0, yaw, {}, {}, {}, {}});
    sim.step(2ms);
  }
  EXPECT_FALSE(probed.probe.has_value())
      << "a /drivetrain/state publication woke the driver";
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, -1, 0)));
  sim.step(5ms);
  EXPECT_TRUE(probed.probe.has_value());
  const auto lane =
      LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_NE(lane->active, 0);
  EXPECT_NEAR(lane->message.vx_mps(), 0.0, kVelTolMps);
  EXPECT_NEAR(lane->message.vy_mps(), -kMaxLinearMps, kVelTolMps);
}

// REQ-RT-06
TEST(Driver, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  ASSERT_TRUE(harness.chassis_active());
  const std::uint64_t before = harness.chassis_count();
  talos::testing::AllocationProbe probe;
  probe.start();
  harness.Advance(100ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_GT(harness.chassis_count(), before);
  EXPECT_TRUE(harness.chassis_active());
  EXPECT_TRUE(harness.state().armed());
  EXPECT_FALSE(harness.status().alert_warning_heading_lockout());
}

// REQ-OPS-55, REQ-RT-06: /driver/state and /driver/status expose arming state,
// blocking input, field-oriented frame, and heading-loss neutral-return
// lockout without false-alerting while disabled or disarmed.
TEST(Driver, PublishesStateAndStatusAcrossArmingAndHeadingLockout) {
  Harness harness{std::string{kFieldOriented} + "rezero_button_id = 4\n",
                  /*prime=*/false};

  // Disabled: disarmed, no blocker, no heading-lockout alert.
  harness.Push(DsState(ds::kDsAttached, Stick(0, 0, 0)));
  harness.Advance(20ms);
  EXPECT_FALSE(harness.state().armed());
  EXPECT_FALSE(harness.state().field_oriented());
  EXPECT_FALSE(harness.state().waiting_for_neutral());
  EXPECT_EQ(harness.state().arming_blocker_kind(), ArmingBlockerKind::NONE);
  EXPECT_FALSE(harness.status().alert_warning_heading_lockout());

  // Enabled in teleop with forward stick (axis 1) held: disarmed with AXIS
  // blocker on port 0, axis 1, and no false heading-lockout alert.
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  harness.Advance(20ms);
  EXPECT_FALSE(harness.state().armed());
  EXPECT_EQ(harness.state().arming_blocker_kind(), ArmingBlockerKind::AXIS);
  EXPECT_EQ(harness.state().arming_blocker_port_index(), 0);
  EXPECT_EQ(harness.state().arming_blocker_index(), 1);
  EXPECT_FALSE(harness.state().waiting_for_neutral());
  EXPECT_FALSE(harness.status().alert_warning_heading_lockout());

  // Held rezero button (button 4 = bit 3) reports BUTTON blocker.
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0, 1u << 3)));
  harness.Advance(20ms);
  EXPECT_FALSE(harness.state().armed());
  EXPECT_EQ(harness.state().arming_blocker_kind(), ArmingBlockerKind::BUTTON);
  EXPECT_EQ(harness.state().arming_blocker_port_index(), 0);
  EXPECT_EQ(harness.state().arming_blocker_index(), 4);

  // Fresh heading + neutral stick arms into field-oriented mode.
  harness.PublishHeading(0.0);
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  harness.Advance(20ms);
  EXPECT_TRUE(harness.state().armed());
  EXPECT_TRUE(harness.state().field_oriented());
  EXPECT_FALSE(harness.state().waiting_for_neutral());
  EXPECT_EQ(harness.state().arming_blocker_kind(), ArmingBlockerKind::NONE);
  EXPECT_EQ(harness.state().arming_blocker_port_index(), -1);
  EXPECT_EQ(harness.state().arming_blocker_index(), -1);
  EXPECT_FALSE(harness.status().alert_warning_heading_lockout());

  // Hold stick while heading ages past heading_timeout_s (100 ms): enters
  // waiting_for_neutral lockout and raises alert_warning_heading_lockout.
  for (int i = 0; i < 6; ++i) {
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
    harness.Advance(10ms);
  }
  EXPECT_TRUE(harness.state().armed());
  EXPECT_FALSE(harness.state().field_oriented());
  EXPECT_TRUE(harness.state().waiting_for_neutral());
  EXPECT_TRUE(harness.status().alert_warning_heading_lockout());
  EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), 0.0);

  // Centering the stick clears lockout (falls back to robot-relative while
  // heading remains stale).
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  harness.Advance(20ms);
  EXPECT_TRUE(harness.state().armed());
  EXPECT_FALSE(harness.state().field_oriented());
  EXPECT_FALSE(harness.state().waiting_for_neutral());
  EXPECT_FALSE(harness.status().alert_warning_heading_lockout());

  // Fresh heading restores field-oriented driving immediately while neutral.
  harness.PublishHeading(0.0);
  harness.Advance(20ms);
  EXPECT_TRUE(harness.state().armed());
  EXPECT_TRUE(harness.state().field_oriented());
  EXPECT_FALSE(harness.state().waiting_for_neutral());
  EXPECT_FALSE(harness.status().alert_warning_heading_lockout());

  // Disabling clears armed and field-oriented without raising lockout alert.
  harness.Push(DsState(ds::kDsAttached, Stick(0, 0, 0)));
  harness.Advance(20ms);
  EXPECT_FALSE(harness.state().armed());
  EXPECT_FALSE(harness.state().field_oriented());
  EXPECT_FALSE(harness.state().waiting_for_neutral());
  EXPECT_FALSE(harness.status().alert_warning_heading_lockout());
}

TEST(DriverNode, ConfigurableAxisIndicesSupportXboxLayoutAndRejectInvalid) {
  Harness xbox{std::string{kRobotRelative} + "turn_axis_index = 4\n"};
  ds::JoystickData stick = Stick(0.0f, 0.0f, 0.0f);
  stick.axis_count = 6;
  stick.axes[4] = -1.0f;  // Xbox Right Stick X pushed left -> +omega CCW
  xbox.Push(DsState(kTeleopEnabled, stick));
  ASSERT_TRUE(xbox.chassis_active());
  EXPECT_NEAR(xbox.chassis().omega_radps(), kMaxAngularRadps, kVelTolMps);

  for (const char* bad : {
           "turn_axis_index = -1\n",
           "turn_axis_index = 12\n",
           "forward_axis_index = 0\nstrafe_axis_index = 0\n",
           "turn_axis_index = 1\n",
       }) {
    SCOPED_TRACE(bad);
    EXPECT_THROW((Harness{std::string{kRobotRelative} + bad}),
                 std::invalid_argument);
  }
}

// REQ-CONTRACT-18, REQ-SAFE-02: Driver delegates control parsing and input
// building to driver_controls (symbolic Xbox names, slow mode, robot-relative
// hold, and fail-closed e-stop).
TEST(DriverNode, SupportsDriverControlsSymbolicBindingsSlowModeAndEstop) {
  Harness harness{std::string{kFieldOriented} + R"(
forward_axis_index = "LEFT_Y"
strafe_axis_index = "LEFT_X"
turn_axis_index = "RIGHT_X"
rezero_button_id = "Y"
slow_mode_button_id = "LB"
slow_mode_linear_scale = 0.25
slow_mode_angular_scale = 0.5
robot_relative_button_id = "RB"
)"};
  harness.PublishHeading(kQuarterTurnRad);

  // Hold slow mode (LB = button 5) + robot-relative (RB = button 6) with full
  // forward (left_y = -1) and full CCW turn (right_x = -1).
  ds::JoystickData stick = Stick(0.0f, -1.0f, 0.0f, (1u << 4) | (1u << 5));
  stick.axis_count = 6;
  stick.axes[4] = -1.0f;
  harness.Push(DsState(kTeleopEnabled, stick));
  ASSERT_TRUE(harness.chassis_active());
  EXPECT_NEAR(harness.chassis().vx_mps(), 0.25 * kMaxLinearMps, kVelTolMps);
  EXPECT_NEAR(harness.chassis().vy_mps(), 0.0, kVelTolMps);
  EXPECT_NEAR(harness.chassis().omega_radps(), 0.5 * kMaxAngularRadps,
              kVelTolMps);

  // E-stop fails closed even when enabled and teleop flags stay set.
  harness.Push(DsState(kTeleopEnabled | ds::kEStop, stick));
  EXPECT_FALSE(harness.chassis_active());
}

TEST(DriverBinary, DescribeDeclaresTargetLaneAndRezeroParam) {
  const Result describe = RunNode("--describe");
  ASSERT_EQ(describe.status, 0) << describe.output;
  talos::introspect::Description description;
  std::string error;
  ASSERT_TRUE(talos::introspect::DescribeReader::Parse(describe.output,
                                                       description, error))
      << error << "\n"
      << describe.output;
  const bool sends_lane =
      std::any_of(description.sources.begin(), description.sources.end(),
                  [](const auto& src) {
                    return src.kind == talos::event::SourceKind::SENDER &&
                           src.name == "/drivetrain/target/teleop";
                  });
  const bool sends_state =
      std::any_of(description.sources.begin(), description.sources.end(),
                  [](const auto& src) {
                    return src.kind == talos::event::SourceKind::SENDER &&
                           src.name == topics::kState;
                  });
  const bool sends_status =
      std::any_of(description.sources.begin(), description.sources.end(),
                  [](const auto& src) {
                    return src.kind == talos::event::SourceKind::SENDER &&
                           src.name == topics::kStatus;
                  });
  const bool watches_state =
      std::any_of(description.sources.begin(), description.sources.end(),
                  [](const auto& src) {
                    return src.kind == talos::event::SourceKind::WATCHER &&
                           src.name == drivetrain::topics::kState;
                  });
  EXPECT_TRUE(sends_lane) << describe.output;
  EXPECT_TRUE(sends_state) << describe.output;
  EXPECT_TRUE(sends_status) << describe.output;
  EXPECT_TRUE(watches_state) << describe.output;
  ASSERT_TRUE(description.params.has_value()) << describe.output;
  const bool declares_rezero = std::any_of(
      description.params->begin(), description.params->end(),
      [](const auto& read) {
        return read.subsystem == "driver" && read.key == "rezero_button_id";
      });
  EXPECT_TRUE(declares_rezero) << describe.output;
}

TEST(DriverBinary, LoggedSimRunReplaysWithoutDivergence) {
  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::string log =
      std::string{tmp != nullptr ? tmp : "/tmp"} + "/driver_node_test.tlog";
  const Result run = RunNode("--sim --duration-s 1 --log '" + log + "'");
  ASSERT_EQ(run.status, 0) << run.output;
  const Result replay = RunNode("--sim --replay '" + log + "'");
  EXPECT_EQ(replay.status, 0) << replay.output;
  EXPECT_NE(replay.output.find("diverged=0 clean_exit=1"), std::string::npos)
      << replay.output;
}

}  // namespace
}  // namespace driver
