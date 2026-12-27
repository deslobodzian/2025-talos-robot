#include "end_effector/intake_controller.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

namespace end_effector {
namespace {

constexpr std::uint64_t kTickNs = 10'000'000;
constexpr double kFreeSpinRps = 100.0;

// Free-spinning rollers with the named CANranges tripped: b, f, l, r.
IntakeSensors Tripped(const std::string& names) {
  IntakeSensors s;
  s.valid = true;
  s.back = names.find('b') != std::string::npos;
  s.front = names.find('f') != std::string::npos;
  s.front_left = names.find('l') != std::string::npos;
  s.front_right = names.find('r') != std::string::npos;
  s.top_rotor_rps = kFreeSpinRps;
  s.left_rotor_rps = kFreeSpinRps;
  s.right_rotor_rps = kFreeSpinRps;
  return s;
}

struct Case {
  IntakeMode mode;
  std::string tripped;
  IntakeAction action;
  double top_v;
  double left_v;
  double right_v;
  bool hold_vertical{false};
};

// Team 2910's published transition and voltage tables, plus coordinated
// top-roller indexing and active vertical-wheel position hold, one row per
// branch.
// REQ-R3
TEST(IntakeController, Matches2910Tables) {
  using M = IntakeMode;
  using A = IntakeAction;
  const std::vector<Case> cases = {
      {M::OFF, "bflr", A::NEUTRAL, 0, 0, 0, false},
      {M::COLLECT_CORAL_STRAIGHT, "", A::COLLECT, 12, 12, 12, false},
      {M::COLLECT_CORAL_STRAIGHT, "f", A::COLLECT, 12, 12, 12, false},
      {M::COLLECT_CORAL_STRAIGHT, "lr", A::INDEX_RIGHT, 12, 10, -10, false},
      {M::COLLECT_CORAL_STRAIGHT, "bf", A::HOLD, 0, 0, 0, false},
      {M::COLLECT_CORAL_STRAIGHT, "blr", A::HOLD, 0, 0, 0, false},
      {M::COLLECT_CORAL_STATION, "", A::COLLECT, 12, 5, 5, false},
      {M::COLLECT_CORAL_STATION, "b", A::HOLD, 0, 0, 0, false},
      {M::COLLECT_CORAL_HORIZONTAL, "", A::COLLECT, 12, 0, 0, false},
      {M::COLLECT_CORAL_HORIZONTAL, "flr", A::HOLD, 5, 0, 0, false},
      {M::COLLECT_CORAL_HORIZONTAL, "bf", A::STRAIGHT_TO_HORIZONTAL, 12, -12,
       12, false},
      {M::COLLECT_CORAL_HORIZONTAL, "l", A::INDEX_RIGHT, 12, 5, -5, false},
      {M::COLLECT_CORAL_HORIZONTAL, "r", A::INDEX_LEFT, 12, -5, 5, false},
      {M::COLLECT_CORAL_HORIZONTAL, "f", A::INDEX_LEFT, 12, -5, 5, false},
      {M::HOLD_CORAL_STRAIGHT, "bf", A::HOLD, 0, 0, 0, true},
      {M::HOLD_CORAL_STRAIGHT, "b", A::INDEX_FORWARD, -1.87, -1, -1, false},
      {M::HOLD_CORAL_STRAIGHT, "f", A::INDEX_BACKWARD, 2.81, 1.5, 1.5, false},
      {M::HOLD_CORAL_STRAIGHT, "", A::HOLD, 0, 0, 0, false},
      {M::HOLD_CORAL_HORIZONTAL, "flr", A::HOLD, 5, 0, 0, false},
      {M::INDEX_CORAL_FORWARD, "bf", A::INDEX_FORWARD, -1.87, -1, -1, false},
      {M::INDEX_CORAL_FORWARD, "f", A::HOLD, 0, 0, 0, true},
      {M::INDEX_CORAL_FORWARD, "", A::HOLD, 0, 0, 0, false},
      {M::INDEX_CORAL_BACKWARD, "bf", A::INDEX_BACKWARD, 2.81, 1.5, 1.5, false},
      {M::INDEX_CORAL_BACKWARD, "b", A::HOLD, 0, 0, 0, true},
      {M::INDEX_CORAL_BACKWARD, "", A::HOLD, 0, 0, 0, false},
      {M::EJECT_CORAL_FORWARD, "b", A::EJECT, -12, -12, -12, false},
      {M::EJECT_CORAL_BACKWARD, "f", A::EJECT, 12, 12, 12, false},
      {M::EJECT_CORAL_L1, "f", A::EJECT, -1, -2.5, -2.5, false},
      {M::EJECT_CORAL_L1, "", A::EJECT, -5, 0, 0, false},
      {M::COLLECT_ALGAE, "", A::COLLECT_ALGAE, -12, 0, 0, false},
      {M::EJECT_ALGAE_NET, "", A::EJECT, 12, 0, 0, false},
      {M::EJECT_ALGAE_PROCESSOR, "", A::EJECT, 1, 0, 0, false},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(std::string{EnumNameIntakeMode(c.mode)} + " tripped '" +
                 c.tripped + "'");
    IntakeController controller;
    const IntakeOutput out =
        controller.Update(c.mode, Tripped(c.tripped), kTickNs);
    EXPECT_EQ(out.action, c.action) << EnumNameIntakeAction(out.action);
    EXPECT_DOUBLE_EQ(out.top_v, c.top_v);
    EXPECT_DOUBLE_EQ(out.left_v, c.left_v);
    EXPECT_DOUBLE_EQ(out.right_v, c.right_v);
    EXPECT_EQ(out.hold_vertical, c.hold_vertical);
  }
}

// REQ-CONTRACT-47: modes that steer by the CANranges stop without them;
// ejecting does not need them.
TEST(IntakeController, InvalidRangesStopSteeringButNotEjecting) {
  IntakeSensors s = Tripped("");
  s.valid = false;
  for (const IntakeMode mode :
       {IntakeMode::COLLECT_CORAL_STRAIGHT, IntakeMode::COLLECT_CORAL_STATION,
        IntakeMode::COLLECT_CORAL_HORIZONTAL, IntakeMode::INDEX_CORAL_FORWARD,
        IntakeMode::INDEX_CORAL_BACKWARD, IntakeMode::HOLD_CORAL_STRAIGHT}) {
    SCOPED_TRACE(EnumNameIntakeMode(mode));
    IntakeController controller;
    const IntakeOutput out = controller.Update(mode, s, kTickNs);
    EXPECT_EQ(out.top_v, 0.0);
    EXPECT_EQ(out.left_v, 0.0);
    EXPECT_EQ(out.right_v, 0.0);
    EXPECT_FALSE(out.hold_vertical);
  }
  IntakeController controller;
  EXPECT_EQ(
      controller.Update(IntakeMode::EJECT_CORAL_FORWARD, s, kTickNs).left_v,
      -12.0);
}

struct JamRun {
  double first_release_s{-1.0};
  IntakeAction release{IntakeAction::NEUTRAL};
  IntakeOutput output{};
};

JamRun RunStalled(IntakeController& controller, const std::string& tripped,
                  double seconds,
                  IntakeMode mode = IntakeMode::COLLECT_CORAL_STRAIGHT) {
  IntakeSensors s = Tripped(tripped);
  s.left_rotor_rps = 2.0;
  s.right_rotor_rps = 2.0;
  JamRun run;
  for (std::uint64_t now_ns = kTickNs;
       static_cast<double>(now_ns) * 1e-9 < seconds; now_ns += kTickNs) {
    const IntakeOutput out = controller.Update(mode, s, now_ns);
    if (out.action != IntakeAction::COLLECT) {
      run.first_release_s = static_cast<double>(now_ns) * 1e-9;
      run.release = out.action;
      run.output = out;
      return run;
    }
  }
  return run;
}

// A wedged Coral stalls both vertical wheels: the wheel on its body's side
// backs out while the other keeps pulling, which turns it. REQ-R3
TEST(IntakeController, StalledWheelsReleaseTheCoralsSide) {
  IntakeController left;
  const JamRun from_left = RunStalled(left, "l", 1.0);
  EXPECT_EQ(from_left.release, IntakeAction::UNJAM_LEFT);
  EXPECT_EQ(from_left.output.left_v, -10.0);
  EXPECT_EQ(from_left.output.right_v, 12.0);
  // Not while the wheels are still spinning up.
  EXPECT_GE(from_left.first_release_s, 0.28);

  IntakeController right;
  const JamRun from_right = RunStalled(right, "r", 1.0);
  EXPECT_EQ(from_right.release, IntakeAction::UNJAM_RIGHT);
  EXPECT_EQ(from_right.output.left_v, 12.0);
  EXPECT_EQ(from_right.output.right_v, -10.0);

  // Station intake runs at 5 V: back-out stays net-inward (-2.5 V vs +5 V) so
  // a wedged chute Coral turns in rather than being ejected onto the floor.
  IntakeController station;
  const JamRun from_station =
      RunStalled(station, "l", 1.0, IntakeMode::COLLECT_CORAL_STATION);
  EXPECT_EQ(from_station.release, IntakeAction::UNJAM_LEFT);
  EXPECT_EQ(from_station.output.left_v, -2.5);
  EXPECT_EQ(from_station.output.right_v, 5.0);
}

TEST(IntakeController, UnjamCanBeDisabled) {
  UnjamParams off;
  off.enabled = false;
  IntakeController controller{IntakeVoltages{}, AlgaeDetection{}, off};
  EXPECT_LT(RunStalled(controller, "l", 2.0).first_release_s, 0.0);
}

// REQ-R3: a Coral lying diagonally over the rear sensor is not in yet: the
// wheels keep pulling, and free it when it wedges.
TEST(IntakeController, SkewedCoralIsPulledStraight) {
  IntakeController controller;
  for (const char* tripped : {"bl", "br", "bfl", "bfr"}) {
    SCOPED_TRACE(tripped);
    const IntakeOutput out = controller.Update(
        IntakeMode::COLLECT_CORAL_STRAIGHT, Tripped(tripped), kTickNs);
    EXPECT_EQ(out.action, IntakeAction::COLLECT);
    EXPECT_EQ(out.left_v, 12.0);
    EXPECT_EQ(out.right_v, 12.0);
  }
  IntakeController wedged;
  EXPECT_EQ(RunStalled(wedged, "bfl", 1.0).release, IntakeAction::UNJAM_LEFT);
}

// REQ-R3: a wedged Coral clears its corner sensor as the un-jam starts to turn
// it. Stopping there lets it spring back, over and over; the release goes on
// until the Coral has read straight for a while.
TEST(IntakeController, UnjamOutlastsAMomentaryStraightReading) {
  IntakeController controller;
  const auto update = [&](const char* tripped, std::uint64_t now_ns) {
    IntakeSensors s = Tripped(tripped);
    s.left_rotor_rps = s.right_rotor_rps = 2.0;  // stalled
    return controller.Update(IntakeMode::COLLECT_CORAL_STRAIGHT, s, now_ns)
        .action;
  };
  std::uint64_t now_ns = 0;
  IntakeAction action = IntakeAction::COLLECT;
  while (action != IntakeAction::UNJAM_RIGHT) {
    now_ns += kTickNs;
    ASSERT_LT(now_ns, 1'000'000'000u);
    action = update("bfr", now_ns);
  }
  const double straight_s = UnjamParams{}.straight_s;
  const auto straight_ns = static_cast<std::uint64_t>(straight_s * 1.0e9);
  const std::uint64_t skewed_ns = now_ns;
  for (now_ns += kTickNs; now_ns < skewed_ns + straight_ns; now_ns += kTickNs) {
    EXPECT_EQ(update("bf", now_ns), IntakeAction::UNJAM_RIGHT);
  }
  EXPECT_EQ(update("bf", skewed_ns + straight_ns), IntakeAction::HOLD);
}

// Algae is held once the rollers, having spun freely, stall on it; a start
// from rest is not a capture, and a ball lost lets them spin again.
// REQ-R3
TEST(IntakeController, AlgaeIsTheTopRollerStallingAfterSpinning) {
  IntakeController controller;
  std::uint64_t now_ns = 0;
  const auto tick = [&](double top_rps, double supply_a = 2.0) {
    IntakeSensors s = Tripped("");
    s.top_rotor_rps = top_rps;
    s.top_supply_a = supply_a;
    now_ns += kTickNs;
    return controller.Update(IntakeMode::COLLECT_ALGAE, s, now_ns);
  };
  tick(0.0);
  EXPECT_FALSE(controller.has_algae()) << "a start from rest";
  tick(-90.0, 20.0);
  tick(-5.0);
  EXPECT_FALSE(controller.has_algae()) << "still accelerating";
  tick(-100.0);
  tick(-50.0);
  EXPECT_FALSE(controller.has_algae());
  const IntakeOutput held = tick(-10.0);
  EXPECT_TRUE(controller.has_algae());
  EXPECT_EQ(held.action, IntakeAction::HOLD_ALGAE);
  EXPECT_EQ(held.top_v, -12.0) << "the hold is the rollers' stall torque";
  tick(-60.0);
  EXPECT_TRUE(controller.has_algae());
  tick(-75.0);
  EXPECT_FALSE(controller.has_algae());
  tick(-10.0);
  EXPECT_TRUE(controller.has_algae()) << "recaptured";
  controller.Update(IntakeMode::EJECT_ALGAE_NET, Tripped(""), now_ns);
  EXPECT_FALSE(controller.has_algae());
}

}  // namespace
}  // namespace end_effector
