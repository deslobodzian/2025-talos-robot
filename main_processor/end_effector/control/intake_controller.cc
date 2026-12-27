#include "end_effector/intake_controller.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace end_effector {
namespace {

constexpr double kNsPerS = 1.0e9;

std::uint64_t ToNs(double seconds) {
  return static_cast<std::uint64_t>(std::llround(seconds * kNsPerS));
}

constexpr IntakeOutput Vertical(double vertical_v, IntakeAction action,
                                double top_v = 0.0,
                                bool hold_vertical = false) {
  return {top_v, vertical_v, vertical_v, hold_vertical, action};
}

}  // namespace

IntakeOutput IntakeController::Update(IntakeMode mode,
                                      const IntakeSensors& sensors,
                                      std::uint64_t now_ns) {
  if (mode != last_mode_) {
    ResetJam();
    was_skewed_ = false;
    last_mode_ = mode;
    mode_since_ns_ = now_ns;
  }
  if (mode != IntakeMode::COLLECT_ALGAE) {
    algae_armed_ = false;
    has_algae_ = false;
  }
  switch (mode) {
    case IntakeMode::OFF:
      return {};
    case IntakeMode::COLLECT_CORAL_STRAIGHT:
      return CollectStraight(sensors, volts_.collect_vertical_v,
                             volts_.index_side_fast_v, now_ns);
    case IntakeMode::COLLECT_CORAL_STATION:
      return CollectStraight(sensors, volts_.collect_station_vertical_v,
                             0.5 * volts_.collect_station_vertical_v, now_ns);
    case IntakeMode::COLLECT_CORAL_HORIZONTAL:
      return CollectHorizontal(sensors);
    case IntakeMode::HOLD_CORAL_STRAIGHT:
      return HoldStraight(sensors);
    case IntakeMode::HOLD_CORAL_HORIZONTAL:
      return Vertical(0.0, IntakeAction::HOLD, volts_.hold_horizontal_top_v);
    case IntakeMode::INDEX_CORAL_FORWARD:
      if (!sensors.valid) return {};
      return sensors.back
                 ? Vertical(volts_.index_forward_v, IntakeAction::INDEX_FORWARD,
                            volts_.index_forward_top_v)
                 : Vertical(0.0, IntakeAction::HOLD, 0.0, sensors.front);
    case IntakeMode::INDEX_CORAL_BACKWARD:
      if (!sensors.valid) return {};
      return sensors.front
                 ? Vertical(volts_.index_backward_v,
                            IntakeAction::INDEX_BACKWARD,
                            volts_.index_backward_top_v)
                 : Vertical(0.0, IntakeAction::HOLD, 0.0, sensors.back);
    case IntakeMode::EJECT_CORAL_FORWARD:
      return Vertical(-volts_.eject_vertical_v, IntakeAction::EJECT,
                      -volts_.eject_top_v);
    case IntakeMode::EJECT_CORAL_BACKWARD:
      return Vertical(volts_.eject_vertical_v, IntakeAction::EJECT,
                      volts_.eject_top_v);
    case IntakeMode::EJECT_CORAL_L1:
      return EjectL1(sensors);
    case IntakeMode::COLLECT_ALGAE:
      return CollectAlgae(sensors);
    case IntakeMode::EJECT_ALGAE_NET:
      return Vertical(0.0, IntakeAction::EJECT, volts_.algae_eject_net_top_v);
    case IntakeMode::EJECT_ALGAE_PROCESSOR:
      return Vertical(0.0, IntakeAction::EJECT,
                      volts_.algae_eject_processor_top_v);
  }
  return {};
}

void IntakeController::Reset() noexcept {
  ResetJam();
  was_skewed_ = false;
  last_mode_ = IntakeMode::OFF;
  algae_armed_ = false;
  has_algae_ = false;
}

void IntakeController::ResetJam() noexcept {
  stalling_ = false;
  unjam_until_ns_ = 0;
}

IntakeOutput IntakeController::CollectStraight(const IntakeSensors& s,
                                               double vertical_v,
                                               double unjam_back_out_v,
                                               std::uint64_t now_ns) {
  if (!s.valid) return {};
  // 2910's published code stops as soon as the rear sensor trips. A Coral lying
  // diagonally trips it too, and lifted like that it jams in the claw when
  // ejected: keep pulling until it is straight.
  if (s.skewed()) {
    was_skewed_ = true;
    skewed_ns_ = now_ns;
  }
  const bool straight =
      !s.skewed() &&
      (!was_skewed_ || now_ns - skewed_ns_ >= ToNs(unjam_.straight_s));
  if (s.back && straight) {
    ResetJam();
    return Vertical(0.0, IntakeAction::HOLD);
  }
  if (now_ns < unjam_until_ns_) {
    // Turned about its middle: pulling on one side alone only drives it harder
    // against what it is wedged on. Keep net inward voltage positive so station
    // unjam turns the Coral in instead of spitting it out onto the floor.
    const double back_out_v = -unjam_back_out_v;
    return unjam_left_
               ? IntakeOutput{volts_.collect_top_v, back_out_v, vertical_v,
                              false, IntakeAction::UNJAM_LEFT}
               : IntakeOutput{volts_.collect_top_v, vertical_v, back_out_v,
                              false, IntakeAction::UNJAM_RIGHT};
  }
  // A Coral lying across the mouth: shift it sideways until one end clears a
  // corner sensor, and the next collect turns it about the other.
  if (s.front_left && s.front_right) {
    stalling_ = false;
    return {volts_.collect_top_v, volts_.index_side_fast_v,
            -volts_.index_side_fast_v, false, IntakeAction::INDEX_RIGHT};
  }

  const double slowest_rps =
      std::min(std::abs(s.left_rotor_rps), std::abs(s.right_rotor_rps));
  const bool stalled = unjam_.enabled && slowest_rps < unjam_.stall_rps &&
                       now_ns - mode_since_ns_ >= ToNs(unjam_.spin_up_s);
  if (!stalled) {
    stalling_ = false;
  } else if (!stalling_) {
    stalling_ = true;
    stall_since_ns_ = now_ns;
  } else if (now_ns - stall_since_ns_ >= ToNs(unjam_.stall_s)) {
    // The corner sensor over the Coral's body names its side; when neither
    // (or a change of mind) does, alternate.
    unjam_left_ = s.front_left != s.front_right ? s.front_left : !unjam_left_;
    unjam_until_ns_ = now_ns + ToNs(unjam_.release_s);
    stalling_ = false;
  }
  return Vertical(vertical_v, IntakeAction::COLLECT, volts_.collect_top_v);
}

IntakeOutput IntakeController::CollectHorizontal(const IntakeSensors& s) const {
  if (!s.valid) return {};
  if (s.horizontal()) {
    return Vertical(0.0, IntakeAction::HOLD, volts_.hold_horizontal_top_v);
  }
  if (s.back) {
    return {volts_.collect_top_v, -volts_.straight_to_horizontal_v,
            volts_.straight_to_horizontal_v, false,
            IntakeAction::STRAIGHT_TO_HORIZONTAL};
  }
  if (s.front_left) {
    return {volts_.collect_top_v, volts_.index_side_v, -volts_.index_side_v,
            false, IntakeAction::INDEX_RIGHT};
  }
  if (s.front_right || s.front) {
    return {volts_.collect_top_v, -volts_.index_side_v, volts_.index_side_v,
            false, IntakeAction::INDEX_LEFT};
  }
  return Vertical(0.0, IntakeAction::COLLECT, volts_.collect_top_v);
}

IntakeOutput IntakeController::HoldStraight(const IntakeSensors& s) const {
  if (s.valid && s.back && !s.front) {
    return Vertical(volts_.index_forward_v, IntakeAction::INDEX_FORWARD,
                    volts_.index_forward_top_v);
  }
  if (s.valid && s.front && !s.back) {
    return Vertical(volts_.index_backward_v, IntakeAction::INDEX_BACKWARD,
                    volts_.index_backward_top_v);
  }
  return Vertical(0.0, IntakeAction::HOLD, 0.0, s.valid && s.back && s.front);
}

IntakeOutput IntakeController::EjectL1(const IntakeSensors& s) const {
  // As 2910's: a transverse Coral over the front sensor leaves on the vertical
  // wheels too; the top roller alone rolls out one the front sensor misses.
  if (!s.straight()) {
    return Vertical(0.0, IntakeAction::EJECT, volts_.eject_l1_horizontal_top_v);
  }
  return Vertical(volts_.eject_l1_vertical_v, IntakeAction::EJECT,
                  volts_.eject_l1_top_v);
}

IntakeOutput IntakeController::CollectAlgae(const IntakeSensors& s) {
  if (has_algae_) {
    has_algae_ = s.top_rotor_rps >= algae_.lost_rps;
    algae_armed_ = !has_algae_;
  } else if (s.top_rotor_rps <= algae_.spinning_rps &&
             s.top_supply_a <= algae_.max_spinning_supply_a) {
    algae_armed_ = true;
  } else if (algae_armed_ && s.top_rotor_rps >= algae_.captured_rps) {
    has_algae_ = true;
  }
  // The rollers keep pulling at the same voltage once the ball is in: their
  // stall torque is what holds it.
  return Vertical(
      0.0, has_algae_ ? IntakeAction::HOLD_ALGAE : IntakeAction::COLLECT_ALGAE,
      volts_.algae_collect_top_v);
}

}  // namespace end_effector
