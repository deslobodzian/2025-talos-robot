#pragma once

#include <cstdint>

#include "end_effector/end_effector_generated.h"

namespace end_effector {

// Roller voltages. The published Team 2910 2025 constants
// (github.com/FRCTeam2910/2025CompetitionRobot-Public, IntakeSubsystem),
// except `unjam_*`, which are this repository's.
struct IntakeVoltages {
  double collect_vertical_v{12.0};
  double collect_station_vertical_v{5.0};
  double collect_top_v{12.0};
  double hold_horizontal_top_v{5.0};
  double index_forward_v{-1.0};
  double index_backward_v{1.5};
  // Surface-speed-matched top-roller voltages during Coral indexing:
  // (v_side / v_top) = ((125.5 / 9.523810) * 0.0508) /
  //                    ((100.0 / 7.111111) * 0.0254) ~= 1.874.
  double index_forward_top_v{-1.87};
  double index_backward_top_v{2.81};
  double index_side_v{5.0};
  double index_side_fast_v{10.0};
  double straight_to_horizontal_v{12.0};
  double eject_vertical_v{12.0};
  double eject_top_v{12.0};
  double eject_l1_vertical_v{-2.5};
  double eject_l1_top_v{-1.0};
  double eject_l1_horizontal_top_v{-5.0};
  double algae_collect_top_v{-12.0};
  double algae_eject_net_top_v{12.0};
  double algae_eject_processor_top_v{1.0};
};

// Algae detection by top-roller stall, in rotor rot/s (2910's thresholds): the
// free-spinning rollers first pass `spinning`, then slow past `captured` as the
// ball wedges between them; the ball is lost once they spin past `lost`.
struct AlgaeDetection {
  double spinning_rps{-80.0};
  double captured_rps{-20.0};
  double lost_rps{-70.0};
  double max_spinning_supply_a{9.0};
};

// Coral arriving at 30..75 degrees can wedge: its end face on one vertical
// wheel, its side on the other, both stalled with equal and opposite pull, so
// no symmetric voltage frees it. Once either wheel stays below `stall_rps`
// (rotor) for `stall_s`, the wheel on the Coral body's side backs out
// for `release_s` while the other pulls the end face through. 2910's published
// code breaks the symmetry only when both front corner sensors trip.
struct UnjamParams {
  bool enabled{true};
  double stall_rps{30.0};
  double stall_s{0.08};
  double release_s{0.20};
  // Free-running wheels reach stall_rps well within this after a start.
  double spin_up_s{0.20};
  // A Coral that lay diagonally counts as seated once it has read straight for
  // this long: turning, it clears its corner sensor before it is.
  double straight_s{0.06};
};

struct IntakeSensors {
  bool back{false};
  bool front{false};
  bool front_left{false};
  bool front_right{false};
  // False when any of the four is not a current reading.
  bool valid{false};
  // Rotor rot/s, positive drawing Coral in.
  double top_rotor_rps{0.0};
  double left_rotor_rps{0.0};
  double right_rotor_rps{0.0};
  double top_supply_a{0.0};

  bool straight() const noexcept { return front || back; }
  // Lying diagonally: a straight Coral is too narrow to reach a corner sensor,
  // and one lying across trips both.
  bool skewed() const noexcept { return back && front_left != front_right; }
  bool horizontal() const noexcept {
    return front && front_left && front_right;
  }
};

// Volts, positive drawing Coral in. When `hold_vertical` is true, the vertical
// wheels actively hold their latched shaft angle instead of passively braking
// at 0 V (`left_v` and `right_v` are 0).
struct IntakeOutput {
  double top_v{0.0};
  double left_v{0.0};
  double right_v{0.0};
  bool hold_vertical{false};
  IntakeAction action{IntakeAction::NEUTRAL};
};

// Team 2910 Spectre's intake control law: which way each of the three roller
// motors turns, from the four CANranges and the rollers' own speed. Holds no
// device handles, so node, physics test and training harness run the same law.
class IntakeController {
 public:
  IntakeController() = default;
  IntakeController(const IntakeVoltages& volts, const AlgaeDetection& algae,
                   const UnjamParams& unjam)
      : volts_{volts}, algae_{algae}, unjam_{unjam} {}

  // One control tick at `now_ns` (monotonic). A Coral mode that steers by the
  // CANranges is neutral while they are not valid; ejecting still works.
  IntakeOutput Update(IntakeMode mode, const IntakeSensors& sensors,
                      std::uint64_t now_ns);
  // Forgets the jam timer and the Algae latch: call when the rollers are
  // neutral for a reason Update does not see.
  void Reset() noexcept;

  bool has_algae() const noexcept { return has_algae_; }

 private:
  IntakeOutput CollectStraight(const IntakeSensors& s, double vertical_v,
                               double unjam_back_out_v, std::uint64_t now_ns);
  IntakeOutput CollectHorizontal(const IntakeSensors& s) const;
  IntakeOutput HoldStraight(const IntakeSensors& s) const;
  IntakeOutput EjectL1(const IntakeSensors& s) const;
  IntakeOutput CollectAlgae(const IntakeSensors& s);
  void ResetJam() noexcept;

  IntakeVoltages volts_{};
  AlgaeDetection algae_{};
  UnjamParams unjam_{};

  IntakeMode last_mode_{IntakeMode::OFF};
  std::uint64_t mode_since_ns_{0};
  std::uint64_t stall_since_ns_{0};
  std::uint64_t unjam_until_ns_{0};
  std::uint64_t skewed_ns_{0};
  bool was_skewed_{false};
  bool stalling_{false};
  bool unjam_left_{false};
  bool algae_armed_{false};
  bool has_algae_{false};
};

}  // namespace end_effector
