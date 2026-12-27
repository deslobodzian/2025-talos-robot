#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "end_effector/end_effector_generated.h"
#include "extension/extension_generated.h"
#include "shoulder/shoulder_generated.h"
#include "superstructure/balance.h"
#include "superstructure/superstructure_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "wrist/wrist_generated.h"

namespace superstructure {

struct PoseSetpoint {
  double shoulder_angle_rad{0.0};
  double extension_length_m{0.0};
  double wrist_angle_rad{0.0};
};

// Team 2910 Spectre 3-DOF coordinated arm + extension interlock state machine
// for shoulder, extension, wrist, and end_effector (REQ-SAFE-50, REQ-RT-06).
class Superstructure {
 public:
  explicit Superstructure(talos::Node& node);

  void update();

 private:
  static PoseSetpoint ReadPose(const talos::Node& node, std::string_view key,
                               PoseSetpoint fallback);
  static Balance ReadBalance(const talos::Node& node);
  static double ReadFinite(const talos::Node& node, std::string_view key,
                           double fallback);
  static double ReadPositive(const talos::Node& node, std::string_view key,
                             double fallback);
  static double ReadNonNegative(const talos::Node& node, std::string_view key,
                                double fallback);

  const PoseSetpoint& PoseForGoal(SuperstructureGoal goal) const noexcept;
  // The goal's pose, or the hold pose when a piece is already in the claw and
  // the goal is to fetch one or to stow.
  const PoseSetpoint& PoseWithPiece(SuperstructureGoal goal,
                                    ManipulatorCmd coral_cmd, bool has_coral,
                                    bool has_coral_horizontal,
                                    bool has_algae) const noexcept;
  end_effector::IntakeMode ModeFor(SuperstructureGoal goal,
                                   ManipulatorCmd coral_cmd,
                                   ManipulatorCmd algae_cmd, bool has_algae,
                                   bool arm_arrived) noexcept;
  bool UpdateBeamDebounce(
      bool raw, std::uint64_t now_ns,
      std::optional<std::uint64_t>& since_ns) const noexcept;
  void ReleaseAllLanes() noexcept;

  talos::Node& node_;
  std::string target_source_;
  talos::Target<SuperstructureTarget> target_;
  talos::Subscription<shoulder::ShoulderState> shoulder_;
  talos::Subscription<extension::ExtensionState> extension_;
  talos::Subscription<wrist::WristState> wrist_;
  talos::Subscription<end_effector::EndEffectorState> end_effector_;
  talos::TargetLane<shoulder::ShoulderTarget> shoulder_lane_;
  talos::TargetLane<extension::ExtensionTarget> extension_lane_;
  talos::TargetLane<wrist::WristTarget> wrist_lane_;
  talos::TargetLane<end_effector::EndEffectorTarget> end_effector_lane_;
  talos::Publisher<SuperstructureState> state_;

  double shoulder_retract_threshold_rad_{0.0};
  double safe_retract_extension_m_{0.0};
  double max_slew_extension_m_{0.0};
  double safe_slew_wrist_min_rad_{0.0};
  double safe_slew_wrist_max_rad_{0.0};
  double transit_extension_tolerance_m_{0.0};
  double pose_match_shoulder_tolerance_rad_{0.0};
  double pose_match_extension_tolerance_m_{0.0};
  double pose_match_wrist_tolerance_rad_{0.0};

  double branch_clear_min_extension_m_{0.0};
  double branch_clear_min_retract_m_{0.0};
  double branch_clear_front_rad_{0.0};
  double branch_clear_back_rad_{0.0};
  double branch_clear_tolerance_rad_{0.0};
  double algae_wrist_follow_rad_{0.0};
  double max_collect_extension_m_{0.0};
  Balance balance_{};

  std::uint64_t piece_debounce_ns_{0};
  std::optional<std::uint64_t> coral_beam_since_ns_{};
  std::optional<std::uint64_t> algae_beam_since_ns_{};
  // A Coral counts as held once seated, and until every CANrange loses it.
  bool coral_seated_{false};
  // The goal the arm has reached since it was set.
  std::optional<SuperstructureGoal> arrived_goal_{};
  // Which piece the present EJECT is for, so that losing sight of it partway
  // out does not turn the rollers to the other piece's direction.
  bool ejecting_{false};
  bool ejecting_algae_{false};
  // Shoulder angle kept while the extension retracts.
  std::optional<double> shoulder_hold_rad_{};
  std::optional<double> algae_wrist_hold_rad_{};
  // Slew-limited acceleration ceiling published on `/superstructure/state`.
  std::optional<double> smoothed_stable_accel_mps2_{};
  std::optional<std::uint64_t> last_balance_time_ns_{};

  PoseSetpoint stow_pose_{};
  PoseSetpoint coral_ground_intake_pose_{};
  PoseSetpoint coral_station_pose_{};
  PoseSetpoint coral_l1_pose_{};
  PoseSetpoint coral_l2_pose_{};
  PoseSetpoint coral_l3_pose_{};
  PoseSetpoint coral_l4_pose_{};
  PoseSetpoint algae_ground_pose_{};
  PoseSetpoint algae_reef_l2_pose_{};
  PoseSetpoint algae_reef_l3_pose_{};
  PoseSetpoint algae_processor_pose_{};
  PoseSetpoint algae_barge_pose_{};
  PoseSetpoint coral_ground_horizontal_pose_{};
  PoseSetpoint mark_punch_pose_{};
  PoseSetpoint hold_coral_pose_{};
  PoseSetpoint hold_algae_pose_{};
};

}  // namespace superstructure
