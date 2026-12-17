#pragma once

#include <string>
#include <string_view>

#include "coral_intake/coral_intake_generated.h"
#include "elevator/elevator_generated.h"
#include "end_effector/end_effector_generated.h"
#include "superstructure/superstructure_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "wrist/wrist_generated.h"

namespace superstructure {

struct PoseSetpoint {
  double elevator_height_m{0.0};
  double wrist_angle_rad{0.0};
  double intake_angle_rad{0.0};
};

// Coordinated kinematics, funnel-handoff sequencing, and collision-avoidance
// state machine for elevator, wrist, end_effector, and coral_intake
// (REQ-SAFE-50, REQ-RT-06).
class Superstructure {
 public:
  explicit Superstructure(talos::Node& node);

  void update();

 private:
  static PoseSetpoint ReadPose(const talos::Node& node, std::string_view key,
                               PoseSetpoint fallback);
  static double ReadFinite(const talos::Node& node, std::string_view key,
                           double fallback);
  static double ReadPositive(const talos::Node& node, std::string_view key,
                             double fallback);
  static double ReadNonNegative(const talos::Node& node, std::string_view key,
                                double fallback);

  const PoseSetpoint& PoseForGoal(SuperstructureGoal goal) const noexcept;
  void ReleaseAllLanes() noexcept;

  talos::Node& node_;
  std::string target_source_;
  talos::Target<SuperstructureTarget> target_;
  talos::Subscription<elevator::ElevatorState> elevator_;
  talos::Subscription<wrist::WristState> wrist_;
  talos::Subscription<end_effector::EndEffectorState> end_effector_;
  talos::Subscription<coral_intake::CoralIntakeState> coral_intake_;
  talos::TargetLane<elevator::ElevatorTarget> elevator_lane_;
  talos::TargetLane<wrist::WristTarget> wrist_lane_;
  talos::TargetLane<end_effector::EndEffectorTarget> end_effector_lane_;
  talos::TargetLane<coral_intake::CoralIntakeTarget> coral_intake_lane_;
  talos::Publisher<SuperstructureState> state_;

  double safe_transit_elevator_m_{0.0};
  double safe_wrist_min_rad_{0.0};
  double safe_wrist_max_rad_{0.0};
  double wrist_intake_clearance_rad_{0.0};
  double intake_retract_guard_angle_rad_{0.0};
  double intake_deployed_roller_threshold_rad_{0.0};
  double transit_elevator_tolerance_m_{0.0};
  double transit_wrist_tolerance_rad_{0.0};
  double pose_match_elevator_tolerance_m_{0.0};
  double pose_match_wrist_tolerance_rad_{0.0};
  double pose_match_intake_tolerance_rad_{0.0};

  double coral_intake_velocity_rps_{0.0};
  double coral_eject_velocity_rps_{0.0};
  double coral_hold_velocity_rps_{0.0};
  double algae_intake_velocity_rps_{0.0};
  double algae_eject_velocity_rps_{0.0};
  double algae_hold_velocity_rps_{0.0};
  double intake_roller_velocity_rps_{0.0};
  double funnel_roller_velocity_rps_{0.0};
  double handoff_funnel_velocity_rps_{0.0};
  double handoff_coral_velocity_rps_{0.0};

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
  PoseSetpoint handoff_pose_{};
};

}  // namespace superstructure
