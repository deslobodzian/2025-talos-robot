#include "superstructure/superstructure.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

#include "coral_intake/topics.h"
#include "elevator/topics.h"
#include "end_effector/topics.h"
#include "superstructure/topics.h"
#include "wrist/topics.h"

namespace superstructure {
namespace {

constexpr std::string_view kDefaultTargetSource = "super";
constexpr std::size_t kMaxTargetSourceBytes = 10;

constexpr double kDefaultSafeTransitElevatorM = 0.42;
constexpr double kDefaultSafeWristMinRad = 0.20;
constexpr double kDefaultSafeWristMaxRad = 1.85;
constexpr double kDefaultWristIntakeClearanceRad = 0.50;
constexpr double kDefaultIntakeRetractGuardAngleRad = 0.15;
constexpr double kDefaultIntakeDeployedRollerThresholdRad = 0.80;
constexpr double kDefaultTransitElevatorToleranceM = 0.04;
constexpr double kDefaultTransitWristToleranceRad = 0.03;
constexpr double kDefaultPoseMatchElevatorToleranceM = 0.02;
constexpr double kDefaultPoseMatchWristToleranceRad = 0.03;
constexpr double kDefaultPoseMatchIntakeToleranceRad = 0.03;

constexpr double kDefaultCoralIntakeVelocityRps = 12.0;
constexpr double kDefaultCoralEjectVelocityRps = -16.0;
constexpr double kDefaultCoralHoldVelocityRps = 0.0;
constexpr double kDefaultAlgaeIntakeVelocityRps = 14.0;
constexpr double kDefaultAlgaeEjectVelocityRps = -20.0;
constexpr double kDefaultAlgaeHoldVelocityRps = 0.0;
constexpr double kDefaultIntakeRollerVelocityRps = 24.0;
constexpr double kDefaultFunnelRollerVelocityRps = 12.0;
constexpr double kDefaultHandoffFunnelVelocityRps = 12.0;
constexpr double kDefaultHandoffCoralVelocityRps = 12.0;

constexpr PoseSetpoint kDefaultStowPose{0.05, 1.35, 0.0};
constexpr PoseSetpoint kDefaultCoralGroundIntakePose{0.05, 1.35, 1.35};
constexpr PoseSetpoint kDefaultCoralStationPose{0.38, 0.45, 0.0};
constexpr PoseSetpoint kDefaultCoralL1Pose{0.28, 0.60, 0.0};
constexpr PoseSetpoint kDefaultCoralL2Pose{0.48, 0.85, 0.0};
constexpr PoseSetpoint kDefaultCoralL3Pose{0.85, 0.85, 0.0};
constexpr PoseSetpoint kDefaultCoralL4Pose{1.45, 1.15, 0.0};
constexpr PoseSetpoint kDefaultAlgaeGroundPose{0.05, -0.25, 0.0};
constexpr PoseSetpoint kDefaultAlgaeReefL2Pose{0.52, 0.30, 0.0};
constexpr PoseSetpoint kDefaultAlgaeReefL3Pose{0.92, 0.30, 0.0};
constexpr PoseSetpoint kDefaultAlgaeProcessorPose{0.12, 0.15, 0.0};
constexpr PoseSetpoint kDefaultAlgaeBargePose{1.52, 1.65, 0.0};
constexpr PoseSetpoint kDefaultHandoffPose{0.18, -0.15, 0.0};

std::string ReadTargetSource(const talos::Node& node) {
  const std::string source = node.param<std::string>(
      "target_source", std::string{kDefaultTargetSource});
  if (source.empty() || source.size() > kMaxTargetSourceBytes) {
    throw std::invalid_argument(
        std::string{node.name()} +
        ": parameter 'target_source' must be 1..10 characters");
  }
  return source;
}

SuperstructureGoal NormalizeGoal(SuperstructureGoal goal) noexcept {
  switch (goal) {
    case SuperstructureGoal::STOW:
    case SuperstructureGoal::CORAL_GROUND_INTAKE:
    case SuperstructureGoal::CORAL_STATION:
    case SuperstructureGoal::CORAL_L1:
    case SuperstructureGoal::CORAL_L2:
    case SuperstructureGoal::CORAL_L3:
    case SuperstructureGoal::CORAL_L4:
    case SuperstructureGoal::ALGAE_GROUND:
    case SuperstructureGoal::ALGAE_REEF_L2:
    case SuperstructureGoal::ALGAE_REEF_L3:
    case SuperstructureGoal::ALGAE_PROCESSOR:
    case SuperstructureGoal::ALGAE_BARGE:
      return goal;
  }
  return SuperstructureGoal::STOW;
}

ManipulatorCmd NormalizeCmd(ManipulatorCmd cmd) noexcept {
  switch (cmd) {
    case ManipulatorCmd::IDLE:
    case ManipulatorCmd::INTAKE:
    case ManipulatorCmd::EJECT:
      return cmd;
  }
  return ManipulatorCmd::IDLE;
}

bool IsAlgaeGoal(SuperstructureGoal goal) noexcept {
  switch (goal) {
    case SuperstructureGoal::ALGAE_GROUND:
    case SuperstructureGoal::ALGAE_REEF_L2:
    case SuperstructureGoal::ALGAE_REEF_L3:
    case SuperstructureGoal::ALGAE_PROCESSOR:
    case SuperstructureGoal::ALGAE_BARGE:
      return true;
    case SuperstructureGoal::STOW:
    case SuperstructureGoal::CORAL_GROUND_INTAKE:
    case SuperstructureGoal::CORAL_STATION:
    case SuperstructureGoal::CORAL_L1:
    case SuperstructureGoal::CORAL_L2:
    case SuperstructureGoal::CORAL_L3:
    case SuperstructureGoal::CORAL_L4:
      return false;
  }
  return false;
}

bool ElevatorFinite(const elevator::ElevatorState& s) noexcept {
  return std::isfinite(s.height_m()) && std::isfinite(s.target_height_m()) &&
         std::isfinite(s.velocity_mps());
}

bool WristFinite(const wrist::WristState& s) noexcept {
  return std::isfinite(s.angle_rad()) && std::isfinite(s.target_angle_rad());
}

bool EndEffectorFinite(const end_effector::EndEffectorState& s) noexcept {
  return std::isfinite(s.coral_velocity_rps()) &&
         std::isfinite(s.algae_velocity_rps());
}

bool IntakeFinite(const coral_intake::CoralIntakeState& s) noexcept {
  return std::isfinite(s.angle_rad()) && std::isfinite(s.target_angle_rad()) &&
         std::isfinite(s.roller_velocity_rps()) &&
         std::isfinite(s.funnel_velocity_rps());
}

}  // namespace

Superstructure::Superstructure(talos::Node& node)
    : node_{node},
      target_source_{ReadTargetSource(node)},
      target_{node},
      elevator_{
          node.subscribe<elevator::ElevatorState>(elevator::topics::kState)},
      wrist_{node.subscribe<wrist::WristState>(wrist::topics::kState)},
      end_effector_{node.subscribe<end_effector::EndEffectorState>(
          end_effector::topics::kState)},
      coral_intake_{node.subscribe<coral_intake::CoralIntakeState>(
          coral_intake::topics::kState)},
      elevator_lane_{node, "elevator", target_source_},
      wrist_lane_{node, "wrist", target_source_},
      end_effector_lane_{node, "end_effector", target_source_},
      coral_intake_lane_{node, "coral_intake", target_source_},
      state_{node.publish<SuperstructureState>(topics::kState)},
      safe_transit_elevator_m_{ReadNonNegative(node, "safe_transit_elevator_m",
                                               kDefaultSafeTransitElevatorM)},
      safe_wrist_min_rad_{
          ReadFinite(node, "safe_wrist_min_rad", kDefaultSafeWristMinRad)},
      safe_wrist_max_rad_{
          ReadFinite(node, "safe_wrist_max_rad", kDefaultSafeWristMaxRad)},
      wrist_intake_clearance_rad_{ReadFinite(node, "wrist_intake_clearance_rad",
                                             kDefaultWristIntakeClearanceRad)},
      intake_retract_guard_angle_rad_{
          ReadNonNegative(node, "intake_retract_guard_angle_rad",
                          kDefaultIntakeRetractGuardAngleRad)},
      intake_deployed_roller_threshold_rad_{
          ReadNonNegative(node, "intake_deployed_roller_threshold_rad",
                          kDefaultIntakeDeployedRollerThresholdRad)},
      transit_elevator_tolerance_m_{
          ReadPositive(node, "transit_elevator_tolerance_m",
                       kDefaultTransitElevatorToleranceM)},
      transit_wrist_tolerance_rad_{
          ReadNonNegative(node, "transit_wrist_tolerance_rad",
                          kDefaultTransitWristToleranceRad)},
      pose_match_elevator_tolerance_m_{
          ReadPositive(node, "pose_match_elevator_tolerance_m",
                       kDefaultPoseMatchElevatorToleranceM)},
      pose_match_wrist_tolerance_rad_{
          ReadPositive(node, "pose_match_wrist_tolerance_rad",
                       kDefaultPoseMatchWristToleranceRad)},
      pose_match_intake_tolerance_rad_{
          ReadPositive(node, "pose_match_intake_tolerance_rad",
                       kDefaultPoseMatchIntakeToleranceRad)},
      coral_intake_velocity_rps_{ReadFinite(node, "coral_intake_velocity_rps",
                                            kDefaultCoralIntakeVelocityRps)},
      coral_eject_velocity_rps_{ReadFinite(node, "coral_eject_velocity_rps",
                                           kDefaultCoralEjectVelocityRps)},
      coral_hold_velocity_rps_{ReadFinite(node, "coral_hold_velocity_rps",
                                          kDefaultCoralHoldVelocityRps)},
      algae_intake_velocity_rps_{ReadFinite(node, "algae_intake_velocity_rps",
                                            kDefaultAlgaeIntakeVelocityRps)},
      algae_eject_velocity_rps_{ReadFinite(node, "algae_eject_velocity_rps",
                                           kDefaultAlgaeEjectVelocityRps)},
      algae_hold_velocity_rps_{ReadFinite(node, "algae_hold_velocity_rps",
                                          kDefaultAlgaeHoldVelocityRps)},
      intake_roller_velocity_rps_{ReadFinite(node, "intake_roller_velocity_rps",
                                             kDefaultIntakeRollerVelocityRps)},
      funnel_roller_velocity_rps_{ReadFinite(node, "funnel_roller_velocity_rps",
                                             kDefaultFunnelRollerVelocityRps)},
      handoff_funnel_velocity_rps_{
          ReadFinite(node, "handoff_funnel_velocity_rps",
                     kDefaultHandoffFunnelVelocityRps)},
      handoff_coral_velocity_rps_{ReadFinite(node, "handoff_coral_velocity_rps",
                                             kDefaultHandoffCoralVelocityRps)},
      stow_pose_{ReadPose(node, "poses.stow", kDefaultStowPose)},
      coral_ground_intake_pose_{ReadPose(node, "poses.coral_ground_intake",
                                         kDefaultCoralGroundIntakePose)},
      coral_station_pose_{
          ReadPose(node, "poses.coral_station", kDefaultCoralStationPose)},
      coral_l1_pose_{ReadPose(node, "poses.coral_l1", kDefaultCoralL1Pose)},
      coral_l2_pose_{ReadPose(node, "poses.coral_l2", kDefaultCoralL2Pose)},
      coral_l3_pose_{ReadPose(node, "poses.coral_l3", kDefaultCoralL3Pose)},
      coral_l4_pose_{ReadPose(node, "poses.coral_l4", kDefaultCoralL4Pose)},
      algae_ground_pose_{
          ReadPose(node, "poses.algae_ground", kDefaultAlgaeGroundPose)},
      algae_reef_l2_pose_{
          ReadPose(node, "poses.algae_reef_l2", kDefaultAlgaeReefL2Pose)},
      algae_reef_l3_pose_{
          ReadPose(node, "poses.algae_reef_l3", kDefaultAlgaeReefL3Pose)},
      algae_processor_pose_{
          ReadPose(node, "poses.algae_processor", kDefaultAlgaeProcessorPose)},
      algae_barge_pose_{
          ReadPose(node, "poses.algae_barge", kDefaultAlgaeBargePose)},
      handoff_pose_{ReadPose(node, "poses.handoff", kDefaultHandoffPose)} {
  if (safe_wrist_max_rad_ < safe_wrist_min_rad_) {
    throw std::invalid_argument(
        std::string{node.name()} +
        ": safe_wrist_max_rad must be >= safe_wrist_min_rad");
  }
  if (wrist_intake_clearance_rad_ > safe_wrist_max_rad_) {
    throw std::invalid_argument(
        std::string{node.name()} +
        ": wrist_intake_clearance_rad must be <= safe_wrist_max_rad");
  }
  // Attach HardwareLink during construction so update() never allocates.
  static_cast<void>(talos::robot_enabled(node_));
}

void Superstructure::update() {
  const std::uint64_t now_ns = static_cast<std::uint64_t>(node_.now().nanos());
  const SuperstructureTarget* target = target_.get();
  const SuperstructureGoal goal = target != nullptr
                                      ? NormalizeGoal(target->goal())
                                      : SuperstructureGoal::STOW;
  const ManipulatorCmd coral_cmd = target != nullptr
                                       ? NormalizeCmd(target->coral_cmd())
                                       : ManipulatorCmd::IDLE;
  const ManipulatorCmd algae_cmd = target != nullptr
                                       ? NormalizeCmd(target->algae_cmd())
                                       : ManipulatorCmd::IDLE;

  const bool elev_fresh = elevator_.fresh();
  const bool wrist_fresh = wrist_.fresh();
  const bool ee_fresh = end_effector_.fresh();
  const bool intake_fresh = coral_intake_.fresh();

  const bool has_coral = ee_fresh && end_effector_->coral_beam_valid() &&
                         end_effector_->has_coral();
  const bool has_algae = ee_fresh && end_effector_->algae_beam_valid() &&
                         end_effector_->has_algae();
  const bool has_funnel_coral = intake_fresh &&
                                coral_intake_->funnel_beam_valid() &&
                                coral_intake_->has_funnel_coral();

  const bool subsystems_healthy =
      talos::robot_enabled(node_) && elev_fresh && wrist_fresh && ee_fresh &&
      intake_fresh && elevator_->motor_connected() &&
      wrist_->motor_connected() && end_effector_->motor_connected() &&
      coral_intake_->motor_connected() && ElevatorFinite(*elevator_) &&
      WristFinite(*wrist_) && EndEffectorFinite(*end_effector_) &&
      IntakeFinite(*coral_intake_);

  if (!subsystems_healthy) {
    ReleaseAllLanes();
    state_.send(SuperstructureState{
        now_ns,
        goal,
        SuperstructureGoal::STOW,
        false,
        has_coral,
        has_algae,
        has_funnel_coral,
        false,
        false,
    });
    return;
  }

  const bool handoff_active =
      end_effector_->coral_beam_valid() && coral_intake_->funnel_beam_valid() &&
      has_funnel_coral && !has_coral && coral_cmd != ManipulatorCmd::EJECT &&
      algae_cmd != ManipulatorCmd::EJECT && !IsAlgaeGoal(goal) &&
      algae_cmd != ManipulatorCmd::INTAKE;

  const PoseSetpoint& desired =
      handoff_active ? handoff_pose_ : PoseForGoal(goal);
  double cmd_elev_m = desired.elevator_height_m;
  double cmd_wrist_rad = desired.wrist_angle_rad;
  double cmd_intake_rad = desired.intake_angle_rad;

  // Guard 1: Keep wrist above wrist_intake_clearance_rad_ throughout any
  // coral_intake retraction or frame-crossing deploy, holding the intake until
  // wrist clears the frame without chattering once wrist enters clearance.
  const double intake_rad = coral_intake_->angle_rad();
  const double wrist_rad = wrist_->angle_rad();
  const double elev_m = elevator_->height_m();

  const bool intake_retracting =
      intake_rad > intake_retract_guard_angle_rad_ &&
      (desired.intake_angle_rad <= intake_retract_guard_angle_rad_ ||
       desired.intake_angle_rad <
           intake_rad - pose_match_intake_tolerance_rad_);
  const bool intake_deploying =
      desired.intake_angle_rad > intake_retract_guard_angle_rad_ &&
      intake_rad <=
          intake_retract_guard_angle_rad_ + pose_match_intake_tolerance_rad_;
  const bool wrist_clears_intake =
      wrist_rad >= wrist_intake_clearance_rad_ - transit_wrist_tolerance_rad_;
  bool intake_held_for_wrist = false;
  if (intake_retracting) {
    cmd_wrist_rad = std::max(cmd_wrist_rad, wrist_intake_clearance_rad_);
    if (!wrist_clears_intake) {
      intake_held_for_wrist = true;
      cmd_intake_rad = std::max(desired.intake_angle_rad, intake_rad);
    }
  } else if (intake_deploying) {
    cmd_wrist_rad = std::max(cmd_wrist_rad, wrist_intake_clearance_rad_);
    if (!wrist_clears_intake) {
      intake_held_for_wrist = true;
      cmd_intake_rad = std::min(desired.intake_angle_rad, intake_rad);
    }
  }

  // Guard 2: Clamp wrist within safe transit bounds before moving elevator
  // across or below safe_transit_elevator_m_.
  const double elev_delta_m = std::abs(cmd_elev_m - elev_m);
  const bool descending_across_zone = elev_m >= safe_transit_elevator_m_ &&
                                      cmd_elev_m < safe_transit_elevator_m_;
  const bool moving_through_interference =
      elev_delta_m > transit_elevator_tolerance_m_ &&
      std::min(elev_m, cmd_elev_m) < safe_transit_elevator_m_;
  const bool transit_needed =
      descending_across_zone || moving_through_interference;
  const bool wrist_in_safe_range =
      wrist_rad >= safe_wrist_min_rad_ - transit_wrist_tolerance_rad_ &&
      wrist_rad <= safe_wrist_max_rad_ + transit_wrist_tolerance_rad_;
  bool elevator_held_for_wrist = false;
  if (transit_needed) {
    cmd_wrist_rad =
        std::clamp(cmd_wrist_rad, safe_wrist_min_rad_, safe_wrist_max_rad_);
    if (!wrist_in_safe_range) {
      elevator_held_for_wrist = true;
      if (descending_across_zone) {
        cmd_elev_m = std::max(cmd_elev_m, safe_transit_elevator_m_);
      } else {
        cmd_elev_m = elev_m;
      }
    }
  }

  const bool transit_safe = !elevator_held_for_wrist && !intake_held_for_wrist;

  // Roller commands: funnel handoff waits until both elevator and wrist are
  // actively at the HANDOFF pose before spinning funnel + coral inward.
  double coral_rps = 0.0;
  double algae_rps = 0.0;
  double intake_roller_rps = 0.0;
  double funnel_roller_rps = 0.0;

  if (handoff_active) {
    const bool elev_at_handoff = elevator_->enabled() && elevator_->at_goal() &&
                                 std::abs(elevator_->target_height_m() -
                                          handoff_pose_.elevator_height_m) <=
                                     pose_match_elevator_tolerance_m_;
    const bool wrist_at_handoff =
        wrist_->enabled() && wrist_->at_goal() &&
        std::abs(wrist_->target_angle_rad() - handoff_pose_.wrist_angle_rad) <=
            pose_match_wrist_tolerance_rad_;
    if (elev_at_handoff && wrist_at_handoff && transit_safe) {
      funnel_roller_rps = handoff_funnel_velocity_rps_;
      coral_rps = handoff_coral_velocity_rps_;
    }
  } else {
    switch (coral_cmd) {
      case ManipulatorCmd::EJECT:
        coral_rps = coral_eject_velocity_rps_;
        intake_roller_rps = -intake_roller_velocity_rps_;
        funnel_roller_rps = -funnel_roller_velocity_rps_;
        break;
      case ManipulatorCmd::INTAKE:
        coral_rps = (end_effector_->coral_beam_valid() && has_coral)
                        ? coral_hold_velocity_rps_
                        : coral_intake_velocity_rps_;
        break;
      case ManipulatorCmd::IDLE:
        coral_rps = (end_effector_->coral_beam_valid() && has_coral)
                        ? coral_hold_velocity_rps_
                        : 0.0;
        break;
    }
    // Hold funnel_roller stopped while ground-intaking so ManipulatorRules
    // keeps captured Coral seated in funnel_slot_0 until HANDOFF pose is
    // reached (prevents premature ejection into a stowed wrist).
    if (coral_cmd != ManipulatorCmd::EJECT &&
        goal == SuperstructureGoal::CORAL_GROUND_INTAKE &&
        intake_rad >= intake_deployed_roller_threshold_rad_ &&
        !(coral_intake_->funnel_beam_valid() && has_funnel_coral)) {
      intake_roller_rps = intake_roller_velocity_rps_;
    }
  }

  switch (algae_cmd) {
    case ManipulatorCmd::EJECT:
      algae_rps = algae_eject_velocity_rps_;
      break;
    case ManipulatorCmd::INTAKE:
      algae_rps = (end_effector_->algae_beam_valid() && has_algae)
                      ? algae_hold_velocity_rps_
                      : algae_intake_velocity_rps_;
      break;
    case ManipulatorCmd::IDLE:
      algae_rps = (end_effector_->algae_beam_valid() && has_algae)
                      ? algae_hold_velocity_rps_
                      : 0.0;
      break;
  }

  elevator_lane_.send(elevator::ElevatorTarget{cmd_elev_m});
  wrist_lane_.send(wrist::WristTarget{cmd_wrist_rad});
  end_effector_lane_.send(
      end_effector::EndEffectorTarget{coral_rps, algae_rps});
  coral_intake_lane_.send(coral_intake::CoralIntakeTarget{
      cmd_intake_rad, intake_roller_rps, funnel_roller_rps});

  const bool at_goal =
      !handoff_active && transit_safe && elevator_->enabled() &&
      elevator_->at_goal() &&
      std::abs(elevator_->target_height_m() - desired.elevator_height_m) <=
          pose_match_elevator_tolerance_m_ &&
      wrist_->enabled() && wrist_->at_goal() &&
      std::abs(wrist_->target_angle_rad() - desired.wrist_angle_rad) <=
          pose_match_wrist_tolerance_rad_ &&
      coral_intake_->enabled() && coral_intake_->at_goal() &&
      std::abs(coral_intake_->target_angle_rad() - desired.intake_angle_rad) <=
          pose_match_intake_tolerance_rad_;
  const SuperstructureGoal achieved_goal =
      at_goal ? goal : SuperstructureGoal::STOW;

  state_.send(SuperstructureState{
      now_ns,
      goal,
      achieved_goal,
      at_goal,
      has_coral,
      has_algae,
      has_funnel_coral,
      transit_safe,
      true,
  });
}

void Superstructure::ReleaseAllLanes() noexcept {
  elevator_lane_.release();
  wrist_lane_.release();
  end_effector_lane_.release();
  coral_intake_lane_.release();
}

const PoseSetpoint& Superstructure::PoseForGoal(
    SuperstructureGoal goal) const noexcept {
  switch (goal) {
    case SuperstructureGoal::STOW:
      return stow_pose_;
    case SuperstructureGoal::CORAL_GROUND_INTAKE:
      return coral_ground_intake_pose_;
    case SuperstructureGoal::CORAL_STATION:
      return coral_station_pose_;
    case SuperstructureGoal::CORAL_L1:
      return coral_l1_pose_;
    case SuperstructureGoal::CORAL_L2:
      return coral_l2_pose_;
    case SuperstructureGoal::CORAL_L3:
      return coral_l3_pose_;
    case SuperstructureGoal::CORAL_L4:
      return coral_l4_pose_;
    case SuperstructureGoal::ALGAE_GROUND:
      return algae_ground_pose_;
    case SuperstructureGoal::ALGAE_REEF_L2:
      return algae_reef_l2_pose_;
    case SuperstructureGoal::ALGAE_REEF_L3:
      return algae_reef_l3_pose_;
    case SuperstructureGoal::ALGAE_PROCESSOR:
      return algae_processor_pose_;
    case SuperstructureGoal::ALGAE_BARGE:
      return algae_barge_pose_;
  }
  return stow_pose_;
}

PoseSetpoint Superstructure::ReadPose(const talos::Node& node,
                                      std::string_view key,
                                      PoseSetpoint fallback) {
  const std::string base{key};
  return PoseSetpoint{
      ReadFinite(node, base + ".elevator_height_m", fallback.elevator_height_m),
      ReadFinite(node, base + ".wrist_angle_rad", fallback.wrist_angle_rad),
      ReadFinite(node, base + ".intake_angle_rad", fallback.intake_angle_rad),
  };
}

double Superstructure::ReadFinite(const talos::Node& node, std::string_view key,
                                  double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value)) {
    throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                std::string{key} + "' must be finite");
  }
  return value;
}

double Superstructure::ReadPositive(const talos::Node& node,
                                    std::string_view key, double fallback) {
  const double value = ReadFinite(node, key, fallback);
  if (value <= 0.0) {
    throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                std::string{key} + "' must be > 0");
  }
  return value;
}

double Superstructure::ReadNonNegative(const talos::Node& node,
                                       std::string_view key, double fallback) {
  const double value = ReadFinite(node, key, fallback);
  if (value < 0.0) {
    throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                std::string{key} + "' must be >= 0");
  }
  return value;
}

}  // namespace superstructure
