#include "superstructure/superstructure.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>

#include "end_effector/topics.h"
#include "extension/topics.h"
#include "shoulder/topics.h"
#include "superstructure/topics.h"
#include "wrist/topics.h"

namespace superstructure {
namespace {

constexpr std::string_view kDefaultTargetSource = "super";
constexpr std::size_t kMaxTargetSourceBytes = 10;

constexpr double kDegreesPerHalfTurn = 180.0;
constexpr double kMetersPerInch = 0.0254;

constexpr double DegToRad(double deg) {
  return deg * std::numbers::pi / kDegreesPerHalfTurn;
}

// Team 2910 ArmPoseConstants.java gives poses as extension (in), shoulder
// (deg) and wrist (deg).
constexpr PoseSetpoint Pose2910(double extension_in, double shoulder_deg,
                                double wrist_deg) {
  return {DegToRad(shoulder_deg), extension_in * kMetersPerInch,
          DegToRad(wrist_deg)};
}

// Team 2910 ArmSubsystem.java interlock defaults: retract extension near zero
// whenever the shoulder target is > 40 deg away from current shoulder angle.
constexpr double kDefaultShoulderRetractThresholdRad = DegToRad(40.0);
constexpr double kDefaultSafeRetractExtensionM = 0.05;
constexpr double kDefaultMaxSlewExtensionM = 0.12;
constexpr double kDefaultSafeSlewWristMinRad = DegToRad(-90.0);
constexpr double kDefaultSafeSlewWristMaxRad = DegToRad(130.0);
// Coming down from L4 the claw still straddles the branch: 2910 swings the
// shoulder inboard, to 75 deg (or 91 deg when scoring over the back), before
// it retracts from beyond 35 in by more than 5 in.
constexpr double kDefaultBranchClearMinExtensionM = 35.0 * kMetersPerInch;
constexpr double kDefaultBranchClearMinRetractM = 5.0 * kMetersPerInch;
constexpr double kDefaultBranchClearFrontRad = DegToRad(75.0);
constexpr double kDefaultBranchClearBackRad = DegToRad(91.0);
constexpr double kDefaultBranchClearToleranceRad = DegToRad(2.0);
constexpr double kDefaultAlgaeWristFollowRad = DegToRad(10.0);
// 2910 starts the Coral rollers only once the extension is inside 10 in.
constexpr double kDefaultMaxCollectExtensionM = 10.0 * kMetersPerInch;
constexpr double kDefaultTransitExtensionToleranceM = 0.03;
constexpr double kDefaultPoseMatchShoulderToleranceRad = 0.04;
constexpr double kDefaultPoseMatchExtensionToleranceM = 0.025;
constexpr double kDefaultPoseMatchWristToleranceRad = 0.04;

constexpr double kDefaultPieceDebounceS = 0.0;
constexpr double kNsPerS = 1.0e9;

// Team 2910 Spectre's published poses, reef-facing ("front") for the Reef. The
// claw's pitch is shoulder + wrist.
constexpr PoseSetpoint kDefaultStowPose = Pose2910(0.0, 0.0, 125.0);
constexpr PoseSetpoint kDefaultCoralGroundIntakePose = Pose2910(0.0, 0.0, -2.0);
constexpr PoseSetpoint kDefaultCoralGroundHorizontalPose =
    Pose2910(0.0, 3.0, -10.0);
constexpr PoseSetpoint kDefaultMarkPunchPose = Pose2910(0.0, 0.0, 20.0);
constexpr PoseSetpoint kDefaultCoralStationPose = Pose2910(4.8, 69.0, -31.0);
constexpr PoseSetpoint kDefaultCoralL1Pose = Pose2910(0.0, 35.0, -8.0);
constexpr PoseSetpoint kDefaultCoralL2Pose = Pose2910(9.45, 38.0, 118.0);
constexpr PoseSetpoint kDefaultCoralL3Pose = Pose2910(19.0, 56.0, 95.0);
constexpr PoseSetpoint kDefaultCoralL4Pose = Pose2910(39.75, 70.5, 40.0);
constexpr PoseSetpoint kDefaultAlgaeGroundPose = Pose2910(0.0, 32.0, -85.0);
constexpr PoseSetpoint kDefaultAlgaeReefL2Pose = Pose2910(11.0, 57.6, -65.0);
constexpr PoseSetpoint kDefaultAlgaeReefL3Pose = Pose2910(24.0, 65.2, -70.0);
constexpr PoseSetpoint kDefaultAlgaeProcessorPose = Pose2910(0.0, 0.0, 25.0);
constexpr PoseSetpoint kDefaultAlgaeBargePose = Pose2910(40.5, 90.0, -20.0);
constexpr PoseSetpoint kDefaultHoldCoralPose = Pose2910(0.0, 70.5, 80.0);
constexpr PoseSetpoint kDefaultHoldAlgaePose = Pose2910(0.0, 90.0, -20.0);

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
    case SuperstructureGoal::CORAL_GROUND_HORIZONTAL:
    case SuperstructureGoal::MARK_PUNCH:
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

bool ShoulderFinite(const shoulder::ShoulderState& s) noexcept {
  return std::isfinite(s.angle_rad()) && std::isfinite(s.target_angle_rad()) &&
         std::isfinite(s.velocity_radps());
}

bool ExtensionFinite(const extension::ExtensionState& s) noexcept {
  return std::isfinite(s.length_m()) && std::isfinite(s.target_length_m()) &&
         std::isfinite(s.velocity_mps());
}

bool WristFinite(const wrist::WristState& s) noexcept {
  return std::isfinite(s.angle_rad()) && std::isfinite(s.target_angle_rad());
}

bool EndEffectorFinite(const end_effector::EndEffectorState& s) noexcept {
  return std::isfinite(s.top_velocity_rps()) &&
         std::isfinite(s.left_velocity_rps()) &&
         std::isfinite(s.right_velocity_rps());
}

bool IsAlgaeGoal(SuperstructureGoal goal) noexcept {
  switch (goal) {
    case SuperstructureGoal::ALGAE_GROUND:
    case SuperstructureGoal::ALGAE_REEF_L2:
    case SuperstructureGoal::ALGAE_REEF_L3:
    case SuperstructureGoal::ALGAE_PROCESSOR:
    case SuperstructureGoal::ALGAE_BARGE:
      return true;
    default:
      return false;
  }
}

bool IsBranchGoal(SuperstructureGoal goal) noexcept {
  return goal == SuperstructureGoal::CORAL_L2 ||
         goal == SuperstructureGoal::CORAL_L3 ||
         goal == SuperstructureGoal::CORAL_L4;
}

}  // namespace

Superstructure::Superstructure(talos::Node& node)
    : node_{node},
      target_source_{ReadTargetSource(node)},
      target_{node},
      shoulder_{
          node.subscribe<shoulder::ShoulderState>(shoulder::topics::kState)},
      extension_{
          node.subscribe<extension::ExtensionState>(extension::topics::kState)},
      wrist_{node.subscribe<wrist::WristState>(wrist::topics::kState)},
      end_effector_{node.subscribe<end_effector::EndEffectorState>(
          end_effector::topics::kState)},
      shoulder_lane_{node, "shoulder", target_source_},
      extension_lane_{node, "extension", target_source_},
      wrist_lane_{node, "wrist", target_source_},
      end_effector_lane_{node, "end_effector", target_source_},
      state_{node.publish<SuperstructureState>(topics::kState)},
      shoulder_retract_threshold_rad_{
          ReadPositive(node, "shoulder_retract_threshold_rad",
                       kDefaultShoulderRetractThresholdRad)},
      safe_retract_extension_m_{ReadNonNegative(
          node, "safe_retract_extension_m", kDefaultSafeRetractExtensionM)},
      max_slew_extension_m_{ReadNonNegative(node, "max_slew_extension_m",
                                            kDefaultMaxSlewExtensionM)},
      safe_slew_wrist_min_rad_{ReadFinite(node, "safe_slew_wrist_min_rad",
                                          kDefaultSafeSlewWristMinRad)},
      safe_slew_wrist_max_rad_{ReadFinite(node, "safe_slew_wrist_max_rad",
                                          kDefaultSafeSlewWristMaxRad)},
      transit_extension_tolerance_m_{
          ReadPositive(node, "transit_extension_tolerance_m",
                       kDefaultTransitExtensionToleranceM)},
      pose_match_shoulder_tolerance_rad_{
          ReadPositive(node, "pose_match_shoulder_tolerance_rad",
                       kDefaultPoseMatchShoulderToleranceRad)},
      pose_match_extension_tolerance_m_{
          ReadPositive(node, "pose_match_extension_tolerance_m",
                       kDefaultPoseMatchExtensionToleranceM)},
      pose_match_wrist_tolerance_rad_{
          ReadPositive(node, "pose_match_wrist_tolerance_rad",
                       kDefaultPoseMatchWristToleranceRad)},
      branch_clear_min_extension_m_{
          ReadPositive(node, "branch_clear_min_extension_m",
                       kDefaultBranchClearMinExtensionM)},
      branch_clear_min_retract_m_{ReadPositive(
          node, "branch_clear_min_retract_m", kDefaultBranchClearMinRetractM)},
      branch_clear_front_rad_{ReadFinite(node, "branch_clear_front_rad",
                                         kDefaultBranchClearFrontRad)},
      branch_clear_back_rad_{ReadFinite(node, "branch_clear_back_rad",
                                        kDefaultBranchClearBackRad)},
      branch_clear_tolerance_rad_{ReadPositive(
          node, "branch_clear_tolerance_rad", kDefaultBranchClearToleranceRad)},
      algae_wrist_follow_rad_{ReadPositive(node, "algae_wrist_follow_rad",
                                           kDefaultAlgaeWristFollowRad)},
      max_collect_extension_m_{ReadPositive(node, "max_collect_extension_m",
                                            kDefaultMaxCollectExtensionM)},
      balance_{ReadBalance(node)},
      piece_debounce_ns_{static_cast<std::uint64_t>(std::llround(
          ReadNonNegative(node, "piece_debounce_s", kDefaultPieceDebounceS) *
          kNsPerS))},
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
      coral_ground_horizontal_pose_{
          ReadPose(node, "poses.coral_ground_horizontal",
                   kDefaultCoralGroundHorizontalPose)},
      mark_punch_pose_{
          ReadPose(node, "poses.mark_punch", kDefaultMarkPunchPose)},
      hold_coral_pose_{
          ReadPose(node, "poses.hold_coral", kDefaultHoldCoralPose)},
      hold_algae_pose_{
          ReadPose(node, "poses.hold_algae", kDefaultHoldAlgaePose)} {
  if (max_slew_extension_m_ < safe_retract_extension_m_) {
    throw std::invalid_argument(
        std::string{node.name()} +
        ": max_slew_extension_m must be >= safe_retract_extension_m");
  }
  if (safe_slew_wrist_max_rad_ < safe_slew_wrist_min_rad_) {
    throw std::invalid_argument(
        std::string{node.name()} +
        ": safe_slew_wrist_max_rad must be >= safe_slew_wrist_min_rad");
  }
  if (branch_clear_back_rad_ < branch_clear_front_rad_) {
    throw std::invalid_argument(
        std::string{node.name()} +
        ": branch_clear_back_rad must be >= branch_clear_front_rad");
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

  const bool shoulder_fresh = shoulder_.fresh();
  const bool ext_fresh = extension_.fresh();
  const bool wrist_fresh = wrist_.fresh();
  const bool ee_fresh = end_effector_.fresh();

  const bool raw_algae = ee_fresh && end_effector_->has_algae();
  // The claw holds one piece, and an Algae in it also covers the CANranges.
  const bool coral_seen = ee_fresh && end_effector_->ranges_valid() &&
                          end_effector_->has_coral() && !raw_algae;
  const bool horizontal = coral_seen && end_effector_->has_coral_horizontal();
  // A Coral at the mouth trips the front CANrange well before the rollers have
  // it: only the rear one, or all three front ones, says it is in. With one
  // front corner as well it lies diagonally, and the rollers are still
  // straightening it.
  const bool skewed = end_effector_->front_left_detected() !=
                      end_effector_->front_right_detected();
  const bool seated_now =
      coral_seen && ((end_effector_->back_detected() && !skewed) || horizontal);
  if (UpdateBeamDebounce(seated_now, now_ns, coral_beam_since_ns_)) {
    coral_seated_ = true;
  } else if (!coral_seen) {
    coral_seated_ = false;
  }
  const bool has_algae =
      UpdateBeamDebounce(raw_algae, now_ns, algae_beam_since_ns_);
  const bool has_coral = coral_seated_ && !has_algae;
  const bool has_coral_horizontal = has_coral && horizontal;

  const bool subsystems_healthy =
      talos::robot_enabled(node_) && shoulder_fresh && ext_fresh &&
      wrist_fresh && ee_fresh && shoulder_->motor_connected() &&
      extension_->motor_connected() && wrist_->motor_connected() &&
      end_effector_->motor_connected() && ShoulderFinite(*shoulder_) &&
      ExtensionFinite(*extension_) && WristFinite(*wrist_) &&
      EndEffectorFinite(*end_effector_);

  if (!subsystems_healthy) {
    ReleaseAllLanes();
    ejecting_ = false;
    arrived_goal_.reset();
    shoulder_hold_rad_.reset();
    algae_wrist_hold_rad_.reset();
    smoothed_stable_accel_mps2_.reset();
    last_balance_time_ns_.reset();
    state_.send(SuperstructureState{
        now_ns,
        goal,
        SuperstructureGoal::STOW,
        false,
        has_coral,
        has_algae,
        false,
        false,
        has_coral_horizontal,
        /*max_stable_accel_mps2=*/0.0,
    });
    return;
  }

  const PoseSetpoint& desired = PoseWithPiece(goal, coral_cmd, has_coral,
                                              has_coral_horizontal, has_algae);
  const double shoulder_rad = shoulder_->angle_rad();
  const double ext_m = extension_->length_m();

  double cmd_shoulder_rad = desired.shoulder_angle_rad;
  double cmd_ext_m = desired.extension_length_m;
  double cmd_wrist_rad = desired.wrist_angle_rad;

  // Still around an L4 branch: swing the shoulder inboard of it at the present
  // extension, then retract there.
  const bool leaving_branch =
      ext_m >= branch_clear_min_extension_m_ &&
      ext_m - desired.extension_length_m > branch_clear_min_retract_m_;
  bool clearing_branch = false;
  if (leaving_branch) {
    if (shoulder_rad < branch_clear_front_rad_ - branch_clear_tolerance_rad_) {
      cmd_shoulder_rad = branch_clear_front_rad_;
      clearing_branch = true;
    } else if (shoulder_rad >
               branch_clear_back_rad_ + branch_clear_tolerance_rad_) {
      cmd_shoulder_rad = branch_clear_back_rad_;
      clearing_branch = true;
    }
  }

  // Team 2910 Spectre ArmSubsystem interlock: when shoulder is > 40 deg from
  // target, retract extension near zero and clamp wrist to compact slew bounds;
  // hold shoulder stationary until extension is inside max_slew_extension_m_,
  // then slew shoulder before extending and orienting the wrist. (2910 lets the
  // shoulder go below 35 in; holding it longer costs time, not clearance.)
  const bool large_shoulder_slew =
      std::abs(desired.shoulder_angle_rad - shoulder_rad) >
      shoulder_retract_threshold_rad_;
  const bool extension_retracted_for_slew =
      ext_m <= max_slew_extension_m_ + transit_extension_tolerance_m_;
  const bool shoulder_held_for_retract =
      !clearing_branch && (leaving_branch || (large_shoulder_slew &&
                                              !extension_retracted_for_slew));
  if (clearing_branch) {
    cmd_ext_m = ext_m;
  } else if (large_shoulder_slew) {
    cmd_ext_m = std::min(cmd_ext_m, safe_retract_extension_m_);
    cmd_wrist_rad = std::clamp(cmd_wrist_rad, safe_slew_wrist_min_rad_,
                               safe_slew_wrist_max_rad_);
  }
  if (shoulder_held_for_retract) {
    // Latched: re-reading the angle every tick would let the arm sag with it.
    if (!shoulder_hold_rad_.has_value()) {
      shoulder_hold_rad_ =
          leaving_branch ? std::clamp(shoulder_rad, branch_clear_front_rad_,
                                      branch_clear_back_rad_)
                         : shoulder_rad;
    }
    cmd_shoulder_rad = *shoulder_hold_rad_;
  } else {
    shoulder_hold_rad_.reset();
  }
  const bool transit_safe = !shoulder_held_for_retract && !clearing_branch;

  // Lifting an Algae, the shoulder goes first: the rollers grip it by a narrow
  // margin, and shoulder and wrist accelerating together throw it out.
  if (has_algae &&
      desired.shoulder_angle_rad - shoulder_rad > algae_wrist_follow_rad_) {
    if (!algae_wrist_hold_rad_.has_value()) {
      algae_wrist_hold_rad_ = wrist_->angle_rad();
    }
    cmd_wrist_rad = *algae_wrist_hold_rad_;
  } else {
    algae_wrist_hold_rad_.reset();
  }

  const bool at_goal =
      transit_safe && !large_shoulder_slew && shoulder_->enabled() &&
      shoulder_->at_goal() &&
      std::abs(shoulder_->target_angle_rad() - desired.shoulder_angle_rad) <=
          pose_match_shoulder_tolerance_rad_ &&
      extension_->enabled() && extension_->at_goal() &&
      std::abs(extension_->target_length_m() - desired.extension_length_m) <=
          pose_match_extension_tolerance_m_ &&
      wrist_->enabled() && wrist_->at_goal() &&
      std::abs(wrist_->target_angle_rad() - desired.wrist_angle_rad) <=
          pose_match_wrist_tolerance_rad_;
  // Latched, so that a knock to the arm does not draw the Coral back in.
  if (at_goal) {
    arrived_goal_ = goal;
  } else if (arrived_goal_ != goal) {
    arrived_goal_.reset();
  }

  end_effector::IntakeMode mode =
      ModeFor(goal, coral_cmd, algae_cmd, has_algae, arrived_goal_ == goal);
  if ((mode == end_effector::IntakeMode::COLLECT_CORAL_STRAIGHT ||
       mode == end_effector::IntakeMode::COLLECT_CORAL_STATION) &&
      ext_m >= max_collect_extension_m_) {
    mode = end_effector::IntakeMode::OFF;
  }

  shoulder_lane_.send(shoulder::ShoulderTarget{cmd_shoulder_rad});
  extension_lane_.send(extension::ExtensionTarget{cmd_ext_m});
  wrist_lane_.send(wrist::WristTarget{cmd_wrist_rad});
  end_effector_lane_.send(end_effector::EndEffectorTarget{mode});

  // Look ahead along the arm's motion limits, derate for active arm velocity,
  // and slew-rate limit the published acceleration ceiling so raising or
  // retracting the arm never injects 1-tick step drops into the follower.
  const double target_stable_accel_mps2 = TargetStableAccelMps2(
      balance_, shoulder_rad, ext_m, shoulder_->velocity_radps(),
      extension_->velocity_mps(), cmd_shoulder_rad, cmd_ext_m,
      desired.shoulder_angle_rad, desired.extension_length_m,
      shoulder_retract_threshold_rad_);
  const double dt_s =
      (last_balance_time_ns_.has_value() && now_ns > *last_balance_time_ns_)
          ? static_cast<double>(now_ns - *last_balance_time_ns_) / kNsPerS
          : 0.0;
  const double max_stable_accel_mps2 =
      smoothed_stable_accel_mps2_.has_value()
          ? SlewStableAccelMps2(balance_, *smoothed_stable_accel_mps2_,
                                target_stable_accel_mps2, dt_s)
          : target_stable_accel_mps2;
  if (max_stable_accel_mps2 > 0.0) {
    smoothed_stable_accel_mps2_ = max_stable_accel_mps2;
  } else {
    smoothed_stable_accel_mps2_.reset();
  }
  last_balance_time_ns_ = now_ns;

  const SuperstructureGoal achieved_goal =
      at_goal ? goal : SuperstructureGoal::STOW;

  state_.send(SuperstructureState{
      now_ns,
      goal,
      achieved_goal,
      at_goal,
      has_coral,
      has_algae,
      transit_safe,
      true,
      has_coral_horizontal,
      max_stable_accel_mps2,
  });
}

bool Superstructure::UpdateBeamDebounce(
    bool raw, std::uint64_t now_ns,
    std::optional<std::uint64_t>& since_ns) const noexcept {
  if (!raw) {
    since_ns.reset();
    return false;
  }
  if (!since_ns.has_value()) {
    since_ns = now_ns;
  }
  return now_ns >= *since_ns && (now_ns - *since_ns) >= piece_debounce_ns_;
}

const PoseSetpoint& Superstructure::PoseWithPiece(
    SuperstructureGoal goal, ManipulatorCmd coral_cmd, bool has_coral,
    bool has_coral_horizontal, bool has_algae) const noexcept {
  switch (goal) {
    case SuperstructureGoal::STOW:
      if (has_algae) return hold_algae_pose_;
      break;
    case SuperstructureGoal::ALGAE_GROUND:
      return has_algae ? hold_algae_pose_ : algae_ground_pose_;
    case SuperstructureGoal::CORAL_GROUND_HORIZONTAL:
      // 2910 carries a transverse Coral at the L1 pose.
      if (has_coral_horizontal) return coral_l1_pose_;
      break;
    case SuperstructureGoal::CORAL_GROUND_INTAKE:
      // Only an intake lifts what it has caught. Without one the claw stays
      // down, for a routine to back clear of what lies around the Coral first.
      if (coral_cmd == ManipulatorCmd::IDLE) return PoseForGoal(goal);
      break;
    case SuperstructureGoal::CORAL_STATION:
      break;
    default:
      return PoseForGoal(goal);
  }
  return has_coral && coral_cmd != ManipulatorCmd::EJECT ? hold_coral_pose_
                                                         : PoseForGoal(goal);
}

end_effector::IntakeMode Superstructure::ModeFor(SuperstructureGoal goal,
                                                 ManipulatorCmd coral_cmd,
                                                 ManipulatorCmd algae_cmd,
                                                 bool has_algae,
                                                 bool arm_arrived) noexcept {
  using end_effector::IntakeMode;
  const bool eject_coral = coral_cmd == ManipulatorCmd::EJECT;
  const bool eject_algae = algae_cmd == ManipulatorCmd::EJECT;
  const bool horizontal = end_effector_->has_coral_horizontal();
  if (eject_coral || eject_algae) {
    if (eject_coral != eject_algae) {
      ejecting_algae_ = eject_algae;
    } else if (!ejecting_) {
      // The drivers' one eject button asks for both.
      ejecting_algae_ = has_algae || IsAlgaeGoal(goal);
    }
    ejecting_ = true;
    if (ejecting_algae_) {
      return goal == SuperstructureGoal::ALGAE_BARGE
                 ? IntakeMode::EJECT_ALGAE_NET
                 : IntakeMode::EJECT_ALGAE_PROCESSOR;
    }
    // The vertical wheels cannot pass a transverse Coral out of the rear.
    if (goal == SuperstructureGoal::CORAL_L1 || horizontal) {
      return IntakeMode::EJECT_CORAL_L1;
    }
    return IsBranchGoal(goal) ? IntakeMode::EJECT_CORAL_BACKWARD
                              : IntakeMode::EJECT_CORAL_FORWARD;
  }
  ejecting_ = false;

  if (algae_cmd == ManipulatorCmd::INTAKE || has_algae) {
    return IntakeMode::COLLECT_ALGAE;
  }
  // 2910 commands collecting through the lift; here a seated Coral is held, as
  // a CANrange lost for a tick would otherwise throw it at 12 V.
  if (coral_cmd == ManipulatorCmd::INTAKE && !coral_seated_) {
    switch (goal) {
      case SuperstructureGoal::CORAL_GROUND_HORIZONTAL:
        return IntakeMode::COLLECT_CORAL_HORIZONTAL;
      case SuperstructureGoal::CORAL_STATION:
        return IntakeMode::COLLECT_CORAL_STATION;
      default:
        return IntakeMode::COLLECT_CORAL_STRAIGHT;
    }
  }
  if (!end_effector_->has_coral()) return IntakeMode::OFF;
  if (goal == SuperstructureGoal::CORAL_GROUND_HORIZONTAL &&
      coral_cmd == ManipulatorCmd::INTAKE && !horizontal) {
    // Drawn in lengthwise: turn it across.
    return IntakeMode::COLLECT_CORAL_HORIZONTAL;
  }
  if (horizontal) return IntakeMode::HOLD_CORAL_HORIZONTAL;
  // Bring the Coral to the end it will leave from. For a branch that is out at
  // the claw's mouth, where the wheels hold it by one end: 2910 waits for the
  // arm to arrive, as the swing would shake it loose.
  if (IsBranchGoal(goal)) {
    return arm_arrived ? IntakeMode::INDEX_CORAL_FORWARD
                       : IntakeMode::HOLD_CORAL_STRAIGHT;
  }
  if (goal == SuperstructureGoal::CORAL_L1) {
    return IntakeMode::INDEX_CORAL_BACKWARD;
  }
  return IntakeMode::HOLD_CORAL_STRAIGHT;
}

void Superstructure::ReleaseAllLanes() noexcept {
  shoulder_lane_.release();
  extension_lane_.release();
  wrist_lane_.release();
  end_effector_lane_.release();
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
    case SuperstructureGoal::CORAL_GROUND_HORIZONTAL:
      return coral_ground_horizontal_pose_;
    case SuperstructureGoal::MARK_PUNCH:
      return mark_punch_pose_;
  }
  return stow_pose_;
}

PoseSetpoint Superstructure::ReadPose(const talos::Node& node,
                                      std::string_view key,
                                      PoseSetpoint fallback) {
  const std::string base{key};
  return PoseSetpoint{
      ReadFinite(node, base + ".shoulder_angle_rad",
                 fallback.shoulder_angle_rad),
      ReadFinite(node, base + ".extension_length_m",
                 fallback.extension_length_m),
      ReadFinite(node, base + ".wrist_angle_rad", fallback.wrist_angle_rad),
  };
}

Balance Superstructure::ReadBalance(const talos::Node& node) {
  constexpr Balance kDefault;
  const double margin = ReadPositive(node, "balance.margin", kDefault.margin);
  const double default_min_margin =
      std::min(kDefault.min_motion_margin, margin);
  const Balance balance{
      .base_height_m =
          ReadPositive(node, "balance.base_height_m", kDefault.base_height_m),
      .arm_m = ReadNonNegative(node, "balance.arm_m", kDefault.arm_m),
      .per_extension = ReadNonNegative(node, "balance.per_extension",
                                       kDefault.per_extension),
      .base_forward_m =
          ReadFinite(node, "balance.base_forward_m", kDefault.base_forward_m),
      .half_wheelbase_m = ReadPositive(node, "balance.half_wheelbase_m",
                                       kDefault.half_wheelbase_m),
      .half_track_m =
          ReadPositive(node, "balance.half_track_m", kDefault.half_track_m),
      .margin = margin,
      .shoulder_vel_margin_per_radps = ReadNonNegative(
          node, "balance.shoulder_vel_margin_per_radps",
          kDefault.shoulder_vel_margin_per_radps),
      .extension_vel_margin_per_mps = ReadNonNegative(
          node, "balance.extension_vel_margin_per_mps",
          kDefault.extension_vel_margin_per_mps),
      .min_motion_margin = ReadPositive(node, "balance.min_motion_margin",
                                        default_min_margin),
      .lookahead_s =
          ReadNonNegative(node, "balance.lookahead_s", kDefault.lookahead_s),
      .shoulder_speed_radps = ReadPositive(node, "balance.shoulder_speed_radps",
                                           kDefault.shoulder_speed_radps),
      .extension_speed_mps = ReadPositive(node, "balance.extension_speed_mps",
                                          kDefault.extension_speed_mps),
      .max_accel_fall_rate_mps3 = ReadNonNegative(
          node, "balance.max_accel_fall_rate_mps3",
          kDefault.max_accel_fall_rate_mps3),
      .max_accel_rise_rate_mps3 = ReadNonNegative(
          node, "balance.max_accel_rise_rate_mps3",
          kDefault.max_accel_rise_rate_mps3)};
  if (std::abs(balance.base_forward_m) >= balance.half_wheelbase_m) {
    throw std::invalid_argument(
        std::string{node.name()} +
        ": |balance.base_forward_m| must be < balance.half_wheelbase_m");
  }
  if (balance.margin > 1.0) {
    throw std::invalid_argument(std::string{node.name()} +
                                ": balance.margin must be <= 1");
  }
  if (balance.min_motion_margin > balance.margin) {
    throw std::invalid_argument(
        std::string{node.name()} +
        ": balance.min_motion_margin must be <= balance.margin");
  }
  return balance;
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
