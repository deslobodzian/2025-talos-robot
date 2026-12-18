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

// Team 2910 ArmSubsystem.java interlock defaults: retract extension near zero
// whenever the shoulder target is > 40 deg away from current shoulder angle.
constexpr double kDegreesPerHalfTurn = 180.0;
constexpr double kDefaultShoulderRetractThresholdRad =
    40.0 * std::numbers::pi / kDegreesPerHalfTurn;
constexpr double kDefaultSafeRetractExtensionM = 0.05;
constexpr double kDefaultMaxSlewExtensionM = 0.12;
constexpr double kDefaultSafeSlewWristMinRad = -1.20;
constexpr double kDefaultSafeSlewWristMaxRad = 1.60;
constexpr double kDefaultTransitExtensionToleranceM = 0.03;
constexpr double kDefaultPoseMatchShoulderToleranceRad = 0.04;
constexpr double kDefaultPoseMatchExtensionToleranceM = 0.025;
constexpr double kDefaultPoseMatchWristToleranceRad = 0.04;

constexpr double kDefaultCoralIntakeVelocityRps = 12.0;
constexpr double kDefaultCoralEjectVelocityRps = -16.0;
constexpr double kDefaultCoralHoldVelocityRps = 0.0;
constexpr double kDefaultAlgaeIntakeVelocityRps = 14.0;
constexpr double kDefaultAlgaeEjectVelocityRps = -20.0;
constexpr double kDefaultAlgaeHoldVelocityRps = 0.0;
constexpr double kDefaultPieceDebounceS = 0.0;
constexpr double kNsPerS = 1.0e9;

// Verified Team 2910 Spectre 3-DOF poses (shoulder_rad, extension_m,
// wrist_rad).
constexpr PoseSetpoint kDefaultStowPose{0.785, 0.000, 1.350};
constexpr PoseSetpoint kDefaultCoralGroundIntakePose{-0.030, 0.080, -0.950};
constexpr PoseSetpoint kDefaultCoralStationPose{0.750, 0.168, 0.210};
constexpr PoseSetpoint kDefaultCoralL1Pose{0.283, 0.204, 0.066};
constexpr PoseSetpoint kDefaultCoralL2Pose{0.579, 0.119, 0.381};
constexpr PoseSetpoint kDefaultCoralL3Pose{0.908, 0.396, 0.052};
constexpr PoseSetpoint kDefaultCoralL4Pose{1.167, 1.159, -1.167};
constexpr PoseSetpoint kDefaultAlgaeGroundPose{-0.030, 0.070, -0.400};
constexpr PoseSetpoint kDefaultAlgaeReefL2Pose{0.672, 0.271, -0.672};
constexpr PoseSetpoint kDefaultAlgaeReefL3Pose{0.934, 0.561, -0.934};
constexpr PoseSetpoint kDefaultAlgaeProcessorPose{-0.030, 0.020, 0.030};
constexpr PoseSetpoint kDefaultAlgaeBargePose{1.197, 0.922, -0.237};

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
  return std::isfinite(s.coral_velocity_rps()) &&
         std::isfinite(s.algae_velocity_rps());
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
          ReadPose(node, "poses.algae_barge", kDefaultAlgaeBargePose)} {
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

  const bool raw_algae = ee_fresh && end_effector_->algae_beam_valid() &&
                         end_effector_->has_algae();
  // Spectre's shared claw mouth holds either Coral or Algae: gate Coral on
  // !raw_algae and debounce rising edges by piece_debounce_ns_ so intake
  // rollers keep pulling a 30 cm Coral or 40 cm Algae fully into the jaw
  // before stopping or advancing autonomous steps.
  const bool raw_coral = ee_fresh && end_effector_->coral_beam_valid() &&
                         end_effector_->has_coral() && !raw_algae;
  const bool has_algae =
      UpdateBeamDebounce(raw_algae, now_ns, algae_beam_since_ns_);
  const bool has_coral =
      !has_algae &&
      UpdateBeamDebounce(raw_coral, now_ns, coral_beam_since_ns_);

  const bool subsystems_healthy =
      talos::robot_enabled(node_) && shoulder_fresh && ext_fresh &&
      wrist_fresh && ee_fresh && shoulder_->motor_connected() &&
      extension_->motor_connected() && wrist_->motor_connected() &&
      end_effector_->motor_connected() && ShoulderFinite(*shoulder_) &&
      ExtensionFinite(*extension_) && WristFinite(*wrist_) &&
      EndEffectorFinite(*end_effector_);

  if (!subsystems_healthy) {
    ReleaseAllLanes();
    state_.send(SuperstructureState{
        now_ns,
        goal,
        SuperstructureGoal::STOW,
        false,
        has_coral,
        has_algae,
        false,
        false,
    });
    return;
  }

  const PoseSetpoint& desired = PoseForGoal(goal);
  const double shoulder_rad = shoulder_->angle_rad();
  const double ext_m = extension_->length_m();

  double cmd_shoulder_rad = desired.shoulder_angle_rad;
  double cmd_ext_m = desired.extension_length_m;
  double cmd_wrist_rad = desired.wrist_angle_rad;

  // Team 2910 Spectre ArmSubsystem interlock: when shoulder is > 40 deg from
  // target, retract extension near zero and clamp wrist to compact slew bounds;
  // hold shoulder stationary until extension is inside max_slew_extension_m_,
  // then slew shoulder before extending and orienting the wrist.
  const bool large_shoulder_slew =
      std::abs(desired.shoulder_angle_rad - shoulder_rad) >
      shoulder_retract_threshold_rad_;
  const bool extension_retracted_for_slew =
      ext_m <= max_slew_extension_m_ + transit_extension_tolerance_m_;
  bool shoulder_held_for_retract = false;
  if (large_shoulder_slew) {
    cmd_ext_m = std::min(cmd_ext_m, safe_retract_extension_m_);
    cmd_wrist_rad = std::clamp(cmd_wrist_rad, safe_slew_wrist_min_rad_,
                               safe_slew_wrist_max_rad_);
    if (!extension_retracted_for_slew) {
      shoulder_held_for_retract = true;
      cmd_shoulder_rad = shoulder_rad;
    }
  }
  const bool transit_safe = !shoulder_held_for_retract;

  double coral_rps = 0.0;
  switch (coral_cmd) {
    case ManipulatorCmd::EJECT:
      coral_rps = coral_eject_velocity_rps_;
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

  double algae_rps = 0.0;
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

  shoulder_lane_.send(shoulder::ShoulderTarget{cmd_shoulder_rad});
  extension_lane_.send(extension::ExtensionTarget{cmd_ext_m});
  wrist_lane_.send(wrist::WristTarget{cmd_wrist_rad});
  end_effector_lane_.send(
      end_effector::EndEffectorTarget{coral_rps, algae_rps});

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
