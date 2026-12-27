#include "autonomous/autonomous.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "bridge/topics.h"
#include "drivetrain/topics.h"
#include "frc/autonomous/params.h"
#include "frc/pose_estimator/topics.h"
#include "superstructure/topics.h"
#include "talOS/configuration/field_config.h"

namespace autonomous {
namespace {

namespace fa = frc::autonomous;

// Fallback 2025 REEFSCAPE welded field floor dimensions used only when
// top-level [field] is omitted; robot.toml sets [field] via node.field().
constexpr double kFieldLengthM = 17.548;
constexpr double kFieldWidthM = 8.052;
constexpr int kDefaultEjectDurationUs = 450000;
constexpr int kDefaultEjectTailUs = 100000;
constexpr int kDefaultProcessorEjectTailUs = 250000;
constexpr double kDefaultSpinupTimeoutS = 3.5;
constexpr double kDefaultCollectTimeoutS = 3.5;
constexpr double kDefaultDriveTimeoutS = 10.0;
// 1 cm at the L4 claw, 2 m up.
constexpr double kDefaultMaxReleaseTiltRad = 0.005;
constexpr double kDefaultReleaseLevelS = 0.1;
constexpr double kDefaultTargetXM = 2.9741;
constexpr double kDefaultTargetYM = 0.0;
constexpr double kDefaultTargetYawRad = 0.0;

bool IsBuiltInRoutine(std::string_view name) noexcept {
  return name == "none" || name == "taxi";
}

std::vector<std::string> SynthesizeLegacySteps(std::string_view name,
                                               talos::Node& node,
                                               const fa::DriveController& drive,
                                               fa::RoutineAssets& assets) {
  if (name == "taxi") {
    const double goal_x = fa::RoutineUsableCoordinate(
        node, name, "target_x_m", kDefaultTargetXM, drive.field_length_m());
    const double goal_y = fa::RoutineUsableCoordinate(
        node, name, "target_y_m", kDefaultTargetYM, drive.field_width_m());
    const double goal_yaw =
        fa::RoutineParam(node, name, "target_yaw_rad", kDefaultTargetYawRad);
    using Pose = decltype(assets.poses)::mapped_type;
    const std::string pose_name = "__target_" + std::string{name};
    assets.poses.emplace(pose_name,
                         Pose{goal_yaw, Pose::Vector2{goal_x, goal_y}});
    return {"drive_to " + pose_name};
  }
  return {};
}

}  // namespace

fa::AutoCoordinatorOptions Autonomous::MakeOptions() {
  fa::AutoCoordinatorOptions options;
  options.default_routines = {"none", "taxi"};
  options.default_routine_name = "none";
  options.subsystems = {"drivetrain", "superstructure"};
  options.alliance_flip = frc::trajectory::AllianceFlip::kRotate;
  options.default_field =
      talos::config::FieldConfig{kFieldLengthM, kFieldWidthM};
  options.default_drive_timeout_s = kDefaultDriveTimeoutS;
  options.is_built_in_routine = IsBuiltInRoutine;
  options.synthesize_legacy_steps = SynthesizeLegacySteps;

  options.on_load_routine = [this](const fa::RoutineLoadContext& ctx) {
    if (ctx.routine_index == 0) {
      (void)fa::PositiveParam(ctx.node, "spinup_timeout_s",
                              kDefaultSpinupTimeoutS);
      (void)fa::PositiveParam(ctx.node, "collect_timeout_s",
                              kDefaultCollectTimeoutS);
    }
    routine_params_.push_back(RoutineParams{
        .eject_duration = std::chrono::microseconds{fa::RoutinePositiveIntParam(
            ctx.node, ctx.name, "eject_duration_us", kDefaultEjectDurationUs)},
        .eject_tail = std::chrono::microseconds{fa::RoutinePositiveIntParam(
            ctx.node, ctx.name, "eject_tail_us", kDefaultEjectTailUs)},
        .processor_eject_tail =
            std::chrono::microseconds{fa::RoutinePositiveIntParam(
                ctx.node, ctx.name, "processor_eject_tail_us",
                kDefaultProcessorEjectTailUs)},
        .spinup_timeout_s = fa::RoutineParam(
            ctx.node, ctx.name, "spinup_timeout_s", kDefaultSpinupTimeoutS,
            /*positive=*/true),
        .collect_timeout_s = fa::RoutineParam(
            ctx.node, ctx.name, "collect_timeout_s", kDefaultCollectTimeoutS,
            /*positive=*/true),
    });
  };

  options.register_actions = [this](fa::ActionRegistry& registry) {
    RegisterRobotActions(registry, *this);
  };
  options.on_apply_routine = [this](std::size_t idx) noexcept {
    if (idx < routine_params_.size()) {
      active_params_ = routine_params_[idx];
    }
  };
  options.extra_deadline_expired = [this](Phase phase, talos::Time now,
                                          talos::Time action_started,
                                          std::size_t idx) noexcept -> bool {
    if (idx >= routine_params_.size()) {
      return false;
    }
    if (phase == Phase::SPINUP) {
      if (!spinup_started_.has_value()) {
        spinup_started_ = now;
      }
      return now - *spinup_started_ >=
             std::chrono::duration<double>{
                 routine_params_[idx].spinup_timeout_s};
    }
    spinup_started_.reset();
    if (phase == Phase::RUNNING && collecting_) {
      return now - action_started >=
             std::chrono::duration<double>{
                 routine_params_[idx].collect_timeout_s};
    }
    return false;
  };
  options.on_reset_routine = [this]() noexcept {
    spinup_started_.reset();
    collecting_ = false;
    releasing_ = false;
    eject_clear_timer_.Reset();
  };
  options.on_stop_subsystem = [this](std::string_view subsystem,
                                     std::string_view /*source*/) noexcept {
    if (subsystem == "superstructure") {
      staged_superstructure_.reset();
    }
  };
  options.on_before_step_runner = [this]() noexcept { ClearStagedTargets(); };
  return options;
}

Autonomous::Autonomous(talos::Node& node)
    : node_(node),
      max_release_tilt_rad_(fa::PositiveParam(node, "max_release_tilt_rad",
                                              kDefaultMaxReleaseTiltRad)),
      release_level_s_(
          fa::PositiveParam(node, "release_level_s", kDefaultReleaseLevelS)),
      auto_(node, MakeOptions()),
      pose_(node.subscribe<geometry::PoseEstimate>("/pose_estimator/state")),
      attitude_(node.subscribe<world::ChassisAttitude>(
          drivetrain::topics::kAttitude)),
      hw_status_(node.subscribe<bridge::BridgeStatus>(bridge::topics::kStatus,
                                                      {.optional = true})),
      superstructure_state_(node.subscribe<superstructure::SuperstructureState>(
          superstructure::topics::kState)),
      select_cmd_(node.subscribe<AutonomousSelect>(
          topics::kSelect,
          [this](const AutonomousSelect& cmd) { OnAutoSelect(cmd); },
          talos::Wake::kAtDrain, {.optional = true})),
      pose_seed_(node.publish<pose_estimator::PoseSeed>(
          pose_estimator::topics::kSeed)),
      drive_(node, "drivetrain", "auto"),
      superstructure_(node, "superstructure", "auto"),
      ds_(node),
      state_(node.publish<AutonomousState>(topics::kState)),
      status_(node.publish<AutonomousStatus>(topics::kStatus)) {}

void Autonomous::ClearStagedTargets() noexcept {
  staged_superstructure_.reset();
}

void Autonomous::OnAutoSelect(const AutonomousSelect& cmd) noexcept {
  if (select_cmd_.fresh()) {
    pending_select_ = cmd;
  }
}

void Autonomous::ConsumeAutoSelect() noexcept {
  if (!pending_select_.has_value()) {
    return;
  }
  const AutonomousSelect cmd = *pending_select_;
  pending_select_.reset();
  // Fail closed: apply disabled-only /autonomous/command/select only when fresh
  // and cleanly IDLE (post-restore, unarmed, disabled) and within bounds
  // (REQ-SAFE-33, REQ-SAFE-49).
  if (!select_cmd_.fresh() || auto_.phase() != Phase::IDLE) {
    return;
  }
  if (auto_.SelectRoutine(cmd.routine_index(), ds_) && cmd.seed_pose()) {
    if (const auto start = auto_.start_pose(cmd.routine_index())) {
      pose_seed_.send(pose_estimator::PoseSeed{
          start->x_m, start->y_m, start->yaw_rad, /*alliance_flip=*/true});
    }
  }
}

std::optional<double> Autonomous::measured_supply_voltage_v() const noexcept {
  if (!hw_status_.fresh() || hw_status_->alert_error_link_lost() ||
      !hw_status_->health_valid()) {
    return std::nullopt;
  }
  const double voltage_v = hw_status_->battery_v();
  if (!std::isfinite(voltage_v) || voltage_v <= 0.0) {
    return std::nullopt;
  }
  return voltage_v;
}

std::optional<double> Autonomous::stable_accel_mps2() const noexcept {
  if (superstructure_state_.fresh() && superstructure_state_->enabled()) {
    const double accel_mps2 = superstructure_state_->max_stable_accel_mps2();
    if (std::isfinite(accel_mps2) && accel_mps2 > 0.0) return accel_mps2;
  }
  // Not known (stale, disabled, non-finite, or 0.0 sentinel): only as hard as
  // is safe with the arm anywhere. Statically unstable poses publish a minimal
  // positive floor (kMinStableAccelMps2) and stay on the live branch above.
  return auto_.drive_controller().config().max_linear_accel_mps2;
}

void Autonomous::UpdateLevel(talos::Time now) noexcept {
  // Written so that a NaN is not level.
  const bool level = attitude_.fresh() && attitude_->valid() &&
                     std::abs(attitude_->roll_rad()) <= max_release_tilt_rad_ &&
                     std::abs(attitude_->pitch_rad()) <= max_release_tilt_rad_;
  if (!level) {
    level_since_.reset();
  } else if (!level_since_.has_value()) {
    level_since_ = now;
  }
}

void Autonomous::update() {
  ConsumeAutoSelect();
  UpdateLevel(node_.now());
  eject_clear_timer_.BeginTick(node_.now());
  const auto tick =
      auto_.Step(ds_, pose_, node_.now(), measured_supply_voltage_v(),
                 stable_accel_mps2());
  if (!tick.active) {
    drive_.release();
    superstructure_.release();
  } else {
    if (tick.drive.active) {
      drive_.send(drivetrain::ChassisTarget{
          tick.drive.vx_mps, tick.drive.vy_mps, tick.drive.omega_radps});
    } else {
      drive_.release();
    }
    if (staged_superstructure_.has_value()) {
      superstructure_.send(*staged_superstructure_);
    } else {
      superstructure_.release();
    }
  }
  state_.send(AutonomousState{tick.phase, tick.routine_index, tick.step_index});
  status_.send(AutonomousStatus{tick.start_pose_mismatch});
}

bool Autonomous::superstructure_at_goal(
    superstructure::SuperstructureGoal goal) const noexcept {
  return superstructure_state_.fresh() && superstructure_state_->enabled() &&
         superstructure_state_->at_goal() &&
         superstructure_state_->achieved_goal() == goal;
}

bool Autonomous::level_for_release() const noexcept {
  // Once started, a release is not interrupted: that would leave the piece half
  // out of the claw.
  return releasing_ || (level_since_.has_value() &&
                        node_.now() - *level_since_ >=
                            std::chrono::duration<double>{release_level_s_});
}

bool Autonomous::has_coral() const noexcept {
  return superstructure_state_.fresh() && superstructure_state_->has_coral();
}

bool Autonomous::has_algae() const noexcept {
  return superstructure_state_.fresh() && superstructure_state_->has_algae();
}

void Autonomous::command_superstructure(
    superstructure::SuperstructureGoal goal,
    superstructure::ManipulatorCmd coral_cmd,
    superstructure::ManipulatorCmd algae_cmd) noexcept {
  staged_superstructure_ =
      superstructure::SuperstructureTarget{goal, coral_cmd, algae_cmd};
}

}  // namespace autonomous
