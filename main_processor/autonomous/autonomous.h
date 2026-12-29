#pragma once

// 2025 REEFSCAPE autonomous coordinator node.
//
// Owns /autonomous/state, /autonomous/status, /autonomous/command/select, and
// the "auto" target lanes for drivetrain and superstructure. All match-safety
// state machine logic (REQ-SAFE-33, REQ-SAFE-34, REQ-DEV-27) lives in
// @talos//frc/autonomous:auto_coordinator.

#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

#include "autonomous/actions.h"
#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "bridge/bridge_status_generated.h"
#include "drivetrain/drive_message_generated.h"
#include "frc/autonomous/auto_coordinator.h"
#include "frc/pose_estimator/pose_estimator_message_generated.h"
#include "geometry/geometry_generated.h"
#include "superstructure/superstructure_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace autonomous {

static_assert(sizeof(AutonomousState) == 4,
              "AutonomousState wire size must remain 4 bytes");
static_assert(sizeof(AutonomousStatus) == 1,
              "AutonomousStatus wire size must remain 1 byte");

class Autonomous final : private RobotContext {
 public:
  explicit Autonomous(talos::Node& node);

  // Every action a routine may name, for exporting to Studio Auto.
  const frc::autonomous::ActionRegistry& actions() const noexcept {
    return auto_.actions();
  }

  void update();

 private:
  struct RoutineParams {
    std::chrono::microseconds eject_duration{};
    std::chrono::microseconds eject_tail{};
    std::chrono::microseconds processor_eject_tail{};
    double spinup_timeout_s{0.0};
    double collect_timeout_s{0.0};
  };

  frc::autonomous::AutoCoordinatorOptions MakeOptions();
  void ClearStagedTargets() noexcept;
  void OnAutoSelect(const AutonomousSelect& cmd) noexcept;
  void ConsumeAutoSelect() noexcept;
  void UpdateLevel(talos::Time now) noexcept;
  std::optional<double> measured_supply_voltage_v() const noexcept;
  // How hard paths may accelerate with the arm where it is.
  std::optional<double> stable_accel_mps2() const noexcept;

  // RobotContext implementation (zero heap allocation, REQ-RT-06).
  bool superstructure_at_goal(
      superstructure::SuperstructureGoal goal) const noexcept override;
  bool level_for_release() const noexcept override;
  bool has_coral() const noexcept override;
  bool has_algae() const noexcept override;
  bool eject_completed(bool is_processor = false) const noexcept override {
    const auto tail = is_processor ? active_params_.processor_eject_tail
                                   : active_params_.eject_tail;
    return auto_.active_timer().Completed(active_params_.eject_duration) ||
           (releasing_ && eject_clear_timer_.Completed(tail));
  }
  double collect_timeout_s() const noexcept override {
    return active_params_.collect_timeout_s;
  }

  void command_superstructure(
      superstructure::SuperstructureGoal goal,
      superstructure::ManipulatorCmd coral_cmd,
      superstructure::ManipulatorCmd algae_cmd) noexcept override;
  void release_superstructure() noexcept override {
    staged_superstructure_.reset();
  }
  void mark_ejecting(talos::Time now, bool piece_present) noexcept override {
    releasing_ = true;
    auto_.active_timer().MarkActive(now);
    if (piece_present) {
      eject_clear_timer_.Reset();
    } else {
      eject_clear_timer_.MarkActive(now);
    }
  }
  void reset_eject_timer() noexcept override {
    releasing_ = false;
    auto_.active_timer().Reset();
    eject_clear_timer_.Reset();
  }
  void mark_collecting(bool active) noexcept override { collecting_ = active; }

  talos::Node& node_;
  std::vector<RoutineParams> routine_params_;
  RoutineParams active_params_{};
  std::optional<talos::Time> spinup_started_;
  bool collecting_{false};
  bool releasing_{false};
  frc::autonomous::ActiveTimer eject_clear_timer_{};
  double max_release_tilt_rad_{0.0};
  double release_level_s_{0.0};
  std::optional<talos::Time> level_since_;
  std::optional<superstructure::SuperstructureTarget> staged_superstructure_;
  std::optional<AutonomousSelect> pending_select_;

  frc::autonomous::AutoCoordinator auto_;
  talos::Subscription<geometry::PoseEstimate> pose_;
  talos::Subscription<world::ChassisAttitude> attitude_;
  talos::Subscription<bridge::BridgeStatus> hw_status_;
  talos::Subscription<superstructure::SuperstructureState>
      superstructure_state_;
  talos::Subscription<AutonomousSelect> select_cmd_;
  talos::Publisher<pose_estimator::PoseSeed> pose_seed_;
  talos::TargetLane<drivetrain::ChassisTarget> drive_;
  talos::TargetLane<superstructure::SuperstructureTarget> superstructure_;
  talos::DriverStation ds_;
  talos::Publisher<AutonomousState> state_;
  talos::Publisher<AutonomousStatus> status_;
};

}  // namespace autonomous
