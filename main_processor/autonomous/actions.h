#pragma once

// 2025 REEFSCAPE autonomous action registry.
//
// All actions command the authoritative `superstructure` coordinator lane
// (`/superstructure/target/auto`) and observe `/superstructure/state` with zero
// heap allocations during Start(), Step(), and Cancel() (REQ-RT-06).

#include "frc/autonomous/action.h"
#include "superstructure/superstructure_generated.h"
#include "talOS/node/handles.h"

namespace autonomous {

static_assert(sizeof(superstructure::SuperstructureState) == 24,
              "SuperstructureState wire size changed");

// Zero-allocation facade over /superstructure/state, staged target lane,
// active eject timer, and per-routine timeouts.
class RobotContext {
 public:
  virtual ~RobotContext() = default;

  virtual bool superstructure_at_goal(
      superstructure::SuperstructureGoal goal) const noexcept = 0;
  // The chassis has stopped rocking, so the raised claw is where its angles
  // say.
  virtual bool level_for_release() const noexcept = 0;
  virtual bool has_coral() const noexcept = 0;
  virtual bool has_algae() const noexcept = 0;
  virtual bool eject_completed(bool is_processor = false) const noexcept = 0;
  virtual double collect_timeout_s() const noexcept = 0;

  virtual void command_superstructure(
      superstructure::SuperstructureGoal goal,
      superstructure::ManipulatorCmd coral_cmd,
      superstructure::ManipulatorCmd algae_cmd) noexcept = 0;
  virtual void release_superstructure() noexcept = 0;

  // Eject timer control (persisted across disable/restart by AutoCoordinator).
  virtual void mark_ejecting(talos::Time now, bool piece_present) noexcept = 0;
  virtual void reset_eject_timer() noexcept = 0;

  // Tracks active collection steps so collect_timeout_s bounds collection
  // without aborting compound drive steps.
  virtual void mark_collecting(bool active) noexcept = 0;
};

// Registers all 2025 REEFSCAPE actions on `registry` at startup (REQ-RT-06).
void RegisterRobotActions(frc::autonomous::ActionRegistry& registry,
                          RobotContext& robot);

}  // namespace autonomous
