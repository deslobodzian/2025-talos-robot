#include "autonomous/actions.h"

#include <cstdint>
#include <string_view>

#include "autonomous/autonomous_message_generated.h"

namespace autonomous {
namespace {

using frc::autonomous::ActionContext;
using frc::autonomous::ActionId;
using frc::autonomous::ActionStatus;
using superstructure::ManipulatorCmd;
using superstructure::SuperstructureGoal;

void RegisterPrepareAction(frc::autonomous::ActionRegistry& registry,
                           RobotContext& robot, std::string_view name,
                           std::string_view summary, SuperstructureGoal goal,
                           ManipulatorCmd coral_cmd, ManipulatorCmd algae_cmd) {
  const ActionId id = registry.RegisterFn(
      name, summary, nullptr,
      [&robot, goal, coral_cmd, algae_cmd](const ActionContext& ctx) {
        if (ctx.motion_paused && (coral_cmd == ManipulatorCmd::INTAKE ||
                                  algae_cmd == ManipulatorCmd::INTAKE)) {
          robot.command_superstructure(goal, ManipulatorCmd::IDLE,
                                       ManipulatorCmd::IDLE);
          return ActionStatus::kRunning;
        }
        robot.command_superstructure(goal, coral_cmd, algae_cmd);
        return ActionStatus::kRunning;
      },
      [&robot](const ActionContext&) { robot.release_superstructure(); },
      "superstructure");
  registry.SetRequirements(id, {"superstructure"});
}

void RegisterScoreAction(frc::autonomous::ActionRegistry& registry,
                         RobotContext& robot, std::string_view name,
                         std::string_view summary, SuperstructureGoal goal,
                         ManipulatorCmd coral_cmd, ManipulatorCmd algae_cmd,
                         bool require_level = true, bool is_processor = false) {
  // Do not reset the eject timer in Start or Cancel so a disable or restart
  // mid-eject preserves accumulated eject time (REQ-SAFE-33).
  // Coral uses CANrange presence for early clear-tail completion, and
  // Processor uses its dedicated tail; Barge has no post-eject Algae sensor
  // (IntakeController clears stall-based has_algae_ on tick 0 of eject) so it
  // runs the full eject_duration_us.
  const bool check_coral = coral_cmd == ManipulatorCmd::EJECT;
  const bool check_algae = is_processor && algae_cmd == ManipulatorCmd::EJECT;
  const bool use_clear_tail = check_coral || check_algae;
  const ActionId id = registry.RegisterFn(
      name, summary, nullptr,
      [&robot, goal, coral_cmd, algae_cmd, require_level, is_processor,
       check_coral, check_algae, use_clear_tail](const ActionContext& ctx) {
        if (robot.eject_completed(is_processor)) {
          robot.reset_eject_timer();
          robot.command_superstructure(goal, ManipulatorCmd::IDLE,
                                       ManipulatorCmd::IDLE);
          return ActionStatus::kSucceeded;
        }
        if (!robot.superstructure_at_goal(goal) ||
            (require_level && !robot.level_for_release())) {
          ctx.SetPhaseTag(static_cast<std::uint8_t>(Phase::SPINUP));
          robot.command_superstructure(goal, ManipulatorCmd::IDLE,
                                       ManipulatorCmd::IDLE);
          return ActionStatus::kRunning;
        }
        ctx.SetPhaseTag(static_cast<std::uint8_t>(Phase::FEED));
        robot.command_superstructure(goal, coral_cmd, algae_cmd);
        const bool piece_present = !use_clear_tail ||
                                   (check_coral && robot.has_coral()) ||
                                   (check_algae && robot.has_algae());
        robot.mark_ejecting(ctx.now, piece_present);
        return ActionStatus::kRunning;
      },
      [&robot](const ActionContext&) { robot.release_superstructure(); },
      "superstructure");
  registry.SetRequirements(id, {"superstructure"});
  registry.SetPhaseTag(id, static_cast<std::uint8_t>(Phase::FEED));
}

void RegisterCollectCoralAction(frc::autonomous::ActionRegistry& registry,
                                RobotContext& robot, std::string_view name,
                                std::string_view summary,
                                SuperstructureGoal goal) {
  const ActionId id = registry.RegisterFn(
      name, summary,
      [&robot](const ActionContext&) { robot.mark_collecting(true); },
      [&robot, goal](const ActionContext& ctx) {
        if (ctx.motion_paused) {
          robot.mark_collecting(true);
          robot.command_superstructure(goal, ManipulatorCmd::IDLE,
                                       ManipulatorCmd::IDLE);
          return ActionStatus::kRunning;
        }
        if (robot.has_coral()) {
          robot.mark_collecting(false);
          robot.command_superstructure(goal, ManipulatorCmd::IDLE,
                                       ManipulatorCmd::IDLE);
          return ActionStatus::kSucceeded;
        }
        robot.mark_collecting(true);
        robot.command_superstructure(goal, ManipulatorCmd::INTAKE,
                                     ManipulatorCmd::IDLE);
        return ActionStatus::kRunning;
      },
      [&robot](const ActionContext&) {
        robot.mark_collecting(false);
        robot.release_superstructure();
      },
      "superstructure");
  registry.SetRequirements(id, {"superstructure"});
}

void RegisterCollectAlgaeAction(frc::autonomous::ActionRegistry& registry,
                                RobotContext& robot, std::string_view name,
                                std::string_view summary,
                                SuperstructureGoal goal) {
  const ActionId id = registry.RegisterFn(
      name, summary,
      [&robot](const ActionContext&) { robot.mark_collecting(true); },
      [&robot, goal](const ActionContext& ctx) {
        if (ctx.motion_paused) {
          robot.mark_collecting(true);
          robot.command_superstructure(goal, ManipulatorCmd::IDLE,
                                       ManipulatorCmd::IDLE);
          return ActionStatus::kRunning;
        }
        if (robot.has_algae()) {
          robot.mark_collecting(false);
          robot.command_superstructure(goal, ManipulatorCmd::IDLE,
                                       ManipulatorCmd::IDLE);
          return ActionStatus::kSucceeded;
        }
        robot.mark_collecting(true);
        robot.command_superstructure(goal, ManipulatorCmd::IDLE,
                                     ManipulatorCmd::INTAKE);
        return ActionStatus::kRunning;
      },
      [&robot](const ActionContext&) {
        robot.mark_collecting(false);
        robot.release_superstructure();
      },
      "superstructure");
  registry.SetRequirements(id, {"superstructure"});
}

void RegisterSettleAction(frc::autonomous::ActionRegistry& registry,
                          RobotContext& robot, std::string_view name,
                          std::string_view summary, SuperstructureGoal goal,
                          ManipulatorCmd algae_cmd = ManipulatorCmd::IDLE) {
  const ActionId id = registry.RegisterFn(
      name, summary, nullptr,
      [&robot, goal, algae_cmd](const ActionContext& ctx) {
        robot.command_superstructure(
            goal, ManipulatorCmd::IDLE,
            ctx.motion_paused ? ManipulatorCmd::IDLE : algae_cmd);
        return robot.superstructure_at_goal(goal) ? ActionStatus::kSucceeded
                                                  : ActionStatus::kRunning;
      },
      [&robot](const ActionContext&) { robot.release_superstructure(); },
      "superstructure");
  registry.SetRequirements(id, {"superstructure"});
}

}  // namespace

void RegisterRobotActions(frc::autonomous::ActionRegistry& registry,
                          RobotContext& robot) {
  // Continuous hold poses for parallel deadline drives.
  RegisterPrepareAction(registry, robot, "hold_stow",
                        "Hold superstructure in STOW during parallel drive",
                        SuperstructureGoal::STOW, ManipulatorCmd::IDLE,
                        ManipulatorCmd::IDLE);
  RegisterPrepareAction(registry, robot, "prepare_coral_l1",
                        "Move superstructure to CORAL_L1 during parallel drive",
                        SuperstructureGoal::CORAL_L1, ManipulatorCmd::IDLE,
                        ManipulatorCmd::IDLE);
  RegisterPrepareAction(registry, robot, "prepare_coral_l2",
                        "Move superstructure to CORAL_L2 during parallel drive",
                        SuperstructureGoal::CORAL_L2, ManipulatorCmd::IDLE,
                        ManipulatorCmd::IDLE);
  RegisterPrepareAction(registry, robot, "prepare_coral_l3",
                        "Move superstructure to CORAL_L3 during parallel drive",
                        SuperstructureGoal::CORAL_L3, ManipulatorCmd::IDLE,
                        ManipulatorCmd::IDLE);
  RegisterPrepareAction(registry, robot, "prepare_coral_l4",
                        "Move superstructure to CORAL_L4 during parallel drive",
                        SuperstructureGoal::CORAL_L4, ManipulatorCmd::IDLE,
                        ManipulatorCmd::IDLE);
  // As 2910 does, the rollers keep ejecting while the robot backs away. Idle,
  // the claw would index a Coral it can still see, and drag the robot by the
  // branch.
  RegisterPrepareAction(
      registry, robot, "release_coral_l4",
      "Keep ejecting at CORAL_L4 while backing off the branch",
      SuperstructureGoal::CORAL_L4, ManipulatorCmd::EJECT,
      ManipulatorCmd::IDLE);
  RegisterPrepareAction(
      registry, robot, "prepare_coral_station",
      "Move to CORAL_STATION and spin Coral intake during parallel drive",
      SuperstructureGoal::CORAL_STATION, ManipulatorCmd::INTAKE,
      ManipulatorCmd::IDLE);
  RegisterPrepareAction(registry, robot, "prepare_coral_ground",
                        "Lower arm to floor Coral intake during parallel drive",
                        SuperstructureGoal::CORAL_GROUND_INTAKE,
                        ManipulatorCmd::INTAKE, ManipulatorCmd::IDLE);
  RegisterPrepareAction(registry, robot, "hold_coral_ground",
                        "Hold a Coral with the claw still at the floor",
                        SuperstructureGoal::CORAL_GROUND_INTAKE,
                        ManipulatorCmd::IDLE, ManipulatorCmd::IDLE);
  RegisterPrepareAction(registry, robot, "prepare_mark_punch",
                        "Raise claw to knock over a Coral on its mark",
                        SuperstructureGoal::MARK_PUNCH, ManipulatorCmd::IDLE,
                        ManipulatorCmd::IDLE);
  RegisterPrepareAction(
      registry, robot, "prepare_algae_l2",
      "Move to ALGAE_REEF_L2 and spin Algae intake during parallel drive",
      SuperstructureGoal::ALGAE_REEF_L2, ManipulatorCmd::IDLE,
      ManipulatorCmd::INTAKE);
  RegisterPrepareAction(
      registry, robot, "prepare_algae_l3",
      "Move to ALGAE_REEF_L3 and spin Algae intake during parallel drive",
      SuperstructureGoal::ALGAE_REEF_L3, ManipulatorCmd::IDLE,
      ManipulatorCmd::INTAKE);
  RegisterPrepareAction(registry, robot, "hold_algae_l2",
                        "Hold Algae at ALGAE_REEF_L2 during parallel drive",
                        SuperstructureGoal::ALGAE_REEF_L2, ManipulatorCmd::IDLE,
                        ManipulatorCmd::IDLE);
  RegisterPrepareAction(registry, robot, "hold_algae_l3",
                        "Hold Algae at ALGAE_REEF_L3 during parallel drive",
                        SuperstructureGoal::ALGAE_REEF_L3, ManipulatorCmd::IDLE,
                        ManipulatorCmd::IDLE);
  RegisterPrepareAction(
      registry, robot, "prepare_algae_processor",
      "Move superstructure to ALGAE_PROCESSOR during parallel drive",
      SuperstructureGoal::ALGAE_PROCESSOR, ManipulatorCmd::IDLE,
      ManipulatorCmd::IDLE);
  RegisterPrepareAction(
      registry, robot, "prepare_algae_barge",
      "Move superstructure to ALGAE_BARGE during parallel drive",
      SuperstructureGoal::ALGAE_BARGE, ManipulatorCmd::IDLE,
      ManipulatorCmd::IDLE);

  // Settling / timed scoring actions.
  RegisterSettleAction(registry, robot, "stow",
                       "Move superstructure to STOW and wait until settled",
                       SuperstructureGoal::STOW);
  RegisterSettleAction(registry, robot, "settle_coral_l2",
                       "Move superstructure to CORAL_L2 and wait until settled",
                       SuperstructureGoal::CORAL_L2);
  RegisterSettleAction(registry, robot, "settle_coral_l3",
                       "Move superstructure to CORAL_L3 and wait until settled",
                       SuperstructureGoal::CORAL_L3);
  RegisterSettleAction(registry, robot, "settle_coral_l4",
                       "Move superstructure to CORAL_L4 and wait until settled",
                       SuperstructureGoal::CORAL_L4);
  // These keep the rollers up to speed: the claw detects an Algae by their
  // stalling.
  RegisterSettleAction(
      registry, robot, "settle_algae_l2",
      "Move superstructure to ALGAE_REEF_L2 and wait until settled",
      SuperstructureGoal::ALGAE_REEF_L2, ManipulatorCmd::INTAKE);
  RegisterSettleAction(
      registry, robot, "settle_algae_l3",
      "Move superstructure to ALGAE_REEF_L3 and wait until settled",
      SuperstructureGoal::ALGAE_REEF_L3, ManipulatorCmd::INTAKE);

  RegisterScoreAction(registry, robot, "score_coral_l1",
                      "Settle at CORAL_L1 and eject Coral",
                      SuperstructureGoal::CORAL_L1, ManipulatorCmd::EJECT,
                      ManipulatorCmd::IDLE);
  RegisterScoreAction(registry, robot, "score_coral_l2",
                      "Settle at CORAL_L2 and sleeve Coral onto L2 pipe",
                      SuperstructureGoal::CORAL_L2, ManipulatorCmd::EJECT,
                      ManipulatorCmd::IDLE);
  RegisterScoreAction(registry, robot, "score_coral_l3",
                      "Settle at CORAL_L3 and sleeve Coral onto L3 pipe",
                      SuperstructureGoal::CORAL_L3, ManipulatorCmd::EJECT,
                      ManipulatorCmd::IDLE);
  RegisterScoreAction(registry, robot, "score_coral_l4",
                      "Settle at CORAL_L4 and sleeve Coral onto L4 pipe",
                      SuperstructureGoal::CORAL_L4, ManipulatorCmd::EJECT,
                      ManipulatorCmd::IDLE);
  RegisterScoreAction(registry, robot, "score_algae_processor",
                      "Settle at ALGAE_PROCESSOR and eject Algae",
                      SuperstructureGoal::ALGAE_PROCESSOR, ManipulatorCmd::IDLE,
                      ManipulatorCmd::EJECT, /*require_level=*/false,
                      /*is_processor=*/true);
  RegisterScoreAction(registry, robot, "score_algae_barge",
                      "Settle at ALGAE_BARGE and eject Algae",
                      SuperstructureGoal::ALGAE_BARGE, ManipulatorCmd::IDLE,
                      ManipulatorCmd::EJECT);

  // Piece-acquisition actions.
  RegisterCollectCoralAction(registry, robot, "intake_coral_station",
                             "Intake Coral from Coral Station until detected",
                             SuperstructureGoal::CORAL_STATION);
  RegisterCollectCoralAction(registry, robot, "intake_coral_ground",
                             "Intake Coral from floor until detected",
                             SuperstructureGoal::CORAL_GROUND_INTAKE);
  RegisterCollectAlgaeAction(registry, robot, "strip_algae_l2",
                             "Strip Algae from Reef L2 pipes until detected",
                             SuperstructureGoal::ALGAE_REEF_L2);
  RegisterCollectAlgaeAction(registry, robot, "strip_algae_l3",
                             "Strip Algae from Reef L3 pipes until detected",
                             SuperstructureGoal::ALGAE_REEF_L3);
}

}  // namespace autonomous
