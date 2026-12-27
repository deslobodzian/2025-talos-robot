#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <sys/mman.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "autonomous/autonomous_test_support.h"
#include "frc/autonomous/progress.h"
#include "frc/pose_estimator/topics.h"
#include "main_processor/testing/node_binary_test_support.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/process/test_support.h"

namespace autonomous {
namespace {

using namespace std::chrono_literals;
namespace ds = talos::driver_station;

using frc::autonomous::kProgressObject;
using frc::autonomous::ProgressShmName;
using superstructure::ManipulatorCmd;
using superstructure::SuperstructureGoal;
using ::testing::ElementsAre;

// REQ-CONTRACT-01
TEST(AutonomousBinaryTest, DescribeIncludesStateAndTargetLanes) {
  const auto res = robot_testing::RunNodeFromEnv("--describe");
  EXPECT_EQ(res.status, 0) << res.output;
  EXPECT_NE(res.output.find("/autonomous/state"), std::string::npos);
  EXPECT_NE(res.output.find("/superstructure/target/auto"), std::string::npos);
  EXPECT_NE(res.output.find("/drivetrain/target/auto"), std::string::npos);
}

// REQ-RT-06
TEST_F(AutonomousTest, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  StartPose();
  Super(SuperstructureGoal::STOW, true);
  Mode(ds::kEnabled | ds::kAutonomous);

  talos::testing::AllocationProbe probe;
  probe.start();
  for (int i = 0; i < 20; ++i) {
    StartPose();
    Super(SuperstructureGoal::CORAL_L4, true);
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
}

// REQ-SAFE-33
TEST_F(AutonomousTest, DisabledRobotReleasesItsLanes) {
  ExpectReleased();
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_TRUE(Lane<drivetrain::ChassisTarget>("drivetrain").active);
  ASSERT_TRUE(
      Lane<superstructure::SuperstructureTarget>("superstructure").active);

  Mode(ds::kAutonomous);
  ExpectReleased();

  Mode(ds::kEnabled | ds::kTeleop);
  ExpectReleased();
}

// REQ-SAFE-33
TEST_F(AutonomousTest, DriverStationLossReleasesItsLanes) {
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_TRUE(Lane<drivetrain::ChassisTarget>("drivetrain").active);

  hw.stop_driver_station();
  sim.step(160ms);
  ExpectReleased();
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);
}

// REQ-SAFE-33
TEST_F(AutonomousTest, NewGenerationDisarms) {
  Select(2);  // preload_l4
  match_number_ = 10;
  Mode(0);
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  ASSERT_TRUE(Lane<drivetrain::ChassisTarget>("drivetrain").active);

  // A new FMS match number on a fresh DS generation disarms to IDLE and
  // releases all lanes until re-enabled.
  match_number_ = 11;
  Mode(0);
  EXPECT_EQ(Phase(), autonomous::Phase::IDLE);
  ExpectReleased();
}

// REQ-CONTRACT-18
TEST(AutonomousParametersTest, BadParameterFailsConstruction) {
  const struct {
    const char* key;
    const char* setting;
  } rows[] = {
      {"routines", "routines = []"},
      {"routines", "routines = [\"missing\"]"},
      {"routines", "routines = [\"none\", \"none\"]"},
      {"default_routine", "default_routine = \"missing\""},
      {"selection_port_index", "selection_port_index = 6"},
      {"selection_pov_index", "selection_pov_index = -1"},
      {"selection_next_deg", "selection_next_deg = 40"},
      {"spinup_timeout_s", "spinup_timeout_s = 0.0"},
      {"collect_timeout_s", "collect_timeout_s = -1.0"},
      {"eject_duration_us", "eject_duration_us = 0"},
      {"eject_tail_us", "eject_tail_us = 0"},
      {"processor_eject_tail_us", "processor_eject_tail_us = 0"},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(row.key);
    const std::string toml =
        "[robot]\nname = \"bad_auto\"\nperiod_us = 20000\n"
        "command_timeout_us = 100000\n"
        "[field]\nlength_m = 17.548\nwidth_m = 8.052\n"
        "[subsystems.autonomous]\nperiod_us = 20000\n" +
        std::string{row.setting} + "\n";
    EXPECT_THROW(
        {
          talos::testing::Sim bad_sim = talos::testing::Sim::FromToml(toml);
          bad_sim.add<Autonomous>("autonomous");
        },
        std::invalid_argument);
  }
}

// REQ-SAFE-33
TEST_F(AutonomousTest, DisabledOnlySelectionViaPovAndSelectTopic) {
  // Default routine is preload_l4 (index 2).
  EXPECT_EQ(Routine(), 2u);

  // Disabled POV cycling wraps across all 6 routines (0..5).
  Pov(-1);
  Pov(90);
  EXPECT_EQ(Routine(), 3u);
  Pov(-1);
  Pov(90);
  EXPECT_EQ(Routine(), 4u);
  Pov(-1);
  Pov(90);
  EXPECT_EQ(Routine(), 5u);
  Pov(-1);
  Pov(90);
  EXPECT_EQ(Routine(), 0u);
  Pov(-1);
  Pov(270);
  EXPECT_EQ(Routine(), 5u);
  Pov(-1);

  // Disabled /autonomous/command/select with seed_pose publishes PoseSeed.
  sim.publish(topics::kSelect, AutonomousSelect{1, 1u, true});
  sim.step(kAutoPeriod);
  EXPECT_EQ(Routine(), 1u);
  const auto seed =
      sim.latest<pose_estimator::PoseSeed>(pose_estimator::topics::kSeed);
  ASSERT_TRUE(seed.has_value());
  EXPECT_DOUBLE_EQ(seed->x_m(), kStartXM);
  EXPECT_DOUBLE_EQ(seed->y_m(), kStartYM);
  EXPECT_NEAR(seed->yaw_rad(), kStartYawRad, 1e-6);
  EXPECT_TRUE(seed->alliance_flip());

  // Out-of-range selection is ignored fail-closed.
  sim.publish(topics::kSelect, AutonomousSelect{99, 2u, false});
  sim.step(kAutoPeriod);
  EXPECT_EQ(Routine(), 1u);

  // While enabled in autonomous, selection commands and POV are ignored.
  StartPose();
  Mode(ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);
  sim.publish(topics::kSelect, AutonomousSelect{0, 3u, false});
  Pov(90, ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(Routine(), 1u);
}

// REQ-SAFE-34
TEST_F(AutonomousTest, RefusesArmOutsideStartPoseAndStopsOnInvalidOrStalePose) {
  Select(1);  // taxi
  Pose(0.274, kStartYM, kStartYawRad);
  sim.step(kAutoPeriod);
  EXPECT_TRUE(Status().alert_warning_start_pose_mismatch());

  Mode(ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(Phase(), autonomous::Phase::IDLE);
  EXPECT_TRUE(Status().alert_warning_start_pose_mismatch());
  ExpectReleased();

  // Re-arming inside start tolerance clears alert and begins driving.
  Mode(0);
  StartPose();
  sim.step(kAutoPeriod);
  EXPECT_FALSE(Status().alert_warning_start_pose_mismatch());
  Mode(ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_TRUE(Lane<drivetrain::ChassisTarget>("drivetrain").active);

  // Invalid pose immediately stops drive lane.
  Pose(kStartXM, kStartYM, kStartYawRad, /*valid=*/false, /*localized=*/true);
  sim.step(kAutoPeriod);
  ExpectReleased();

  // Valid again resumes drive.
  Pose(1.974, kStartYM, kStartYawRad, /*valid=*/true, /*localized=*/true);
  sim.step(kAutoPeriod);
  EXPECT_TRUE(Lane<drivetrain::ChassisTarget>("drivetrain").active);

  // Stale pose (> command_timeout_us) stops drive lane.
  sim.step(200ms);
  ExpectReleased();
}

// REQ-DEV-27
TEST_F(AutonomousTest, TaxiTracksPathAndSettlesInHold) {
  Select(1);  // taxi
  double x = kStartXM;
  double y = kStartYM;
  double yaw = kStartYawRad;
  Pose(x, y, yaw);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  constexpr double kDtS = 0.005;
  for (int i = 0; i < 600 && Phase() == autonomous::Phase::DRIVE; ++i) {
    const auto cmd = Drive();
    EXPECT_NEAR(y, kStartYM, 0.10);
    // ChassisTarget is robot-frame; rotate by yaw into field frame.
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    x += (cmd.vx_mps() * c - cmd.vy_mps() * s) * kDtS;
    y += (cmd.vx_mps() * s + cmd.vy_mps() * c) * kDtS;
    yaw += cmd.omega_radps() * kDtS;
    Pose(x, y, yaw, true, true, cmd.vx_mps());
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  EXPECT_NEAR(x, kTaxiXM, 0.06);
  EXPECT_NEAR(y, kStartYM, 0.06);
  ExpectReleased();
}

// REQ-R4, REQ-SAFE-33
TEST_F(AutonomousTest, SendsAtALiveInput) {
  Select(2);  // preload_l4
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::IDLE);

  const std::uint16_t approach_step = StepIndex();
  for (int i = 0; i < 20 && StepIndex() == approach_step; ++i) {
    Pose(kReefApproachXM, kBranchAYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  ASSERT_NE(StepIndex(), approach_step);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::IDLE);

  Super(SuperstructureGoal::CORAL_L4, false, /*has_coral=*/true);
  for (int i = 0; i < 20 && Phase() == autonomous::Phase::DRIVE; ++i) {
    Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::SPINUP);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::IDLE);

  // The chassis is level for release_level_s (100 ms) while the arm is still
  // moving.
  for (int i = 0; i < 22; ++i) {
    Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
  sim.step(kAutoPeriod);
  EXPECT_EQ(Phase(), autonomous::Phase::FEED);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::EJECT);

  for (int i = 0; i < 100 && Phase() == autonomous::Phase::FEED; ++i) {
    Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);

  for (int i = 0; i < 20 && Phase() == autonomous::Phase::DRIVE; ++i) {
    Pose(kReefApproachXM, kBranchAYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::STOW);
  Super(SuperstructureGoal::STOW, true);
  sim.step(kAutoPeriod);
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  ExpectReleased();
}

// REQ-R4: once the Coral clears the claw during score_coral_l4, scoring
// finishes after eject_tail_us instead of waiting out the full
// eject_duration_us cap.
TEST_F(AutonomousTest, ScoreCoralFinishesEarlyAfterClearTail) {
  Select(2);  // preload_l4
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);

  const auto reach_step = [&](double x_m) {
    const std::uint16_t step = StepIndex();
    for (int i = 0; i < 30 && StepIndex() == step; ++i) {
      Pose(x_m, kBranchAYM, kStartYawRad);
      Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
      sim.step(kAutoPeriod);
    }
    ASSERT_NE(StepIndex(), step);
  };
  reach_step(kReefApproachXM);
  reach_step(kReefScoreXM);
  for (int i = 0; i < 30 && Phase() != autonomous::Phase::FEED; ++i) {
    Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
    sim.step(kAutoPeriod);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::FEED);

  // Piece clears after 4 ticks (20 ms); score finishes ~100 ms later, well
  // before the 450 ms eject_duration_us cap.
  int feed_ticks = 0;
  for (int i = 0; i < 4; ++i) {
    Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
    sim.step(kAutoPeriod);
    ++feed_ticks;
  }
  EXPECT_EQ(Phase(), autonomous::Phase::FEED);
  for (int i = 0; i < 40 && Phase() == autonomous::Phase::FEED; ++i) {
    Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/false);
    sim.step(kAutoPeriod);
    ++feed_ticks;
  }
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_GE(feed_ticks, 22);
  EXPECT_LT(feed_ticks, 40);
}

// REQ-R4: IntakeController clears stall-based has_algae_ on tick 0 of eject,
// so score_algae_barge ignores !has_algae() and runs the full eject_duration_us
// rather than cutting off early at eject_tail_us or processor_eject_tail_us.
TEST(AutonomousBargeScoreTest, ScoreAlgaeBargeRunsFullEjectDuration) {
  ::shm_unlink(ProgressShmName(kProgressObject).c_str());
  const std::string toml = R"(
[robot]
name = "barge_score_test"
period_us = 5000
command_timeout_us = 100000
[field]
length_m = 17.548
width_m = 8.052
[subsystems.autonomous]
period_us = 5000
routines = ["barge_only"]
default_routine = "barge_only"
eject_duration_us = 450000
eject_tail_us = 100000
processor_eject_tail_us = 260000
max_release_tilt_rad = 0.005
release_level_s = 0.1
[subsystems.autonomous.routine.barge_only]
start_x_m = 1.6241
start_y_m = 0.0
start_yaw_rad = 0.0
steps = ["do score_algae_barge"]
)";
  talos::testing::Sim barge_sim = talos::testing::Sim::FromToml(toml);
  barge_sim.add<Autonomous>("autonomous");
  talos::testing::SimHardware barge_hw{barge_sim};
  auto set_mode = [&](unsigned flags) {
    auto packet = talos::testing::DsPacket(flags);
    packet.fms.alliance = ds::Alliance::kBlue;
    barge_hw.set_driver_station(packet);
    barge_sim.step(kDsPeriod);
  };
  auto phase = [&]() {
    return barge_sim.latest<AutonomousState>(topics::kState)->phase();
  };

  set_mode(0);
  PublishPose(barge_sim, kStartXM, kStartYM, kStartYawRad);
  PublishAttitude(barge_sim, 0.0);
  PublishSuperstructure(barge_sim, SuperstructureGoal::ALGAE_BARGE,
                        /*at_goal=*/true, /*has_coral=*/false,
                        /*has_algae=*/false);
  set_mode(ds::kEnabled | ds::kAutonomous);

  // Wait for release_level_s (100 ms) so score_algae_barge enters FEED.
  for (int i = 0; i < 30 && phase() != autonomous::Phase::FEED; ++i) {
    PublishPose(barge_sim, kStartXM, kStartYM, kStartYawRad);
    PublishAttitude(barge_sim, 0.0);
    PublishSuperstructure(barge_sim, SuperstructureGoal::ALGAE_BARGE,
                          /*at_goal=*/true, /*has_coral=*/false,
                          /*has_algae=*/false);
    barge_sim.step(kAutoPeriod);
  }
  ASSERT_EQ(phase(), autonomous::Phase::FEED);

  // Even with has_algae=false, Barge must stay in FEED well past both
  // eject_tail_us (100 ms) and processor_eject_tail_us (260 ms).
  int feed_ticks = 0;
  for (int i = 0; i < 120 && phase() == autonomous::Phase::FEED; ++i) {
    PublishPose(barge_sim, kStartXM, kStartYM, kStartYawRad);
    PublishAttitude(barge_sim, 0.0);
    PublishSuperstructure(barge_sim, SuperstructureGoal::ALGAE_BARGE,
                          /*at_goal=*/true, /*has_coral=*/false,
                          /*has_algae=*/false);
    barge_sim.step(kAutoPeriod);
    ++feed_ticks;
  }
  EXPECT_EQ(phase(), autonomous::Phase::HOLD);
  EXPECT_GE(feed_ticks, 85);   // >= 425 ms (full 450 ms eject_duration_us)
  EXPECT_LE(feed_ticks, 95);
}

// REQ-SAFE-33
TEST_F(AutonomousTest, NoneRoutineEntersHoldImmediatelyAndReleasesLanes) {
  Select(0);  // none
  StartPose();
  Mode(ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  ExpectReleased();
}

// REQ-R4: a chassis still rocking from its stop swings the claw at L4 by
// centimetres, enough to jam the Coral on the outside of the branch. A release
// waits for it to be level, and once started runs to its end.
TEST_F(AutonomousTest, ReleaseWaitsForALevelChassis) {
  constexpr double kRockingRad = 0.035;
  Select(2);  // preload_l4
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  const auto at = [&](double x_m, int ticks, autonomous::Phase until) {
    for (int i = 0; i < ticks && Phase() != until; ++i) {
      Pose(x_m, kBranchAYM, kStartYawRad);
      Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
      sim.step(kAutoPeriod);
    }
  };
  pitch_rad_ = kRockingRad;
  const std::uint16_t approach_step = StepIndex();
  for (int i = 0; i < 20 && StepIndex() == approach_step; ++i) {
    Pose(kReefApproachXM, kBranchAYM, kStartYawRad);
    Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
    sim.step(kAutoPeriod);
  }
  at(kReefScoreXM, 30, autonomous::Phase::SPINUP);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);

  // Level only in passing, between two swings (< 100 ms release_level_s).
  pitch_rad_ = 0.0;
  at(kReefScoreXM, 10, autonomous::Phase::FEED);
  pitch_rad_ = -kRockingRad;
  at(kReefScoreXM, 20, autonomous::Phase::FEED);
  EXPECT_EQ(Phase(), autonomous::Phase::SPINUP);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::IDLE);

  pitch_rad_ = 0.0;
  at(kReefScoreXM, 25, autonomous::Phase::FEED);
  ASSERT_EQ(Phase(), autonomous::Phase::FEED);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::EJECT);
  pitch_rad_ = kRockingRad;
  at(kReefScoreXM, 10, autonomous::Phase::DRIVE);
  EXPECT_EQ(Phase(), autonomous::Phase::FEED);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::EJECT);
}

// REQ-R4
TEST_F(AutonomousTest, ReefCoralCycleIntakesFromStationAndScoresSecondCoral) {
  Select(3);  // reef_coral_cycle
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  auto reach_step = [&](double x, double y, double yaw) {
    const std::uint16_t step = StepIndex();
    for (int i = 0; i < 25 && StepIndex() == step; ++i) {
      Pose(x, y, yaw);
      sim.step(kAutoPeriod);
    }
    ASSERT_NE(StepIndex(), step);
  };

  reach_step(kReefApproachXM, kBranchAYM, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);

  Super(SuperstructureGoal::CORAL_L4, false, true);
  reach_step(kReefScoreXM, kBranchAYM, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  for (int i = 0; i < 120 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::CORAL_L4, true, true);
    Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  // Backs out with the rollers still ejecting, stows, and lowers the claw to
  // the chute on the way.
  std::vector<SuperstructureGoal> goals;
  const auto record_goals = [&](double /*s_m*/) {
    const auto goal = SuperCmd().goal();
    if (goals.empty() || goals.back() != goal) goals.push_back(goal);
  };
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::EJECT);
  FollowPath("reef_a_to_station", /*red=*/false, record_goals);
  EXPECT_THAT(
      goals, ElementsAre(SuperstructureGoal::CORAL_L4, SuperstructureGoal::STOW,
                         SuperstructureGoal::CORAL_STATION));
  ASSERT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_STATION);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::INTAKE);

  Super(SuperstructureGoal::CORAL_STATION, true, /*has_coral=*/true);
  sim.step(kAutoPeriod);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  goals.clear();
  FollowPath("station_to_reef_b", /*red=*/false, record_goals);
  EXPECT_THAT(goals, ElementsAre(SuperstructureGoal::STOW,
                                 SuperstructureGoal::CORAL_L4));
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);

  Super(SuperstructureGoal::CORAL_L4, false, true);
  reach_step(kReefScoreXM, kBranchBYM, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  for (int i = 0; i < 120 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::CORAL_L4, true, true);
    Pose(kReefScoreXM, kBranchBYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::EJECT);
  for (int i = 0; i < 25 && Phase() == autonomous::Phase::DRIVE; ++i) {
    Pose(kReefApproachXM, kBranchBYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  ExpectReleased();
}

// REQ-R4
TEST_F(AutonomousTest, CoralAndAlgaeCycleCompletesOnRedAlliance) {
  Select(4);  // coral_and_algae_cycle
  StartPose(/*red=*/true);
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous, /*red=*/true);
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);

  auto flip_x = [](double x) { return -x; };
  auto flip_y = [](double y) { return -y; };
  auto flip_yaw = [](double yaw) { return yaw - std::numbers::pi; };

  auto reach_step = [&](double bx, double by, double byaw) {
    const std::uint16_t step = StepIndex();
    for (int i = 0; i < 25 && StepIndex() == step; ++i) {
      Pose(flip_x(bx), flip_y(by), flip_yaw(byaw));
      sim.step(kAutoPeriod);
    }
    ASSERT_NE(StepIndex(), step);
  };

  reach_step(kReefApproachXM, kBranchAYM, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);

  Super(SuperstructureGoal::CORAL_L4, false, true);
  reach_step(kReefScoreXM, kBranchAYM, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  for (int i = 0; i < 120 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::CORAL_L4, true, true);
    Pose(flip_x(kReefScoreXM), flip_y(kBranchAYM), flip_yaw(kStartYawRad));
    sim.step(kAutoPeriod);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  // Curved backoff straight off branch A while ejecting, then lowers to L2
  // Algae on the way.
  std::vector<SuperstructureGoal> algae_approach_goals;
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::EJECT);
  FollowPath("reef_a_to_algae_f3", /*red=*/true, [&](double /*s_m*/) {
    const auto goal = SuperCmd().goal();
    if (algae_approach_goals.empty() || algae_approach_goals.back() != goal) {
      algae_approach_goals.push_back(goal);
    }
  });
  EXPECT_THAT(algae_approach_goals,
              ElementsAre(SuperstructureGoal::CORAL_L4,
                          SuperstructureGoal::ALGAE_REEF_L2));
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  // The ball holds the robot short of the pose; only catching it ends the step.
  constexpr double kHeldOffM = 0.04;
  for (int i = 0; i < 10; ++i) {
    Pose(flip_x(kAlgaeXM - kHeldOffM), flip_y(kStartYM),
         flip_yaw(kStartYawRad));
    Super(SuperstructureGoal::ALGAE_REEF_L2, true, false);
    sim.step(kAutoPeriod);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::ALGAE_REEF_L2);
  EXPECT_EQ(SuperCmd().algae_cmd(), ManipulatorCmd::INTAKE);
  Super(SuperstructureGoal::ALGAE_REEF_L2, true, false, /*has_algae=*/true);
  sim.step(kAutoPeriod);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  std::vector<SuperstructureGoal> goals;
  FollowPath("algae_to_processor", /*red=*/true, [&](double /*s_m*/) {
    const auto cmd = SuperCmd();
    EXPECT_EQ(cmd.algae_cmd(), ManipulatorCmd::IDLE);
    if (goals.empty() || goals.back() != cmd.goal()) {
      goals.push_back(cmd.goal());
    }
  });
  // Floor-level Processor score skips the strict L4 tilt gate and finishes
  // after processor_eject_tail_us once Algae clears.
  pitch_rad_ = 0.035;
  Super(SuperstructureGoal::ALGAE_PROCESSOR, true, false, /*has_algae=*/false);
  Pose(flip_x(kProcessorXM), flip_y(kProcessorScoreYM),
       flip_yaw(kProcessorYawRad));
  sim.step(kAutoPeriod);
  EXPECT_EQ(Phase(), autonomous::Phase::FEED);
  EXPECT_EQ(SuperCmd().algae_cmd(), ManipulatorCmd::EJECT);
  int proc_ticks = 1;
  for (int i = 0; i < 90 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::ALGAE_PROCESSOR, true, false,
          /*has_algae=*/false);
    Pose(flip_x(kProcessorXM), flip_y(kProcessorScoreYM),
         flip_yaw(kProcessorYawRad));
    sim.step(kAutoPeriod);
    ++proc_ticks;
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_LT(proc_ticks, 70);  // finishes at ~260 ms, before 450 ms cap
  pitch_rad_ = 0.0;
  for (int i = 0; i < 25 && Phase() == autonomous::Phase::DRIVE; ++i) {
    Pose(flip_x(kProcessorXM), flip_y(kProcessorApproachYM),
         flip_yaw(kProcessorYawRad));
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  ExpectReleased();
}

// REQ-R4: the claw knocks the Coral over with its rollers off, backs away while
// lowering behind it, and stays down past mark_1_backoff until clear of the
// Algae.
TEST_F(AutonomousTest, GroundCoralCycleKnocksOverThenIntakesFromTheMark) {
  Select(5);  // ground_coral_cycle
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  const auto reach_step = [&](double x, double y, double yaw) {
    const std::uint16_t step = StepIndex();
    for (int i = 0; i < 25 && StepIndex() == step; ++i) {
      Pose(x, y, yaw);
      sim.step(kAutoPeriod);
    }
    ASSERT_NE(StepIndex(), step);
  };
  const auto score = [&](double approach_x, double approach_y, double x,
                         double y, double yaw) {
    reach_step(approach_x, approach_y, yaw);
    ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
    Super(SuperstructureGoal::CORAL_L4, false, true);
    reach_step(x, y, yaw);
    ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
    for (int i = 0; i < 120 && Phase() != autonomous::Phase::DRIVE; ++i) {
      Super(SuperstructureGoal::CORAL_L4, true, true);
      Pose(x, y, yaw);
      sim.step(kAutoPeriod);
    }
    ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  };
  score(kReefApproachXM, kBranchAYM, kReefScoreXM, kBranchAYM, kStartYawRad);
  if (HasFatalFailure()) return;

  Super(SuperstructureGoal::STOW, true, /*has_coral=*/false);
  std::vector<std::pair<SuperstructureGoal, ManipulatorCmd>> events;
  FollowPath("reef_a_to_mark_1", /*red=*/false, [&](double s_m) {
    const auto cmd = SuperCmd();
    const std::pair<SuperstructureGoal, ManipulatorCmd> entry{cmd.goal(),
                                                              cmd.coral_cmd()};
    if (events.empty() || events.back() != entry) {
      events.push_back(entry);
    }
    // The knock comes with the claw up well before the interior stop, and
    // lowers during the 20 cm reversal leg.
    constexpr double kClawUpByM = 4.0;
    constexpr double kPunchStopM = 6.15;
    if (s_m >= kClawUpByM && s_m < kPunchStopM) {
      EXPECT_EQ(cmd.goal(), SuperstructureGoal::MARK_PUNCH);
      EXPECT_EQ(cmd.coral_cmd(), ManipulatorCmd::IDLE);
    }
  });
  EXPECT_THAT(
      events,
      ElementsAre(
          std::pair{SuperstructureGoal::CORAL_L4, ManipulatorCmd::EJECT},
          std::pair{SuperstructureGoal::STOW, ManipulatorCmd::IDLE},
          std::pair{SuperstructureGoal::MARK_PUNCH, ManipulatorCmd::IDLE},
          std::pair{SuperstructureGoal::CORAL_GROUND_INTAKE,
                    ManipulatorCmd::INTAKE}));
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  const auto hold_at = [&](double x) {
    for (int i = 0; i < 4; ++i) {
      Pose(x, kMarkYM, kStartYawRad);
      sim.step(kAutoPeriod);
    }
  };
  hold_at(kMarkClearXM);
  EXPECT_GT(Drive().vx_mps(), 0.0);

  // It turns back onto mark_1_to_reef_kl as soon as it has the Coral, keeping
  // the claw down until past mark_1_backoff (x = 7.20 m) and then raising to
  // L4 on the move.
  Super(SuperstructureGoal::CORAL_GROUND_INTAKE, true, /*has_coral=*/true);
  hold_at(kMarkBackoffXM + 0.2);
  EXPECT_LT(Drive().vx_mps(), 0.0);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_GROUND_INTAKE);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::IDLE);  // no lift yet

  std::vector<SuperstructureGoal> return_goals;
  FollowPath("mark_1_to_reef_kl", /*red=*/false, [&](double /*s_m*/) {
    const auto goal = SuperCmd().goal();
    if (return_goals.empty() || return_goals.back() != goal) {
      return_goals.push_back(goal);
    }
  });
  EXPECT_THAT(return_goals, ElementsAre(SuperstructureGoal::CORAL_GROUND_INTAKE,
                                        SuperstructureGoal::CORAL_L4));
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  Super(SuperstructureGoal::CORAL_L4, false, true);
  reach_step(kReefKlXM, kReefKlYM, kReefKlYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  for (int i = 0; i < 120 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::CORAL_L4, true, true);
    Pose(kReefKlXM, kReefKlYM, kReefKlYawRad);
    sim.step(kAutoPeriod);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  for (int i = 0; i < 25 && Phase() == autonomous::Phase::DRIVE; ++i) {
    Pose(kReefKlApproachXM, kReefKlApproachYM, kReefKlYawRad);
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  ExpectReleased();
}

// REQ-SAFE-33
TEST(AutonomousLifecycleTest, RestartInSameMatchResumesEjectWithoutRefiring) {
  talos::testing::ScopedTempDir output;
  ::shm_unlink(ProgressShmName(kProgressObject).c_str());
  {
    Life first{output.path(), "1"};
    first.Mode(0, 14);
    first.Pose();
    first.Super(SuperstructureGoal::STOW, true, true);
    first.Mode(ds::kEnabled | ds::kAutonomous, 14);
    for (int i = 0; i < 15 && first.Phase() == autonomous::Phase::DRIVE; ++i) {
      first.Pose(kReefApproachXM, kBranchAYM, kStartYawRad);
      first.Step(kAutoPeriod);
    }
    first.Super(SuperstructureGoal::CORAL_L4, false, true);
    for (int i = 0; i < 15 && first.Phase() == autonomous::Phase::DRIVE; ++i) {
      first.Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
      first.Step(kAutoPeriod);
    }
    ASSERT_EQ(first.Phase(), autonomous::Phase::SPINUP);
    for (int i = 0; i < 50; ++i) {
      first.Super(SuperstructureGoal::CORAL_L4, true, true);
      first.Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
      first.Step(kAutoPeriod);
    }
    ASSERT_EQ(first.Phase(), autonomous::Phase::FEED);
  }

  Life second{output.path(), "2"};
  second.Step(1s);
  EXPECT_FALSE(second.AnyLaneActive());
  second.Mode(0, 14);
  EXPECT_EQ(second.Phase(), autonomous::Phase::FEED);
  second.Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
  second.Mode(ds::kEnabled | ds::kAutonomous, 14);
  for (int i = 0; i < 80 && second.Phase() != autonomous::Phase::DRIVE; ++i) {
    second.Super(SuperstructureGoal::CORAL_L4, true, true);
    second.Pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    second.Step(kAutoPeriod);
  }
  EXPECT_EQ(second.Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(second.SuperLane().message.goal(), SuperstructureGoal::CORAL_L4);
}

// Drives `reef_coral_cycle` up to the start of `mpcc reef_a_to_station`, then
// runs `ticks` ticks from rest while invoking `publish_super(tick)` before each
// step, returning the commanded linear speed on the final tick.
double ProbeMpccStartSpeedMps(
    int ticks,
    const std::function<void(talos::testing::Sim&, int)>& publish_super) {
  ::shm_unlink(ProgressShmName(kProgressObject).c_str());
  talos::testing::Sim sim{Runfile("TALOS_TEST_CONFIG")};
  sim.add<Autonomous>("autonomous");
  talos::testing::SimHardware hw{sim};
  auto set_mode = [&](unsigned flags) {
    auto packet = talos::testing::DsPacket(flags);
    packet.fms.alliance = ds::Alliance::kBlue;
    hw.set_driver_station(packet);
    sim.step(kDsPeriod);
  };
  auto pov = [&](int angle) {
    auto packet = talos::testing::DsPacket(0);
    packet.joysticks[0].connected = true;
    packet.joysticks[0].pov_count = 1;
    packet.joysticks[0].povs[0] = static_cast<std::int16_t>(angle);
    hw.set_driver_station(packet);
    sim.step(kDsPeriod);
  };
  auto phase = [&]() {
    return sim.latest<AutonomousState>(topics::kState)->phase();
  };
  auto step_idx = [&]() {
    return sim.latest<AutonomousState>(topics::kState)->step_index();
  };
  auto pose = [&](double x, double y, double yaw) {
    PublishPose(sim, x, y, yaw);
    PublishAttitude(sim, 0.0);
  };

  set_mode(0);
  // Default routine is preload_l4 (2); step once to reef_coral_cycle (3).
  pov(-1);
  pov(90);
  pov(-1);
  EXPECT_EQ(sim.latest<AutonomousState>(topics::kState)->routine_index(), 3u);

  pose(kStartXM, kStartYM, kStartYawRad);
  PublishSuperstructure(sim, SuperstructureGoal::STOW, true, /*has_coral=*/true,
                        /*has_algae=*/false, /*enabled=*/true,
                        /*max_stable_accel_mps2=*/4.5);
  set_mode(ds::kEnabled | ds::kAutonomous);

  auto reach_step = [&](double x, double y, double yaw) {
    const std::uint16_t s = step_idx();
    for (int i = 0; i < 25 && step_idx() == s; ++i) {
      pose(x, y, yaw);
      sim.step(kAutoPeriod);
    }
  };
  reach_step(kReefApproachXM, kBranchAYM, kStartYawRad);
  PublishSuperstructure(sim, SuperstructureGoal::CORAL_L4, false, true, false,
                        true, 4.5);
  reach_step(kReefScoreXM, kBranchAYM, kStartYawRad);
  for (int i = 0; i < 120 && phase() != autonomous::Phase::DRIVE; ++i) {
    PublishSuperstructure(sim, SuperstructureGoal::CORAL_L4, true, true, false,
                          true, 4.5);
    pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  EXPECT_EQ(phase(), autonomous::Phase::DRIVE);

  for (int tick = 0; tick < ticks; ++tick) {
    publish_super(sim, tick);
    pose(kReefScoreXM, kBranchAYM, kStartYawRad);
    sim.step(kAutoPeriod);
  }
  const auto lane =
      sim.latest<talos::TargetEnvelope<drivetrain::ChassisTarget>>(
          "/drivetrain/target/auto");
  EXPECT_TRUE(lane.has_value() && lane->active);
  return lane.has_value()
             ? std::hypot(lane->message.vx_mps(), lane->message.vy_mps())
             : 0.0;
}

// REQ-R4: live max_stable_accel_mps2 from /superstructure/state constrains MPCC
// path acceleration (including down to minimal floor for unstable poses and up
// to path_max_linear_accel_mps2 when the arm is low).
TEST(AutonomousStableAccelTest, LiveSuperstructureAccelFlowsIntoMpcc) {
  constexpr int kTicks = 8;  // 40 ms at 200 Hz
  const auto with_accel = [&](double accel_mps2) {
    return ProbeMpccStartSpeedMps(
        kTicks, [accel_mps2](talos::testing::Sim& sim, int) {
          PublishSuperstructure(sim, SuperstructureGoal::CORAL_L4, true, false,
                                false, /*enabled=*/true, accel_mps2);
        });
  };

  const double unstable_mps = with_accel(0.1);
  const double constrained_mps = with_accel(1.5);
  const double default_mps = with_accel(4.5);
  const double low_arm_mps = with_accel(8.0);

  EXPECT_GT(unstable_mps, 0.0);
  EXPECT_LT(unstable_mps, constrained_mps);
  EXPECT_LT(constrained_mps, default_mps);
  EXPECT_LT(default_mps, low_arm_mps);
}

// REQ-R4, REQ-SAFE-50: stale, disabled, NaN, or <= 0 max_stable_accel_mps2
// fails closed to max_linear_accel_mps2 (4.5 m/s^2).
TEST(AutonomousStableAccelTest,
     InvalidOrStaleSuperstructureFallsBackToDefault) {
  constexpr int kTicks = 8;  // 40 ms at 200 Hz
  const auto with_state = [&](bool enabled, double accel_mps2) {
    return ProbeMpccStartSpeedMps(
        kTicks, [enabled, accel_mps2](talos::testing::Sim& sim, int) {
          PublishSuperstructure(sim, SuperstructureGoal::CORAL_L4, true, false,
                                false, enabled, accel_mps2);
        });
  };

  const double fallback_ref_mps = with_state(/*enabled=*/true, 4.5);
  const double constrained_mps = with_state(/*enabled=*/true, 1.5);
  const double low_arm_mps = with_state(/*enabled=*/true, 8.0);
  ASSERT_LT(constrained_mps, fallback_ref_mps);
  ASSERT_LT(fallback_ref_mps, low_arm_mps);

  // Zero (unknown sentinel), negative, NaN, and disabled states all match the
  // 4.5 m/s^2 default fallback.
  EXPECT_DOUBLE_EQ(with_state(/*enabled=*/true, 0.0), fallback_ref_mps);
  EXPECT_DOUBLE_EQ(with_state(/*enabled=*/true, -2.0), fallback_ref_mps);
  EXPECT_DOUBLE_EQ(
      with_state(/*enabled=*/true, std::numeric_limits<double>::quiet_NaN()),
      fallback_ref_mps);
  EXPECT_DOUBLE_EQ(with_state(/*enabled=*/false, 1.5), fallback_ref_mps);
  EXPECT_DOUBLE_EQ(with_state(/*enabled=*/false, 8.0), fallback_ref_mps);

  // Stale /superstructure/state (> 100 ms command_timeout_us) falls back from a
  // previously published 8.0 m/s^2 limit down to 4.5 m/s^2.
  constexpr int kStaleTicks = 28;  // 140 ms > 100 ms timeout
  const double stale_mps = ProbeMpccStartSpeedMps(
      kStaleTicks, [](talos::testing::Sim& sim, int tick) {
        if (tick == 0) {
          PublishSuperstructure(sim, SuperstructureGoal::CORAL_L4, true, false,
                                false, /*enabled=*/true, 8.0);
        }
      });
  const double fresh_low_arm_mps =
      ProbeMpccStartSpeedMps(kStaleTicks, [](talos::testing::Sim& sim, int) {
        PublishSuperstructure(sim, SuperstructureGoal::CORAL_L4, true, false,
                              false, /*enabled=*/true, 8.0);
      });
  const double fresh_fallback_mps =
      ProbeMpccStartSpeedMps(kStaleTicks, [](talos::testing::Sim& sim, int) {
        PublishSuperstructure(sim, SuperstructureGoal::CORAL_L4, true, false,
                              false, /*enabled=*/true, 4.5);
      });
  EXPECT_LT(stale_mps, fresh_low_arm_mps);
  EXPECT_NEAR(stale_mps, fresh_fallback_mps, 1e-3);
}

}  // namespace
}  // namespace autonomous
