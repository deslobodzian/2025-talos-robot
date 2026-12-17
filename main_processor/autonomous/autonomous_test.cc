#include <gtest/gtest.h>
#include <sys/mman.h>

#include <chrono>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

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
  for (int i = 0; i < 10; ++i) {
    StartPose();
    Super(SuperstructureGoal::CORAL_L4, true);
    sim.step(20ms);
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
  Select(2); // preload_l4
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
    const char *key;
    const char *setting;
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
  };
  for (const auto &row : rows) {
    SCOPED_TRACE(row.key);
    const std::string toml = "[robot]\nname = \"bad_auto\"\nperiod_us = 20000\n"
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

  // Disabled POV cycling wraps across all 5 routines (0..4).
  Pov(-1);
  Pov(90);
  EXPECT_EQ(Routine(), 3u);
  Pov(-1);
  Pov(90);
  EXPECT_EQ(Routine(), 4u);
  Pov(-1);
  Pov(90);
  EXPECT_EQ(Routine(), 0u);
  Pov(-1);
  Pov(270);
  EXPECT_EQ(Routine(), 4u);
  Pov(-1);

  // Disabled /autonomous/command/select with seed_pose publishes PoseSeed.
  sim.publish(topics::kSelect, AutonomousSelect{1, 1u, true});
  sim.step(20ms);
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
  sim.step(20ms);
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
  Select(1); // taxi
  Pose(8.50, kStartYM, kStartYawRad);
  sim.step(20ms);
  EXPECT_TRUE(Status().alert_warning_start_pose_mismatch());

  Mode(ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(Phase(), autonomous::Phase::IDLE);
  EXPECT_TRUE(Status().alert_warning_start_pose_mismatch());
  ExpectReleased();

  // Re-arming inside start tolerance clears alert and begins driving.
  Mode(0);
  StartPose();
  sim.step(20ms);
  EXPECT_FALSE(Status().alert_warning_start_pose_mismatch());
  Mode(ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_TRUE(Lane<drivetrain::ChassisTarget>("drivetrain").active);

  // Invalid pose immediately stops drive lane.
  Pose(kStartXM, kStartYM, kStartYawRad, /*valid=*/false, /*localized=*/true);
  sim.step(20ms);
  ExpectReleased();

  // Valid again resumes drive.
  Pose(6.80, kStartYM, kStartYawRad, /*valid=*/true, /*localized=*/true);
  sim.step(20ms);
  EXPECT_TRUE(Lane<drivetrain::ChassisTarget>("drivetrain").active);

  // Stale pose (> command_timeout_us) stops drive lane.
  sim.step(200ms);
  ExpectReleased();
}

// REQ-DEV-27
TEST_F(AutonomousTest, TaxiTracksPathAndSettlesInHold) {
  Select(1); // taxi: (7.15, 4.026, pi) -> (5.80, 4.026, pi)
  double x = kStartXM;
  double y = kStartYM;
  double yaw = kStartYawRad;
  Pose(x, y, yaw);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  for (int i = 0; i < 150 && Phase() == autonomous::Phase::DRIVE; ++i) {
    const auto cmd = Drive();
    EXPECT_NEAR(y, kStartYM, 0.10);
    // ChassisTarget is robot-frame; rotate by yaw into field frame.
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    x += (cmd.vx_mps() * c - cmd.vy_mps() * s) * 0.02;
    y += (cmd.vx_mps() * s + cmd.vy_mps() * c) * 0.02;
    yaw += cmd.omega_radps() * 0.02;
    Pose(x, y, yaw, true, true, cmd.vx_mps());
    sim.step(20ms);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  EXPECT_NEAR(x, 5.80, 0.06);
  EXPECT_NEAR(y, kStartYM, 0.06);
  ExpectReleased();
}

// REQ-R4, REQ-SAFE-33
TEST_F(AutonomousTest, SendsAtALiveInput) {
  Select(2); // preload_l4
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/false, false,
        /*has_funnel_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::IDLE);

  for (int i = 0; i < 10 && Phase() == autonomous::Phase::DRIVE; ++i) {
    Pose(6.25, 3.861, kStartYawRad);
    sim.step(20ms);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::IDLE);

  Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
  sim.step(20ms);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  Super(SuperstructureGoal::CORAL_L4, false, /*has_coral=*/true);
  for (int i = 0; i < 10 && Phase() == autonomous::Phase::DRIVE; ++i) {
    Pose(5.79, 3.861, kStartYawRad);
    sim.step(20ms);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::SPINUP);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::IDLE);

  Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
  sim.step(20ms);
  EXPECT_EQ(Phase(), autonomous::Phase::FEED);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::EJECT);

  for (int i = 0; i < 25 && Phase() == autonomous::Phase::FEED; ++i) {
    Pose(5.79, 3.861, kStartYawRad);
    Super(SuperstructureGoal::CORAL_L4, true, /*has_coral=*/true);
    sim.step(20ms);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);

  for (int i = 0; i < 10 && Phase() == autonomous::Phase::DRIVE; ++i) {
    Pose(6.20, 3.861, kStartYawRad);
    sim.step(20ms);
  }
  EXPECT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::STOW);
  Super(SuperstructureGoal::STOW, true);
  sim.step(20ms);
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  ExpectReleased();
}

// REQ-SAFE-33
TEST_F(AutonomousTest, NoneRoutineEntersHoldImmediatelyAndReleasesLanes) {
  Select(0); // none
  StartPose();
  Mode(ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  ExpectReleased();
}

// REQ-R4
TEST_F(AutonomousTest, ReefCoralCycleIntakesFromStationAndScoresSecondCoral) {
  Select(3); // reef_coral_cycle
  StartPose();
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  auto reach = [&](double x, double y, double yaw) {
    for (int i = 0; i < 10 && Phase() == autonomous::Phase::DRIVE; ++i) {
      Pose(x, y, yaw);
      sim.step(20ms);
    }
  };

  reach(6.25, 3.861, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  Super(SuperstructureGoal::CORAL_L4, true, true);
  sim.step(20ms);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  Super(SuperstructureGoal::CORAL_L4, false, true);
  reach(5.79, 3.861, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  for (int i = 0; i < 26 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::CORAL_L4, true, true);
    Pose(5.79, 3.861, kStartYawRad);
    sim.step(20ms);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  reach(6.20, 3.861, kStartYawRad);
  reach(5.45, 2.25, 0.942478);
  reach(1.15, 1.06, 0.942478);
  ASSERT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_STATION);
  EXPECT_EQ(SuperCmd().coral_cmd(), ManipulatorCmd::INTAKE);

  Super(SuperstructureGoal::CORAL_STATION, true, /*has_coral=*/true);
  sim.step(20ms);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  reach(5.45, 2.25, 0.942478);
  reach(6.25, 4.191, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  Super(SuperstructureGoal::CORAL_L4, true, true);
  sim.step(20ms);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  Super(SuperstructureGoal::CORAL_L4, false, true);
  reach(5.79, 4.191, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  for (int i = 0; i < 26 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::CORAL_L4, true, true);
    Pose(5.79, 4.191, kStartYawRad);
    sim.step(20ms);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  reach(6.20, 4.191, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::STOW);
  Super(SuperstructureGoal::STOW, true);
  sim.step(20ms);
  EXPECT_EQ(Phase(), autonomous::Phase::HOLD);
  ExpectReleased();
}

// REQ-R4
TEST_F(AutonomousTest, CoralAndAlgaeCycleCompletesOnRedAlliance) {
  Select(4); // coral_and_algae_cycle
  StartPose(/*red=*/true);
  Super(SuperstructureGoal::STOW, true, /*has_coral=*/true);
  Mode(ds::kEnabled | ds::kAutonomous, /*red=*/true);
  EXPECT_EQ(Phase(), autonomous::Phase::DRIVE);

  auto flip_x = [](double x) { return kFieldLengthM - x; };
  auto flip_y = [](double y) { return kFieldWidthM - y; };
  auto flip_yaw = [](double yaw) { return yaw - std::numbers::pi; };

  auto reach = [&](double bx, double by, double byaw) {
    for (int i = 0; i < 10 && Phase() == autonomous::Phase::DRIVE; ++i) {
      Pose(flip_x(bx), flip_y(by), flip_yaw(byaw));
      sim.step(20ms);
    }
  };

  reach(6.25, 3.861, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::CORAL_L4);
  Super(SuperstructureGoal::CORAL_L4, true, true);
  sim.step(20ms);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  Super(SuperstructureGoal::CORAL_L4, false, true);
  reach(5.79, 3.861, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  for (int i = 0; i < 26 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::CORAL_L4, true, true);
    Pose(flip_x(5.79), flip_y(3.861), flip_yaw(kStartYawRad));
    sim.step(20ms);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  reach(6.25, 4.026, kStartYawRad);
  reach(5.79, 4.026, kStartYawRad);
  ASSERT_EQ(Phase(), autonomous::Phase::RUNNING);
  EXPECT_EQ(SuperCmd().goal(), SuperstructureGoal::ALGAE_REEF_L3);
  EXPECT_EQ(SuperCmd().algae_cmd(), ManipulatorCmd::INTAKE);
  Super(SuperstructureGoal::ALGAE_REEF_L3, true, false, /*has_algae=*/true);
  sim.step(20ms);
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);

  reach(6.35, 4.026, kStartYawRad);
  reach(5.988, 1.15, -std::numbers::pi / 2.0);
  reach(5.988, 0.55, -std::numbers::pi / 2.0);
  ASSERT_EQ(Phase(), autonomous::Phase::SPINUP);
  for (int i = 0; i < 26 && Phase() != autonomous::Phase::DRIVE; ++i) {
    Super(SuperstructureGoal::ALGAE_PROCESSOR, true, false, true);
    Pose(flip_x(5.988), flip_y(0.55), flip_yaw(-std::numbers::pi / 2.0));
    sim.step(20ms);
  }
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  reach(5.988, 1.10, -std::numbers::pi / 2.0);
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
    for (int i = 0; i < 5 && first.Phase() == autonomous::Phase::DRIVE; ++i) {
      first.Pose(6.25, 3.861, kStartYawRad);
      first.Step(20ms);
    }
    ASSERT_EQ(first.Phase(), autonomous::Phase::RUNNING);
    first.Super(SuperstructureGoal::CORAL_L4, true, true);
    first.Step(20ms);
    ASSERT_EQ(first.Phase(), autonomous::Phase::DRIVE);
    first.Super(SuperstructureGoal::CORAL_L4, false, true);
    for (int i = 0; i < 5 && first.Phase() == autonomous::Phase::DRIVE; ++i) {
      first.Pose(5.79, 3.861, kStartYawRad);
      first.Step(20ms);
    }
    ASSERT_EQ(first.Phase(), autonomous::Phase::SPINUP);
    for (int i = 0; i < 10; ++i) {
      first.Super(SuperstructureGoal::CORAL_L4, true, true);
      first.Pose(5.79, 3.861, kStartYawRad);
      first.Step(20ms);
    }
    ASSERT_EQ(first.Phase(), autonomous::Phase::FEED);
  }

  Life second{output.path(), "2"};
  second.Step(1s);
  EXPECT_FALSE(second.AnyLaneActive());
  second.Mode(0, 14);
  EXPECT_EQ(second.Phase(), autonomous::Phase::FEED);
  second.Pose(5.79, 3.861, kStartYawRad);
  second.Mode(ds::kEnabled | ds::kAutonomous, 14);
  for (int i = 0; i < 15 && second.Phase() != autonomous::Phase::DRIVE; ++i) {
    second.Super(SuperstructureGoal::CORAL_L4, true, true);
    second.Pose(5.79, 3.861, kStartYawRad);
    second.Step(20ms);
  }
  EXPECT_EQ(second.Phase(), autonomous::Phase::DRIVE);
  EXPECT_EQ(second.SuperLane().message.goal(), SuperstructureGoal::CORAL_L4);
}

} // namespace
} // namespace autonomous
