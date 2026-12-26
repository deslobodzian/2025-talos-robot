// This robot's stepped simulator (talOS/simulation/mujoco/stepped_sim.h): the
// nodes of robot_physics_sim.toml, with Theia's pose solver in place of its
// server (vision/stepped_vision.h) and without telemetry and teleop, which only
// serve Studio and a person driving.

#include "autonomous/autonomous.h"
#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "driver/driver.h"
#include "drivetrain/drivetrain.h"
#include "end_effector/end_effector.h"
#include "extension/extension.h"
#include "frc/perception/world_tracker/world_tracker_node.h"
#include "frc/pose_estimator/ego_pose3d_node.h"
#include "frc/pose_estimator/pose_estimator_node.h"
#include "shoulder/shoulder.h"
#include "superstructure/superstructure.h"
#include "talOS/simulation/mujoco/stepped_sim.h"
#include "vision/stepped_vision.h"
#include "wrist/wrist.h"

namespace {

bool RoutineFinished(const talos::testing::Sim& sim) {
  const auto state =
      sim.latest<::autonomous::AutonomousState>(::autonomous::topics::kState);
  return state && state->phase() == ::autonomous::Phase::HOLD;
}

}  // namespace

int main(int argc, char** argv) {
  using talos::simulation::mujoco::Host;
  return talos::simulation::mujoco::RunSteppedSim(
      argc, argv,
      {.source_repository = BAZEL_CURRENT_REPOSITORY,
       .default_field_rlocation = TALOS_MUJOCO_DEFAULT_FIELD,
       .make_rules = &talos::simulation::mujoco::MakeGatewayGameRules,
       .nodes =
           {
               Host<stepped_vision::SteppedVision>("vision"),
               Host<frc::pose_estimator::PoseEstimatorNode>("pose_estimator"),
               Host<frc::pose_estimator::EgoPose3dNode>("ego_pose3d"),
               Host<frc::perception::world_tracker::WorldTrackerNode>("world"),
               Host<autonomous::Autonomous>("autonomous"),
               Host<driver::Driver>("driver"),
               Host<superstructure::Superstructure>("superstructure"),
               Host<drivetrain::Drivetrain>("drivetrain"),
               Host<shoulder::Shoulder>("shoulder"),
               Host<extension::Extension>("extension"),
               Host<wrist::Wrist>("wrist"),
               Host<end_effector::EndEffector>("end_effector"),
           },
       .finished = &RoutineFinished,
       .seeds = {
           "vision.cameras.front_left.rng_seed",
           "vision.cameras.front_right.rng_seed",
           "vision.cameras.rear_left.rng_seed",
           "vision.cameras.rear_right.rng_seed",
       }});
}
