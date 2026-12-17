#pragma once

// 2025 robot drivetrain node: wraps drivetrain::SwerveDrivetrain with the
// robot's target-lane policy, /drivetrain/state publisher, and
// /drivetrain/state/attitude publisher.

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/drivetrain/swerve_drivetrain.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace drivetrain {

class Drivetrain {
 public:
  explicit Drivetrain(talos::Node& node)
      : swerve_{node},
        target_{node},
        state_{node.publish<DrivetrainState>(topics::kState)},
        attitude_{node.publish<world::ChassisAttitude>(topics::kAttitude)} {}

  void update() {
    const DrivetrainState& state = swerve_.Sample();
    if (const ChassisTarget* target = target_.get()) {
      swerve_.Drive(*target);
    } else {
      swerve_.Stop();
    }
    state_.send(state);
    attitude_.send(swerve_.SampleAttitude());
  }

 private:
  SwerveDrivetrain swerve_;
  talos::Target<ChassisTarget> target_;
  talos::Publisher<DrivetrainState> state_;
  talos::Publisher<world::ChassisAttitude> attitude_;
};

}  // namespace drivetrain
