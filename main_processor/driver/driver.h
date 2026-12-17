#pragma once

// 2025 robot teleop driver node: maps Driver Station joystick controls onto
// /drivetrain/target/teleop using driver::TeleopDrive and
// driver::DriverControls.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "driver/driver_message_generated.h"
#include "driver/topics.h"
#include "drivetrain/drive_message_generated.h"
#include "frc/driver/driver_controls.h"
#include "frc/driver/teleop_drive.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace driver {

// Shared-memory slot contracts for /driver/state and /driver/status.
static_assert(sizeof(DriverState) == 8,
              "DriverState size must remain 8 bytes");
static_assert(sizeof(DriverStatus) == 1,
              "DriverStatus size must remain 1 byte");

class Driver {
 public:
  explicit Driver(talos::Node& node)
      : drive_{node},
        controls_{ReadDriverControls(node)},
        chassis_{node, "drivetrain", "teleop", drive_.arming()},
        state_{node.publish<DriverState>(topics::kState)},
        status_{node.publish<DriverStatus>(topics::kStatus)},
        ds_{node, [this] { OnDriver(); }} {
    if (controls_.forward_axis_index == controls_.strafe_axis_index ||
        controls_.forward_axis_index == controls_.turn_axis_index ||
        controls_.strafe_axis_index == controls_.turn_axis_index) {
      throw std::invalid_argument(
          std::string{node.name()} +
          ": forward_axis_index, strafe_axis_index, and turn_axis_index must "
          "be distinct in [subsystems." +
          std::string{node.name()} + "]");
    }
  }

  void update() {
    drive_.OnTick(ds_.connected()).Apply(chassis_);
    const bool armed = drive_.armed();
    const DriveFrame frame = drive_.frame();
    const bool field_oriented = armed && frame == DriveFrame::kField;
    // Alert and report lockout only while armed in teleop: while disabled,
    // FieldOrientedFrame::Reset() holds kWaitingForNeutral until arming.
    const bool waiting_for_neutral =
        armed && frame == DriveFrame::kWaitingForNeutral;
    const talos::ArmingBlocker blocker = ResolveArmingBlocker();
    state_.send(DriverState{armed, field_oriented, waiting_for_neutral,
                            static_cast<ArmingBlockerKind>(blocker.kind),
                            blocker.port, blocker.index});
    status_.send(DriverStatus{waiting_for_neutral});
  }

 private:
  void OnDriver() {
    drive_.Step(BuildTeleopDriveInput(ds_, controls_)).Apply(chassis_);
  }

  // TeleopDrive::Step calls arming_.evaluate(neutral), which records kOther on
  // a non-neutral input; resolve the specific axis or button from the latched
  // Driver Station snapshot with zero allocations (REQ-OPS-55, REQ-RT-06).
  talos::ArmingBlocker ResolveArmingBlocker() const {
    const talos::ArmingBlocker blocker = drive_.arming().blocker();
    if (blocker.kind != talos::ArmingInputKind::kOther) return blocker;
    if (!ds_.connected() || controls_.port < 0 ||
        controls_.port >=
            static_cast<int>(talos::driver_station::kMaxJoysticks)) {
      return blocker;
    }
    const talos::Joystick stick =
        ds_.joystick(static_cast<std::size_t>(controls_.port));
    if (!stick.connected()) return blocker;
    const auto port = static_cast<std::int8_t>(controls_.port);
    const double deadband = drive_.deadband_frac();
    const double forward = stick.axis(controls_.forward_axis_index);
    const double strafe = stick.axis(controls_.strafe_axis_index);
    if (!(std::hypot(forward, strafe) <= deadband)) {
      const int axis = std::abs(forward) >= std::abs(strafe)
                           ? controls_.forward_axis_index
                           : controls_.strafe_axis_index;
      return {talos::ArmingInputKind::kAxis, port,
              static_cast<std::int16_t>(axis)};
    }
    const double turn = stick.axis(controls_.turn_axis_index);
    if (!(std::abs(turn) <= deadband)) {
      return {talos::ArmingInputKind::kAxis, port,
              static_cast<std::int16_t>(controls_.turn_axis_index)};
    }
    if (controls_.rezero_button_id > 0 &&
        stick.button(controls_.rezero_button_id)) {
      return {talos::ArmingInputKind::kButton, port,
              static_cast<std::int16_t>(controls_.rezero_button_id)};
    }
    return blocker;
  }

  // Keep drive_ declared before chassis_ and ds_ so /drivetrain/state drains
  // before the Driver Station callback runs (Wake::kAtDrain ordering).
  TeleopDrive drive_;
  DriverControls controls_;
  talos::TargetLane<drivetrain::ChassisTarget> chassis_;
  talos::Publisher<DriverState> state_;
  talos::Publisher<DriverStatus> status_;
  talos::DriverStation ds_;
};

}  // namespace driver
