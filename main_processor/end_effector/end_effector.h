#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

#include "end_effector/end_effector_generated.h"
#include "end_effector/intake_controller.h"
#include "end_effector/topics.h"
#include "talOS/devices/devices.h"
#include "talOS/mechanisms/params.h"
#include "talOS/node/node.h"

namespace end_effector {

// Team 2910 Spectre's intake: a top motor (two counter-rotating horizontal
// rollers), a left and a right motor (two vertical wheels each), and four
// CANranges looking down through the claw's roof. IntakeController decides the
// voltages; this node reads devices, enforces REQ-CONTRACT-47 on the CANranges
// and neutralises the rollers when disabled, untargeted, disconnected or fed
// non-finite feedback.
class EndEffector {
 public:
  explicit EndEffector(talos::Node& node)
      : node_{node},
        top_{node, "intake_top"},
        left_{node, "intake_left"},
        right_{node, "intake_right"},
        back_range_{node, "coral_back"},
        front_range_{node, "coral_front"},
        front_left_range_{node, "coral_front_left"},
        front_right_range_{node, "coral_front_right"},
        target_{node},
        state_{node.publish<EndEffectorState>(topics::kState)},
        top_gear_{RotorRotPerRollerRot(node, "intake_top")},
        left_gear_{RotorRotPerRollerRot(node, "intake_left")},
        right_gear_{RotorRotPerRollerRot(node, "intake_right")},
        hold_latch_max_rps_{
            ReadNonNegative(node, "hold_latch_max_rps", kDefaultHoldLatchMaxRps)},
        controller_{ReadVoltages(node), ReadAlgae(node), ReadUnjam(node)} {}

  void update() {
    const std::uint64_t now_ns =
        static_cast<std::uint64_t>(node_.now().nanos());

    const bool ranges_valid = back_range_.valid() && front_range_.valid() &&
                              front_left_range_.valid() &&
                              front_right_range_.valid();
    if (ranges_valid) {
      sensors_.back = back_range_.detected();
      sensors_.front = front_range_.detected();
      sensors_.front_left = front_left_range_.detected();
      sensors_.front_right = front_right_range_.detected();
    }
    sensors_.valid = ranges_valid;

    const bool motors_connected =
        top_.connected() && left_.connected() && right_.connected();
    const double top_rps = top_.velocity();
    const double left_rps = left_.velocity();
    const double right_rps = right_.velocity();
    const double left_pos = left_.position();
    const double right_pos = right_.position();
    const double top_supply_a = top_.supply_current_a();
    const bool feedback_finite =
        std::isfinite(top_rps) && std::isfinite(left_rps) &&
        std::isfinite(right_rps) && std::isfinite(left_pos) &&
        std::isfinite(right_pos) && std::isfinite(top_supply_a);

    const EndEffectorTarget* target = target_.get();
    const bool drive = target != nullptr && IsKnown(target->mode()) &&
                       motors_connected && feedback_finite &&
                       talos::robot_enabled(node_);
    const IntakeMode mode = drive ? target->mode() : IntakeMode::OFF;

    IntakeOutput out{};
    if (drive) {
      sensors_.top_rotor_rps = top_rps * top_gear_;
      sensors_.left_rotor_rps = left_rps * left_gear_;
      sensors_.right_rotor_rps = right_rps * right_gear_;
      sensors_.top_supply_a = top_supply_a;
      out = controller_.Update(mode, sensors_, now_ns);
    } else {
      controller_.Reset();
      vertical_hold_latched_ = false;
    }
    Apply(top_, out.top_v);
    if (drive && out.hold_vertical) {
      ApplyVerticalHold(left_rps, right_rps);
    } else {
      vertical_hold_latched_ = false;
      Apply(left_, out.left_v);
      Apply(right_, out.right_v);
    }

    state_.send(EndEffectorState{
        now_ns,
        feedback_finite ? top_rps : 0.0,
        feedback_finite ? left_rps : 0.0,
        feedback_finite ? right_rps : 0.0,
        mode,
        out.action,
        sensors_.back,
        sensors_.front,
        sensors_.front_left,
        sensors_.front_right,
        ranges_valid,
        sensors_.straight() || sensors_.horizontal(),
        sensors_.horizontal() && !sensors_.back,
        controller_.has_algae(),
        drive,
        motors_connected,
    });
  }

 private:
  static constexpr double kDefaultHoldLatchMaxRps = 0.5;

  static bool IsKnown(IntakeMode mode) noexcept {
    return mode >= IntakeMode::MIN && mode <= IntakeMode::MAX;
  }

  static void Apply(talos::Motor& motor, double volts) {
    if (volts == 0.0) {
      motor.stop();
    } else {
      motor.set_voltage(volts);
    }
  }

  // Latches each vertical wheel's current shaft angle once the wheels have
  // slowed below `hold_latch_max_rps_` (so high-speed intake capture brakes
  // cleanly without reversing back out), then holds that angle in closed-loop
  // position control. Re-zeroes lazily on boot or after any motor reset.
  void ApplyVerticalHold(double left_rps, double right_rps) {
    if (!left_.zeroed() || !right_.zeroed()) {
      vertical_hold_latched_ = false;
      if (!left_.zeroed()) left_.rezero(0.0);
      if (!right_.zeroed()) right_.rezero(0.0);
    }
    if (left_.zeroed() && right_.zeroed()) {
      if (!vertical_hold_latched_ &&
          std::abs(left_rps) <= hold_latch_max_rps_ &&
          std::abs(right_rps) <= hold_latch_max_rps_) {
        hold_left_rot_ = left_.position();
        hold_right_rot_ = right_.position();
        vertical_hold_latched_ = true;
      }
      if (vertical_hold_latched_) {
        left_.set_position(hold_left_rot_);
        right_.set_position(hold_right_rot_);
        return;
      }
    }
    left_.stop();
    right_.stop();
  }

  static double RotorRotPerRollerRot(talos::Node& node, std::string_view name) {
    const talos::hardware::MotorConfig& config =
        talos::mechanisms::MotorConfigOf(node, name);
    return config.rotor_to_sensor_ratio * config.sensor_to_mechanism_ratio;
  }

  static double ReadFinite(const talos::Node& node, std::string_view key,
                           double fallback) {
    const double value = node.param<double>(key, fallback);
    if (!std::isfinite(value)) {
      throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                  std::string{key} + "' must be finite");
    }
    return value;
  }

  static double ReadNonNegative(const talos::Node& node, std::string_view key,
                                double fallback) {
    const double value = ReadFinite(node, key, fallback);
    if (value < 0.0) {
      throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                  std::string{key} + "' must be >= 0");
    }
    return value;
  }

  static IntakeVoltages ReadVoltages(const talos::Node& node) {
    IntakeVoltages v;
    const auto read = [&node](std::string_view key, double& value) {
      value =
          ReadFinite(node, std::string{"voltages."} + std::string{key}, value);
    };
    read("collect_vertical_v", v.collect_vertical_v);
    read("collect_station_vertical_v", v.collect_station_vertical_v);
    read("collect_top_v", v.collect_top_v);
    read("hold_horizontal_top_v", v.hold_horizontal_top_v);
    read("index_forward_v", v.index_forward_v);
    read("index_backward_v", v.index_backward_v);
    read("index_forward_top_v", v.index_forward_top_v);
    read("index_backward_top_v", v.index_backward_top_v);
    read("index_side_v", v.index_side_v);
    read("index_side_fast_v", v.index_side_fast_v);
    read("straight_to_horizontal_v", v.straight_to_horizontal_v);
    read("eject_vertical_v", v.eject_vertical_v);
    read("eject_top_v", v.eject_top_v);
    read("eject_l1_vertical_v", v.eject_l1_vertical_v);
    read("eject_l1_top_v", v.eject_l1_top_v);
    read("eject_l1_horizontal_top_v", v.eject_l1_horizontal_top_v);
    read("algae_collect_top_v", v.algae_collect_top_v);
    read("algae_eject_net_top_v", v.algae_eject_net_top_v);
    read("algae_eject_processor_top_v", v.algae_eject_processor_top_v);
    return v;
  }

  static AlgaeDetection ReadAlgae(const talos::Node& node) {
    AlgaeDetection a;
    a.spinning_rps =
        ReadFinite(node, "algae_detection.spinning_rps", a.spinning_rps);
    a.captured_rps =
        ReadFinite(node, "algae_detection.captured_rps", a.captured_rps);
    a.lost_rps = ReadFinite(node, "algae_detection.lost_rps", a.lost_rps);
    a.max_spinning_supply_a = ReadNonNegative(
        node, "algae_detection.max_spinning_supply_a", a.max_spinning_supply_a);
    // Out of order, the latch would set and clear on one speed.
    if (!(a.spinning_rps <= a.lost_rps && a.lost_rps < a.captured_rps &&
          a.captured_rps < 0.0)) {
      throw std::invalid_argument(
          std::string{node.name()} +
          ": algae_detection needs spinning_rps <= lost_rps < captured_rps < "
          "0");
    }
    return a;
  }

  static UnjamParams ReadUnjam(const talos::Node& node) {
    UnjamParams u;
    u.enabled = node.param<bool>("unjam.enabled", u.enabled);
    u.stall_rps = ReadNonNegative(node, "unjam.stall_rps", u.stall_rps);
    u.stall_s = ReadNonNegative(node, "unjam.stall_s", u.stall_s);
    u.release_s = ReadNonNegative(node, "unjam.release_s", u.release_s);
    u.spin_up_s = ReadNonNegative(node, "unjam.spin_up_s", u.spin_up_s);
    u.straight_s = ReadNonNegative(node, "unjam.straight_s", u.straight_s);
    return u;
  }

  talos::Node& node_;
  talos::Motor top_;
  talos::Motor left_;
  talos::Motor right_;
  talos::CANrange back_range_;
  talos::CANrange front_range_;
  talos::CANrange front_left_range_;
  talos::CANrange front_right_range_;
  talos::Target<EndEffectorTarget> target_;
  talos::Publisher<EndEffectorState> state_;
  double top_gear_{1.0};
  double left_gear_{1.0};
  double right_gear_{1.0};
  double hold_latch_max_rps_{kDefaultHoldLatchMaxRps};
  bool vertical_hold_latched_{false};
  double hold_left_rot_{0.0};
  double hold_right_rot_{0.0};
  IntakeController controller_;
  IntakeSensors sensors_{};
};

}  // namespace end_effector
