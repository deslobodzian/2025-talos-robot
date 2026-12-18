#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

#include "extension/extension_generated.h"
#include "extension/topics.h"
#include "talOS/devices/devices.h"
#include "talOS/mechanisms/params.h"
#include "talOS/node/node.h"

namespace extension {

inline constexpr double kDefaultMinLengthM = 0.0;
inline constexpr double kDefaultMaxLengthM = 1.18;
inline constexpr double kDefaultMetersPerRotation = 0.16;
inline constexpr double kDefaultLengthToleranceM = 0.025;
inline constexpr double kDefaultGravityFfV = 0.0;
inline constexpr int kDefaultSlot = 0;
inline constexpr int kMaxSlotIndex = 2;

// Closed-loop 2-stage cascade telescoping arm extension controlled via
// MotionMagic or closed-loop position. Applies boot re-zeroing on rezero-frame
// motors, clamps targets to [min_length_m, max_length_m], and fails closed
// (motor.stop()) on disabled, disconnected, unzeroed, or non-finite inputs.
class Extension {
 public:
  explicit Extension(talos::Node& node)
      : node_{node},
        motor_{node, "extension_leader"},
        target_{node},
        state_{node.publish<ExtensionState>(topics::kState)},
        min_length_m_{ReadFinite(node, "min_length_m", kDefaultMinLengthM)},
        max_length_m_{ReadFinite(node, "max_length_m", kDefaultMaxLengthM)},
        meters_per_rotation_{ReadPositive(node, "meters_per_rotation",
                                          kDefaultMetersPerRotation)},
        length_tolerance_m_{
            ReadPositive(node, "length_tolerance_m", kDefaultLengthToleranceM)},
        gravity_ff_v_{ReadFinite(node, "gravity_ff_v", kDefaultGravityFfV)},
        slot_{ReadSlot(node, "slot", kDefaultSlot)},
        use_motion_magic_{node.param<bool>("use_motion_magic", true)} {
    if (max_length_m_ <= min_length_m_) {
      throw std::invalid_argument(std::string{node.name()} +
                                  ": max_length_m must exceed min_length_m");
    }
    const auto& motor_cfg =
        talos::mechanisms::MotorConfigOf(node, "extension_leader");
    if (gravity_ff_v_ != 0.0 &&
        motor_cfg.slots[static_cast<std::size_t>(slot_)].g != 0.0) {
      throw std::invalid_argument(
          std::string{node.name()} + ": gravity_ff_v is set while motor slot" +
          std::to_string(slot_) +
          " g already compensates gravity; use one, not both");
    }
  }

  void update() {
    const talos::Time now = node_.now();
    const bool connected = motor_.connected();
    if (connected && !boot_zeroed_) {
      if (!motor_.zeroed()) {
        motor_.rezero(motor_.position());
      }
      boot_zeroed_ = motor_.zeroed();
    }

    const double raw_length_m = motor_.position() * meters_per_rotation_;
    const double raw_velocity_mps = motor_.velocity() * meters_per_rotation_;
    const bool feedback_finite =
        std::isfinite(raw_length_m) && std::isfinite(raw_velocity_mps);
    const double length_m = std::isfinite(raw_length_m) ? raw_length_m : 0.0;
    const double velocity_mps =
        std::isfinite(raw_velocity_mps) ? raw_velocity_mps : 0.0;

    const ExtensionTarget* t = target_.get();
    const bool valid_target =
        t != nullptr && std::isfinite(t->target_length_m());
    const bool drive = valid_target && connected && motor_.zeroed() &&
                       feedback_finite && talos::robot_enabled(node_);

    double reported_target_m = 0.0;
    bool at_goal = false;
    if (drive) {
      const double clamped_m =
          std::clamp(t->target_length_m(), min_length_m_, max_length_m_);
      const double goal_rot = clamped_m / meters_per_rotation_;
      if (use_motion_magic_) {
        motor_.set_motion_magic(goal_rot, gravity_ff_v_, slot_);
      } else {
        motor_.set_position(goal_rot, gravity_ff_v_, slot_);
      }
      reported_target_m = clamped_m;
      at_goal = std::abs(length_m - clamped_m) <= length_tolerance_m_;
    } else {
      motor_.stop();
    }

    state_.send(ExtensionState{
        static_cast<std::uint64_t>(now.nanos()),
        length_m,
        reported_target_m,
        velocity_mps,
        at_goal,
        drive,
        connected,
    });
  }

 private:
  static double ReadFinite(const talos::Node& node, std::string_view key,
                           double fallback) {
    const double value = node.param<double>(key, fallback);
    if (!std::isfinite(value)) {
      throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                  std::string{key} + "' must be finite");
    }
    return value;
  }

  static double ReadPositive(const talos::Node& node, std::string_view key,
                             double fallback) {
    const double value = ReadFinite(node, key, fallback);
    if (value <= 0.0) {
      throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                  std::string{key} + "' must be > 0");
    }
    return value;
  }

  static int ReadSlot(const talos::Node& node, std::string_view key,
                      int fallback) {
    const int value = node.param<int>(key, fallback);
    if (value < 0 || value > kMaxSlotIndex) {
      throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                  std::string{key} + "' must be 0, 1, or 2");
    }
    return value;
  }

  talos::Node& node_;
  talos::Motor motor_;
  talos::Target<ExtensionTarget> target_;
  talos::Publisher<ExtensionState> state_;
  double min_length_m_{kDefaultMinLengthM};
  double max_length_m_{kDefaultMaxLengthM};
  double meters_per_rotation_{kDefaultMetersPerRotation};
  double length_tolerance_m_{kDefaultLengthToleranceM};
  double gravity_ff_v_{kDefaultGravityFfV};
  int slot_{kDefaultSlot};
  bool use_motion_magic_{true};
  bool boot_zeroed_{false};
};

}  // namespace extension
