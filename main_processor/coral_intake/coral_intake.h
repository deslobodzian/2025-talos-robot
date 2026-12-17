#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>

#include "coral_intake/coral_intake_generated.h"
#include "coral_intake/topics.h"
#include "talOS/devices/devices.h"
#include "talOS/mechanisms/params.h"
#include "talOS/node/node.h"

namespace coral_intake {

inline constexpr double kRadPerRot = 2.0 * std::numbers::pi;
inline constexpr double kDefaultMinAngleRad = 0.0;
inline constexpr double kDefaultMaxAngleRad = 1.45;
inline constexpr double kDefaultAngleToleranceRad = 0.04;
inline constexpr int kDefaultSlot = 0;
inline constexpr int kMaxSlotIndex = 2;

// Over-bumper pivoting Coral intake + intake roller + funnel roller +
// funnel beam-break input. Enforces [min_angle_rad, max_angle_rad] limits,
// REQ-CONTRACT-47 beam validity gating, and fail-closed motor.stop().
class CoralIntake {
 public:
  explicit CoralIntake(talos::Node& node)
      : node_{node},
        pivot_motor_{node, "intake_pivot_motor"},
        roller_motor_{node, "intake_roller_motor"},
        funnel_motor_{node, "funnel_roller_motor"},
        funnel_beam_{node, "funnel_beam"},
        target_{node},
        state_{node.publish<CoralIntakeState>(topics::kState)},
        min_angle_rad_{ReadFinite(node, "min_angle_rad", kDefaultMinAngleRad)},
        max_angle_rad_{ReadFinite(node, "max_angle_rad", kDefaultMaxAngleRad)},
        angle_tolerance_rad_{ReadPositive(node, "angle_tolerance_rad",
                                          kDefaultAngleToleranceRad)},
        max_roller_rps_{
            talos::mechanisms::MotorConfigOf(node, "intake_roller_motor")
                .max_velocity_rps},
        max_funnel_rps_{
            talos::mechanisms::MotorConfigOf(node, "funnel_roller_motor")
                .max_velocity_rps},
        pivot_slot_{ReadSlot(node, "pivot_slot", kDefaultSlot)},
        roller_slot_{ReadSlot(node, "roller_slot", kDefaultSlot)},
        funnel_slot_{ReadSlot(node, "funnel_slot", kDefaultSlot)},
        use_motion_magic_{node.param<bool>("use_motion_magic", true)},
        funnel_beam_inverted_{node.param<bool>("funnel_beam_inverted", false)} {
    if (max_angle_rad_ <= min_angle_rad_) {
      throw std::invalid_argument(std::string{node.name()} +
                                  ": max_angle_rad must exceed min_angle_rad");
    }
  }

  void update() {
    const talos::Time now = node_.now();

    const bool funnel_beam_valid = funnel_beam_.connected();
    if (funnel_beam_valid) {
      has_funnel_coral_ =
          funnel_beam_inverted_ ? !funnel_beam_.get() : funnel_beam_.get();
    }

    const bool pivot_connected = pivot_motor_.connected();
    if (pivot_connected && !boot_zeroed_) {
      if (!pivot_motor_.zeroed()) {
        pivot_motor_.rezero(pivot_motor_.position());
      }
      boot_zeroed_ = pivot_motor_.zeroed();
    }

    const bool motor_connected = pivot_connected && roller_motor_.connected() &&
                                 funnel_motor_.connected();
    const double raw_angle_rad = pivot_motor_.position() * kRadPerRot;
    const double raw_roller_rps = roller_motor_.velocity();
    const double raw_funnel_rps = funnel_motor_.velocity();
    const bool feedback_finite = std::isfinite(raw_angle_rad) &&
                                 std::isfinite(raw_roller_rps) &&
                                 std::isfinite(raw_funnel_rps);
    const double angle_rad = std::isfinite(raw_angle_rad) ? raw_angle_rad : 0.0;
    const double roller_rps =
        std::isfinite(raw_roller_rps) ? raw_roller_rps : 0.0;
    const double funnel_rps =
        std::isfinite(raw_funnel_rps) ? raw_funnel_rps : 0.0;

    const CoralIntakeTarget* t = target_.get();
    const bool valid_target = t != nullptr &&
                              std::isfinite(t->target_angle_rad()) &&
                              std::isfinite(t->roller_velocity_rps()) &&
                              std::isfinite(t->funnel_velocity_rps());
    const bool drive = valid_target && motor_connected &&
                       pivot_motor_.zeroed() && feedback_finite &&
                       talos::robot_enabled(node_);

    double reported_target_rad = 0.0;
    bool at_goal = false;
    if (drive) {
      const double clamped_rad =
          std::clamp(t->target_angle_rad(), min_angle_rad_, max_angle_rad_);
      const double goal_rot = clamped_rad / kRadPerRot;
      if (use_motion_magic_) {
        pivot_motor_.set_motion_magic(goal_rot, 0.0, pivot_slot_);
      } else {
        pivot_motor_.set_position(goal_rot, 0.0, pivot_slot_);
      }

      const double roller_cmd = std::clamp(t->roller_velocity_rps(),
                                           -max_roller_rps_, max_roller_rps_);
      if (roller_cmd != 0.0) {
        roller_motor_.set_velocity(roller_cmd, 0.0, roller_slot_);
      } else {
        roller_motor_.stop();
      }

      const double funnel_cmd = std::clamp(t->funnel_velocity_rps(),
                                           -max_funnel_rps_, max_funnel_rps_);
      if (funnel_cmd != 0.0) {
        funnel_motor_.set_velocity(funnel_cmd, 0.0, funnel_slot_);
      } else {
        funnel_motor_.stop();
      }

      reported_target_rad = clamped_rad;
      at_goal = std::abs(angle_rad - clamped_rad) <= angle_tolerance_rad_;
    } else {
      pivot_motor_.stop();
      roller_motor_.stop();
      funnel_motor_.stop();
    }

    state_.send(CoralIntakeState{
        static_cast<std::uint64_t>(now.nanos()),
        angle_rad,
        reported_target_rad,
        roller_rps,
        funnel_rps,
        has_funnel_coral_,
        funnel_beam_valid,
        at_goal,
        drive,
        motor_connected,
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
  talos::Motor pivot_motor_;
  talos::Motor roller_motor_;
  talos::Motor funnel_motor_;
  talos::DigitalInput funnel_beam_;
  talos::Target<CoralIntakeTarget> target_;
  talos::Publisher<CoralIntakeState> state_;
  double min_angle_rad_{kDefaultMinAngleRad};
  double max_angle_rad_{kDefaultMaxAngleRad};
  double angle_tolerance_rad_{kDefaultAngleToleranceRad};
  double max_roller_rps_{0.0};
  double max_funnel_rps_{0.0};
  int pivot_slot_{kDefaultSlot};
  int roller_slot_{kDefaultSlot};
  int funnel_slot_{kDefaultSlot};
  bool use_motion_magic_{true};
  bool funnel_beam_inverted_{false};
  bool boot_zeroed_{false};
  bool has_funnel_coral_{false};
};

}  // namespace coral_intake
