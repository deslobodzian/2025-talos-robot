#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "shoulder/shoulder_generated.h"
#include "shoulder/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/devices.h"
#include "talOS/mechanisms/params.h"
#include "talOS/node/node.h"

namespace shoulder {

inline constexpr double kRadPerRot = 2.0 * std::numbers::pi;
inline constexpr double kDefaultMinAngleRad = -0.04;
inline constexpr double kDefaultMaxAngleRad = 2.05;
inline constexpr double kDefaultAngleToleranceRad = 0.03;
inline constexpr double kDefaultGravityFfV = 0.0;
inline constexpr double kDefaultGravityZeroRad = 0.0;
inline constexpr double kDefaultCancoderOffsetRot = 0.0;
inline constexpr double kDefaultCancoderRatio = 1.0;
inline constexpr int kDefaultSlot = 0;
inline constexpr int kMaxSlotIndex = 2;

// Team 2910 Spectre 1-DOF arm shoulder pivot controlled via MotionMagic or
// closed-loop position with cosine arm gravity compensation, CANcoder/boot
// zeroing, [min_angle_rad, max_angle_rad] clamping, and fail-closed stop.
class Shoulder {
 public:
  explicit Shoulder(talos::Node& node)
      : node_{node},
        motor_{node, "shoulder_leader"},
        target_{node},
        state_{node.publish<ShoulderState>(topics::kState)},
        min_angle_rad_{ReadFinite(node, "min_angle_rad", kDefaultMinAngleRad)},
        max_angle_rad_{ReadFinite(node, "max_angle_rad", kDefaultMaxAngleRad)},
        angle_tolerance_rad_{ReadPositive(node, "angle_tolerance_rad",
                                          kDefaultAngleToleranceRad)},
        gravity_ff_v_{ReadFinite(node, "gravity_ff_v", kDefaultGravityFfV)},
        gravity_zero_rad_{
            ReadFinite(node, "gravity_zero_rad", kDefaultGravityZeroRad)},
        cancoder_offset_rot_{
            ReadFinite(node, "cancoder_offset_rot", kDefaultCancoderOffsetRot)},
        cancoder_rot_per_sensor_rot_{ReadNonZero(
            node, "cancoder_rot_per_sensor_rot", kDefaultCancoderRatio)},
        slot_{ReadSlot(node, "slot", kDefaultSlot)},
        use_motion_magic_{node.param<bool>("use_motion_magic", true)},
        rezero_skew_{talos::RezeroAgeBound(
            node.extension<talos::HardwareLink>().config().hardware)} {
    if (max_angle_rad_ <= min_angle_rad_) {
      throw std::invalid_argument(std::string{node.name()} +
                                  ": max_angle_rad must exceed min_angle_rad");
    }
    const auto& motor_cfg =
        talos::mechanisms::MotorConfigOf(node, "shoulder_leader");
    if (gravity_ff_v_ != 0.0 &&
        motor_cfg.slots[static_cast<std::size_t>(slot_)].g != 0.0) {
      throw std::invalid_argument(
          std::string{node.name()} + ": gravity_ff_v is set while motor slot" +
          std::to_string(slot_) +
          " g already compensates gravity; use one, not both");
    }
    const std::string cancoder_name = node.param<std::string>("cancoder", "");
    if (!cancoder_name.empty()) {
      cancoder_.emplace(node, cancoder_name);
    }
  }

  void update() {
    const talos::Time now = node_.now();
    const bool connected = motor_.connected();
    const double min_rot = min_angle_rad_ / kRadPerRot;
    const double max_rot = max_angle_rad_ / kRadPerRot;

    if (cancoder_.has_value()) {
      if (!motor_.zeroed() && connected && cancoder_->connected() &&
          Aligned(motor_.position_age(), cancoder_->position_age(),
                  rezero_skew_)) {
        const double raw_rot =
            cancoder_->position() * cancoder_rot_per_sensor_rot_ +
            cancoder_offset_rot_;
        const double wrapped_rot = WrapNearRange(
            raw_rot, std::abs(cancoder_rot_per_sensor_rot_), min_rot, max_rot);
        motor_.rezero(wrapped_rot);
      }
    } else if (connected && !boot_zeroed_) {
      if (!motor_.zeroed()) {
        motor_.rezero(WrapNearRange(motor_.position(), 1.0, min_rot, max_rot));
      }
      boot_zeroed_ = motor_.zeroed();
    }

    const double raw_angle_rad = motor_.position() * kRadPerRot;
    const double raw_velocity_radps = motor_.velocity() * kRadPerRot;
    const bool feedback_finite =
        std::isfinite(raw_angle_rad) && std::isfinite(raw_velocity_radps);
    const double angle_rad = std::isfinite(raw_angle_rad) ? raw_angle_rad : 0.0;
    const double velocity_radps =
        std::isfinite(raw_velocity_radps) ? raw_velocity_radps : 0.0;

    const ShoulderTarget* t = target_.get();
    const bool valid_target =
        t != nullptr && std::isfinite(t->target_angle_rad());
    const bool drive = valid_target && connected && motor_.zeroed() &&
                       feedback_finite && talos::robot_enabled(node_);

    double reported_target_rad = 0.0;
    bool at_goal = false;
    if (drive) {
      const double clamped_rad =
          std::clamp(t->target_angle_rad(), min_angle_rad_, max_angle_rad_);
      const double goal_rot = clamped_rad / kRadPerRot;
      const double ff_v =
          gravity_ff_v_ * std::cos(angle_rad - gravity_zero_rad_);
      if (use_motion_magic_) {
        motor_.set_motion_magic(goal_rot, ff_v, slot_);
      } else {
        motor_.set_position(goal_rot, ff_v, slot_);
      }
      reported_target_rad = clamped_rad;
      at_goal = std::abs(angle_rad - clamped_rad) <= angle_tolerance_rad_;
    } else {
      motor_.stop();
    }

    state_.send(ShoulderState{
        static_cast<std::uint64_t>(now.nanos()),
        angle_rad,
        reported_target_rad,
        velocity_radps,
        at_goal,
        drive,
        connected,
    });
  }

 private:
  static double WrapNearRange(double raw_rot, double wrap_rot, double min_rot,
                              double max_rot) noexcept {
    if (!std::isfinite(raw_rot) || wrap_rot <= 0.0) {
      return raw_rot;
    }
    const double mid_rot = 0.5 * (min_rot + max_rot);
    return raw_rot + std::round((mid_rot - raw_rot) / wrap_rot) * wrap_rot;
  }

  static bool Aligned(std::optional<talos::Duration> a,
                      std::optional<talos::Duration> b,
                      talos::Duration bound) noexcept {
    return a.has_value() && b.has_value() &&
           (*a > *b ? *a - *b : *b - *a) <= bound;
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

  static double ReadPositive(const talos::Node& node, std::string_view key,
                             double fallback) {
    const double value = ReadFinite(node, key, fallback);
    if (value <= 0.0) {
      throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                  std::string{key} + "' must be > 0");
    }
    return value;
  }

  static double ReadNonZero(const talos::Node& node, std::string_view key,
                            double fallback) {
    const double value = ReadFinite(node, key, fallback);
    if (value == 0.0) {
      throw std::invalid_argument(std::string{node.name()} + ": parameter '" +
                                  std::string{key} + "' must be nonzero");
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
  std::optional<talos::CANcoder> cancoder_;
  talos::Target<ShoulderTarget> target_;
  talos::Publisher<ShoulderState> state_;
  double min_angle_rad_{kDefaultMinAngleRad};
  double max_angle_rad_{kDefaultMaxAngleRad};
  double angle_tolerance_rad_{kDefaultAngleToleranceRad};
  double gravity_ff_v_{kDefaultGravityFfV};
  double gravity_zero_rad_{kDefaultGravityZeroRad};
  double cancoder_offset_rot_{kDefaultCancoderOffsetRot};
  double cancoder_rot_per_sensor_rot_{kDefaultCancoderRatio};
  int slot_{kDefaultSlot};
  bool use_motion_magic_{true};
  talos::Duration rezero_skew_{};
  bool boot_zeroed_{false};
};

}  // namespace shoulder
