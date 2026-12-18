#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

#include "end_effector/end_effector_generated.h"
#include "end_effector/topics.h"
#include "talOS/devices/devices.h"
#include "talOS/mechanisms/params.h"
#include "talOS/node/node.h"

namespace end_effector {

inline constexpr int kDefaultSlot = 0;
inline constexpr int kMaxSlotIndex = 2;

// Team 2910 Spectre 3-roller pass-through Coral tunnel & top-roller Algae jaw
// with Coral and Algae beam-break inputs. Enforces REQ-CONTRACT-47 on both
// beam breaks and fails closed via motor.stop() on disabled, disconnected, or
// non-finite inputs.
class EndEffector {
 public:
  explicit EndEffector(talos::Node& node)
      : node_{node},
        coral_roller_{node, "coral_roller"},
        algae_roller_{node, "algae_roller"},
        coral_beam_{node, "coral_beam"},
        algae_beam_{node, "algae_beam"},
        target_{node},
        state_{node.publish<EndEffectorState>(topics::kState)},
        max_coral_rps_{talos::mechanisms::MotorConfigOf(node, "coral_roller")
                           .max_velocity_rps},
        max_algae_rps_{talos::mechanisms::MotorConfigOf(node, "algae_roller")
                           .max_velocity_rps},
        coral_beam_inverted_{node.param<bool>("coral_beam_inverted", false)},
        algae_beam_inverted_{node.param<bool>("algae_beam_inverted", false)},
        slot_{ReadSlot(node, "slot", kDefaultSlot)} {}

  void update() {
    const talos::Time now = node_.now();

    const bool coral_beam_valid = coral_beam_.connected();
    if (coral_beam_valid) {
      has_coral_ =
          coral_beam_inverted_ ? !coral_beam_.get() : coral_beam_.get();
    }
    const bool algae_beam_valid = algae_beam_.connected();
    if (algae_beam_valid) {
      has_algae_ =
          algae_beam_inverted_ ? !algae_beam_.get() : algae_beam_.get();
    }

    const bool motor_connected =
        coral_roller_.connected() && algae_roller_.connected();
    const double raw_coral_vel = coral_roller_.velocity();
    const double raw_algae_vel = algae_roller_.velocity();
    const bool feedback_finite =
        std::isfinite(raw_coral_vel) && std::isfinite(raw_algae_vel);
    const double coral_vel = std::isfinite(raw_coral_vel) ? raw_coral_vel : 0.0;
    const double algae_vel = std::isfinite(raw_algae_vel) ? raw_algae_vel : 0.0;

    const EndEffectorTarget* t = target_.get();
    const bool valid_target = t != nullptr &&
                              std::isfinite(t->coral_velocity_rps()) &&
                              std::isfinite(t->algae_velocity_rps());
    const bool can_drive = valid_target && motor_connected && feedback_finite &&
                           talos::robot_enabled(node_);

    bool spinning = false;
    if (can_drive) {
      const double coral_cmd =
          std::clamp(t->coral_velocity_rps(), -max_coral_rps_, max_coral_rps_);
      const double algae_cmd =
          std::clamp(t->algae_velocity_rps(), -max_algae_rps_, max_algae_rps_);
      if (coral_cmd != 0.0) {
        coral_roller_.set_velocity(coral_cmd, 0.0, slot_);
        spinning = true;
      } else {
        coral_roller_.stop();
      }
      if (algae_cmd != 0.0) {
        algae_roller_.set_velocity(algae_cmd, 0.0, slot_);
        spinning = true;
      } else {
        algae_roller_.stop();
      }
    } else {
      coral_roller_.stop();
      algae_roller_.stop();
    }

    state_.send(EndEffectorState{
        static_cast<std::uint64_t>(now.nanos()),
        coral_vel,
        algae_vel,
        has_coral_,
        has_algae_,
        coral_beam_valid,
        algae_beam_valid,
        spinning,
        motor_connected,
    });
  }

 private:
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
  talos::Motor coral_roller_;
  talos::Motor algae_roller_;
  talos::DigitalInput coral_beam_;
  talos::DigitalInput algae_beam_;
  talos::Target<EndEffectorTarget> target_;
  talos::Publisher<EndEffectorState> state_;
  double max_coral_rps_{0.0};
  double max_algae_rps_{0.0};
  bool coral_beam_inverted_{false};
  bool algae_beam_inverted_{false};
  int slot_{kDefaultSlot};
  bool has_coral_{false};
  bool has_algae_{false};
};

}  // namespace end_effector
