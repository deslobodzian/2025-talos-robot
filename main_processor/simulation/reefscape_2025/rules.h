#pragma once

// The 2025 game (REEFSCAPE) on the reefscape_2025 field model, as GameRules
// (REQ-DEV-57, REQ-R2): Coral L1-L4 scoring on Blue/Red Reefs (keeping scored
// Coral visible in play unless bumped), Reef Algae strip detection, Processor
// (6 pts) and Barge Net (4 pts) Algae scoring (parking scored Algae out of
// play), robot preload_0 placement, Coral Station reserve feed, out-of-bounds
// recovery, and the 15 s Auto / 135 s Teleop match clock.

#include <cstdint>
#include <memory>

#include "sim/sim_generated.h"
#include "talOS/simulation/mujoco/game.h"

namespace talos::simulation::mujoco {

// 2025 REEFSCAPE-specific match telemetry beyond the generic 40 B
// sim::MatchState carried on /sim/state/match.
struct Reefscape2025MatchSnapshot {
  uint32_t blue_auto_points{0};
  uint32_t red_auto_points{0};
  uint32_t blue_coral_l1_count{0};
  uint32_t blue_coral_l2_count{0};
  uint32_t blue_coral_l3_count{0};
  uint32_t blue_coral_l4_count{0};
  uint32_t red_coral_l1_count{0};
  uint32_t red_coral_l2_count{0};
  uint32_t red_coral_l3_count{0};
  uint32_t red_coral_l4_count{0};
  uint32_t blue_processor_count{0};
  uint32_t red_processor_count{0};
  uint32_t blue_barge_count{0};
  uint32_t red_barge_count{0};
  uint32_t blue_reef_algae_stripped_count{0};
  uint32_t red_reef_algae_stripped_count{0};
  uint16_t held_coral_count{0};
  uint16_t held_algae_count{0};
  uint32_t oob_returned_count{0};

  bool operator==(const Reefscape2025MatchSnapshot&) const = default;
};

class Reefscape2025Rules : public GameRules {
 public:
  ::sim::MatchState match_state() const {
    ::sim::MatchState match{};
    Report(match);
    return match;
  }

  virtual Reefscape2025MatchSnapshot reefscape_match_snapshot() const = 0;
};

// Creates Reefscape2025Rules for one MujocoPlant. Attach throws
// std::invalid_argument if a required Reef, Processor, Barge, Station, or
// piece element is missing or invalid in the compiled field model.
std::unique_ptr<Reefscape2025Rules> MakeReefscape2025Rules(
    const GameOptions& options);

}  // namespace talos::simulation::mujoco
