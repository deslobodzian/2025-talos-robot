#pragma once

// The vision subsystem for the stepped simulator
// (talOS/simulation/mujoco/stepped_sim.h). Theia's server runs on threads and
// a clock of its own; this node runs the same pose solver inside update(), on
// the tags each camera of [subsystems.vision] would see from the true chassis
// pose: projected with pixel_noise_std, not rendered and detected. Publishes
// /vision/state/<camera> alone, with no camera latency.

#include <memory>

#include "talOS/node/node.h"

namespace stepped_vision {

class SteppedVision {
 public:
  explicit SteppedVision(talos::Node& node);
  ~SteppedVision();

  SteppedVision(const SteppedVision&) = delete;
  SteppedVision& operator=(const SteppedVision&) = delete;

  void update();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace stepped_vision
