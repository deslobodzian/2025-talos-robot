// 2025-robot 3D world tracker node tests: observer matrix (cases 1, 3, 9, 12),
// detection fusion, and standalone --describe check.
//
// Deep Kalman / Hungarian / triangulation coverage lives in
// @talos//frc/perception/world_tracker:{camera_model_test,world_tracker_test,world_tracker_node_test}.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "frc/perception/world_tracker/camera_model.h"
#include "frc/perception/world_tracker/world_tracker_node.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "main_processor/testing/node_binary_test_support.h"
#include "world/world_generated.h"
#include "world_tracker/topics.h"

namespace {

using namespace std::chrono_literals;
using frc::perception::world_tracker::CameraIdFromName;
using frc::perception::world_tracker::WorldTrackerNode;
using talos::testing::AllocationProbe;
using talos::testing::Sim;

constexpr double kPoseXM = 2.0;
constexpr double kPoseYM = 2.0;
constexpr double kPoseZM = 0.0;
constexpr float kConfidence = 0.92f;
constexpr float kCenterUPx = 640.0f;
constexpr float kCenterVPx = 460.0f;
constexpr float kBoxPx = 40.0f;

constexpr const char* kConfigToml = R"(
[robot]
name = "world_test"
period_us = 20000
command_timeout_us = 100000

[field]
length_m = 17.548
width_m = 8.052

[subsystems.front_left_camera.camera]
x_m = 0.305
y_m = 0.18
z_m = 0.55
roll_rad = 0.0
pitch_rad = 0.25
yaw_rad = 0.0
fx = 910.5
fy = 910.5
cx = 640.0
cy = 360.0
width = 1280
height = 720

[subsystems.world]
period_us = 20000
cameras = ["front_left_camera"]
confirm_hits = 2
pose_timeout_us = 150000
vision_timeout_us = 200000
piece_radius_m = 0.05715
piece_center_z_m = 0.05715
)";

world::Pose3d MakePose3d(std::uint64_t now_ns) {
  return world::Pose3d(now_ns, kPoseXM, kPoseYM, kPoseZM, 0.0, 0.0, 0.0, 0.0,
                       0.0, 0.0, 0.0, 0.0, 0.0, /*valid=*/true,
                       /*attitude_valid=*/true, /*altitude_valid=*/false);
}

world::ObjectDetectionFrame MakeFrame(std::uint64_t now_ns, std::uint32_t seq) {
  world::ObjectDetectionFrame frame{};
  frame.mutate_sample_time_ns(now_ns);
  frame.mutate_camera_id(CameraIdFromName("front_left_camera"));
  frame.mutate_detection_count(1u);
  frame.mutate_sequence_count(seq);
  frame.mutate_valid(true);
  frame.mutable_detections()->Mutate(
      0u, world::ObjectDetection(kConfidence, kCenterUPx, kCenterVPx, kBoxPx,
                                 kBoxPx, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
                                 world::ObjectClass::GamePiece, false, false,
                                 true));
  return frame;
}

class WorldNodeTest : public ::testing::Test {
 protected:
  WorldNodeTest()
      : sim_(Sim::FromToml(kConfigToml)),
        node_(sim_.add<WorldTrackerNode>("world")) {}

  std::uint64_t NowNs() const {
    return static_cast<std::uint64_t>(sim_.now().nanos());
  }

  world::WorldState State() {
    auto s = sim_.latest<world::WorldState>(::world_tracker::topics::kState);
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  world::WorldTrackerStatus Status() {
    auto s = sim_.latest<world::WorldTrackerStatus>(
        ::world_tracker::topics::kStatus);
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  Sim sim_;
  WorldTrackerNode& node_;
};

// REQ-CONTRACT-25: observer matrix case 1 — live Pose3d and detections confirm
// a tracked 3D GamePiece on /world/state.
TEST_F(WorldNodeTest, PublishesFromALiveInput) {
  sim_.step(20ms);
  for (std::uint32_t seq = 1u; seq <= 3u; ++seq) {
    const std::uint64_t t = NowNs();
    sim_.publish("/ego_pose3d/state", MakePose3d(t));
    sim_.publish("/front_left_camera/event/detections", MakeFrame(t, seq));
    sim_.step(20ms);
  }
  const auto state = State();
  EXPECT_TRUE(state.valid());
  EXPECT_GE(state.object_count(), 1u);
  EXPECT_FALSE(Status().alert_warning_pose_stale());
  EXPECT_FALSE(Status().alert_warning_vision_stale());
}

// REQ-CONTRACT-25: observer matrix case 3 — stale Pose3d and vision raise
// health alerts without latching.
TEST_F(WorldNodeTest, StaleInputClearsValidity) {
  sim_.step(20ms);
  const std::uint64_t t = NowNs();
  sim_.publish("/ego_pose3d/state", MakePose3d(t));
  sim_.publish("/front_left_camera/event/detections", MakeFrame(t, 1u));
  sim_.step(20ms);
  ASSERT_FALSE(Status().alert_warning_pose_stale());

  sim_.step(300ms);
  const auto stale_status = Status();
  EXPECT_TRUE(stale_status.alert_warning_pose_stale());
  EXPECT_TRUE(stale_status.alert_warning_vision_stale());
}

// REQ-CONTRACT-18: observer matrix case 9 — bad parameter fails construction.
TEST(WorldParamsTest, BadParameterFailsConstruction) {
  const std::string bad = R"(
[robot]
name = "world_bad"
period_us = 20000
command_timeout_us = 100000

[subsystems.world]
period_us = 20000
cameras = []
)";
  Sim sim = Sim::FromToml(bad);
  EXPECT_THROW(sim.add<WorldTrackerNode>("world"), std::invalid_argument);
}

// REQ-RT-06: observer matrix case 12 — steady-state update() allocates nothing.
TEST_F(WorldNodeTest, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  sim_.step(20ms);
  for (std::uint32_t seq = 1u; seq <= 4u; ++seq) {
    const std::uint64_t t = NowNs();
    sim_.publish("/ego_pose3d/state", MakePose3d(t));
    sim_.publish("/front_left_camera/event/detections", MakeFrame(t, seq));
    AllocationProbe probe;
    probe.start();
    sim_.step(20ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
}

TEST(WorldBinaryTest, DescribeWorks) {
  const auto res = robot_testing::RunNodeFromEnv("--describe");
  EXPECT_EQ(res.status, 0) << res.output;
  EXPECT_NE(res.output.find("/world/state"), std::string::npos);
  EXPECT_NE(res.output.find("/world/status"), std::string::npos);
}

}  // namespace
