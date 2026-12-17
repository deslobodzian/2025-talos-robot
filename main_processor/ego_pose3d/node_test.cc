// 2025-robot 3D ego pose node tests: observer matrix (cases 1, 3, 9, 12),
// attitude fusion, and standalone --describe check.
//
// Deep attitude/altitude edge coverage lives in
// @talos//frc/pose_estimator:ego_pose3d_node_test.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "frc/pose_estimator/ego_pose3d_node.h"
#include "geometry/geometry_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "main_processor/testing/node_binary_test_support.h"
#include "world/world_generated.h"

namespace {

using namespace std::chrono_literals;
using frc::pose_estimator::EgoPose3dNode;
using talos::testing::AllocationProbe;
using talos::testing::Sim;

constexpr double kPoseXM = 3.25;
constexpr double kPoseYM = 2.10;
constexpr double kPoseYawRad = 0.75;
constexpr double kRollRad = 0.08;
constexpr double kPitchRad = -0.05;
constexpr double kTol = 1e-9;

constexpr const char* kConfigToml = R"(
[robot]
name = "ego_pose3d_test"
period_us = 10000
command_timeout_us = 100000

[subsystems.ego_pose3d]
period_us = 10000
pose_timeout_us = 100000
attitude_timeout_us = 100000
altitude_timeout_us = 200000
max_attitude_rate_radps = 25.0
)";

geometry::PoseEstimate MakePose(std::uint64_t now_ns, double x_m, double y_m,
                                double yaw_rad) {
  return geometry::PoseEstimate(
      now_ns, geometry::Pose2d(x_m, y_m, yaw_rad),
      geometry::Twist2d(0.5, -0.2, 0.3), /*valid=*/true, /*localized=*/true, 0u,
      0u);
}

class EgoPose3dNodeTest : public ::testing::Test {
 protected:
  EgoPose3dNodeTest()
      : sim_(Sim::FromToml(kConfigToml)),
        node_(sim_.add<EgoPose3dNode>("ego_pose3d")) {}

  std::uint64_t NowNs() const {
    return static_cast<std::uint64_t>(sim_.now().nanos());
  }

  world::Pose3d State() {
    auto s = sim_.latest<world::Pose3d>("/ego_pose3d/state");
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  Sim sim_;
  EgoPose3dNode& node_;
};

// REQ-CONTRACT-25: observer matrix case 1 — live SE(2) pose and Pigeon2
// attitude fuse into valid 6-DoF Pose3d.
TEST_F(EgoPose3dNodeTest, PublishesFromALiveInput) {
  sim_.step(10ms);
  const std::uint64_t t = NowNs();
  sim_.publish("/pose_estimator/state",
               MakePose(t, kPoseXM, kPoseYM, kPoseYawRad));
  sim_.publish("/drivetrain/state/attitude",
               world::ChassisAttitude(t, kRollRad, kPitchRad, true));
  sim_.step(10ms);

  const auto fused = State();
  EXPECT_TRUE(fused.valid());
  EXPECT_TRUE(fused.attitude_valid());
  EXPECT_NEAR(fused.x_m(), kPoseXM, kTol);
  EXPECT_NEAR(fused.y_m(), kPoseYM, kTol);
  EXPECT_NEAR(fused.yaw_rad(), kPoseYawRad, kTol);
  EXPECT_NEAR(fused.roll_rad(), kRollRad, kTol);
  EXPECT_NEAR(fused.pitch_rad(), kPitchRad, kTol);
}

// REQ-CONTRACT-25: observer matrix case 3 — stale input clears validity.
TEST_F(EgoPose3dNodeTest, StaleInputClearsValidity) {
  sim_.step(10ms);
  const std::uint64_t t = NowNs();
  sim_.publish("/pose_estimator/state",
               MakePose(t, kPoseXM, kPoseYM, kPoseYawRad));
  sim_.step(10ms);
  ASSERT_TRUE(State().valid());

  sim_.step(150ms);
  EXPECT_FALSE(State().valid());
}

// REQ-CONTRACT-18: observer matrix case 9 — bad parameter fails construction.
TEST(EgoPose3dParamsTest, BadParameterFailsConstruction) {
  const std::string bad = R"(
[robot]
name = "ego_pose3d_bad"
period_us = 10000
command_timeout_us = 100000

[subsystems.ego_pose3d]
period_us = 10000
pose_timeout_us = 0
)";
  Sim sim = Sim::FromToml(bad);
  EXPECT_THROW(sim.add<EgoPose3dNode>("ego_pose3d"), std::invalid_argument);
}

// REQ-RT-06: observer matrix case 12 — steady-state update() allocates nothing.
TEST_F(EgoPose3dNodeTest, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  sim_.step(10ms);
  for (int i = 0; i < 4; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish("/pose_estimator/state",
                 MakePose(t, kPoseXM, kPoseYM, kPoseYawRad));
    sim_.publish(
        "/drivetrain/state/attitude",
        world::ChassisAttitude(t, kRollRad, kPitchRad, true));
    AllocationProbe probe;
    probe.start();
    sim_.step(10ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
}

TEST(EgoPose3dBinaryTest, DescribeWorks) {
  const auto res = robot_testing::RunNodeFromEnv("--describe");
  EXPECT_EQ(res.status, 0) << res.output;
  EXPECT_NE(res.output.find("/ego_pose3d/state"), std::string::npos);
}

}  // namespace
