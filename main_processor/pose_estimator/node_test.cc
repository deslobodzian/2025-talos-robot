// 2025-robot pose estimator node tests: observer matrix (cases 1, 3, 9, 12),
// parameter validation, and binary --describe / --sim --replay checks.
//
// Deep EKF math and REQ-CONTRACT-26 coverage live in
// @talos//frc/pose_estimator:{se2_ekf_test,pose_estimator_node_test}.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/pose_estimator/pose_estimator_node.h"
#include "geometry/geometry_generated.h"
#include "pose_estimator/pose_estimator_message_generated.h"
#include "pose_estimator/topics.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace {

using namespace std::chrono_literals;
using frc::pose_estimator::PoseEstimatorNode;
using rules_cc::cc::runfiles::Runfiles;
using talos::driver_station::Alliance;
using talos::testing::AllocationProbe;
using talos::testing::Sim;
using talos::testing::SimHardware;

constexpr double kTickS = 0.005;
constexpr double kFieldLengthM = 17.548;
constexpr double kFieldWidthM = 8.052;
constexpr double kPoseTolM = 1e-3;

std::string RobotToml(std::string_view backend, std::string_view extra = "",
                      bool four_modules = true) {
  std::string out = R"(
[robot]
name = "pose_estimator_test"
period_us = 20000
command_timeout_us = 100000

[field]
length_m = 17.548
width_m = 8.052

[subsystems.pose_estimator]
period_us = 5000
backend = ")";
  out += backend;
  out += R"("
cameras = ["front_camera", "back_camera"]
)";
  out += extra;
  out += R"(

[subsystems.drivetrain]
period_us = 5000

[subsystems.drivetrain.geometry]
modules = [
  { x_m = -0.30, y_m = 0.30 },
  { x_m = -0.30, y_m = -0.30 },
  { x_m = 0.30, y_m = 0.30 },
)";
  if (four_modules) {
    out += "  { x_m = 0.30, y_m = -0.30 },\n";
  }
  out += R"(]

[subsystems.drivetrain.motors.front_left_drive]
type = "TalonFX"
bus = "test"
can_id = 1
)";
  return out;
}

drivetrain::DrivetrainState MakeDriveState(std::uint64_t sample_time_ns,
                                           double distance_m,
                                           double vx_mps = 0.0) {
  const geometry::SwerveModulePosition mod(distance_m, 0.0);
  return drivetrain::DrivetrainState(sample_time_ns, /*enabled=*/false,
                                     /*modules_valid=*/true, /*yaw_valid=*/true,
                                     vx_mps, 0.0, 0.0, 0.0, mod, mod, mod, mod);
}

class PoseEstimatorNodeTest : public ::testing::Test {
 protected:
  PoseEstimatorNodeTest()
      : sim_(Sim::FromToml(RobotToml("ekf"))),
        hw_(sim_),
        node_(sim_.add<PoseEstimatorNode>("pose_estimator")) {
    talos::driver_station::DriverStationData ds{};
    ds.fms.flags = talos::driver_station::kDsAttached;
    ds.fms.alliance = Alliance::kBlue;
    ds.fms.station = 1;
    hw_.enable(false);
    hw_.set_driver_station(ds);
    sim_.step(5ms);
    sim_.publish(drivetrain::topics::kState, MakeDriveState(NowNs(), 0.0));
    sim_.step(5ms);
  }

  std::uint64_t NowNs() const {
    return static_cast<std::uint64_t>(sim_.now().nanos());
  }

  void DriveForward(double vx_mps, int ticks) {
    for (int i = 0; i < ticks; ++i) {
      dist_m_ += vx_mps * kTickS;
      sim_.publish(drivetrain::topics::kState,
                   MakeDriveState(NowNs(), dist_m_, vx_mps));
      sim_.step(5ms);
    }
  }

  geometry::PoseEstimate Estimate() {
    auto s =
        sim_.latest<geometry::PoseEstimate>(::pose_estimator::topics::kState);
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  Sim sim_;
  SimHardware hw_;
  PoseEstimatorNode& node_;
  double dist_m_{0.0};
};

// REQ-CONTRACT-26: observer matrix case 1 — live input produces valid estimate.
TEST_F(PoseEstimatorNodeTest, PublishesFromALiveInput) {
  DriveForward(1.0, 80);
  const auto est = Estimate();
  EXPECT_TRUE(est.valid());
  EXPECT_TRUE(est.localized());
  EXPECT_NEAR(est.pose().x_m(), 0.4, kPoseTolM);
  EXPECT_NEAR(est.pose().y_m(), 0.0, kPoseTolM);
  EXPECT_NEAR(est.pose().yaw_rad(), 0.0, kPoseTolM);
  EXPECT_DOUBLE_EQ(est.velocity().vx_mps(), 1.0);
  EXPECT_LE(est.pose().x_m(), kFieldLengthM);
  EXPECT_LE(est.pose().y_m(), kFieldWidthM);
}

// REQ-CONTRACT-26: observer matrix case 3 — stale input clears validity and
// holds pose until a fresh sample arrives.
TEST_F(PoseEstimatorNodeTest, StaleInputClearsValidity) {
  DriveForward(1.0, 40);
  const double held_x_m = Estimate().pose().x_m();
  ASSERT_TRUE(Estimate().valid());

  sim_.step(200ms);
  const auto stale = Estimate();
  EXPECT_FALSE(stale.valid());
  EXPECT_NEAR(stale.pose().x_m(), held_x_m, 1e-9);
  EXPECT_DOUBLE_EQ(stale.velocity().vx_mps(), 0.0);

  DriveForward(1.0, 1);
  const auto recovered = Estimate();
  EXPECT_TRUE(recovered.valid());
  EXPECT_NEAR(recovered.pose().x_m(), dist_m_, kPoseTolM);
}

// REQ-CONTRACT-18: observer matrix case 9 — bad parameters fail construction.
TEST(PoseEstimatorParamsTest, BadParameterFailsConstruction) {
  const std::pair<std::string, std::string> cases[] = {
      {"backend", RobotToml("unknown_backend")},
      {"max_observation_age_us",
       RobotToml("ekf", "max_observation_age_us = 2000000")},
      {"geometry", RobotToml("ekf", "", /*four_modules=*/false)},
      {"factor_graph.prior_std_x_m",
       RobotToml("ekf", "factor_graph.prior_std_x_m = 0.0")},
      {"initial_x_m", RobotToml("ekf", "initial_x_m = nan")},
  };
  for (const auto& [key, toml_text] : cases) {
    SCOPED_TRACE(key);
    Sim sim = Sim::FromToml(toml_text);
    EXPECT_THROW(sim.add<PoseEstimatorNode>("pose_estimator"),
                 std::invalid_argument);
  }
}

// REQ-RT-06: observer matrix case 12 — steady-state update() allocates nothing.
TEST_F(PoseEstimatorNodeTest, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  DriveForward(1.0, 4);
  for (int i = 0; i < 4; ++i) {
    dist_m_ += 1.0 * kTickS;
    sim_.publish(drivetrain::topics::kState,
                 MakeDriveState(NowNs(), dist_m_, 1.0));
    AllocationProbe probe;
    probe.start();
    sim_.step(5ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
}

TEST(PoseEstimatorBinaryTest, DescribeAndReplayWork) {
  std::string err;
  std::unique_ptr<Runfiles> rf(Runfiles::CreateForTest(&err));
  ASSERT_NE(rf, nullptr) << err;
  const char* bin_env = std::getenv("POSE_ESTIMATOR_BINARY");
  const char* cfg_env = std::getenv("POSE_ESTIMATOR_CONFIG");
  ASSERT_NE(bin_env, nullptr);
  ASSERT_NE(cfg_env, nullptr);
  const std::string bin = rf->Rlocation(bin_env);
  const std::string cfg = rf->Rlocation(cfg_env);
  ASSERT_FALSE(bin.empty());
  ASSERT_FALSE(cfg.empty());

  const std::string describe_cmd =
      "'" + bin + "' --describe --config '" + cfg + "' >/dev/null";
  EXPECT_EQ(std::system(describe_cmd.c_str()), 0);

  const std::string log =
      (std::filesystem::path(::testing::TempDir()) / "pose_estimator.tlog")
          .string();
  const std::string sim_cmd = "'" + bin + "' --sim --duration-s 1 --config '" +
                              cfg + "' --log '" + log + "' >/dev/null";
  ASSERT_EQ(std::system(sim_cmd.c_str()), 0);
  const std::string replay_cmd =
      "'" + bin + "' --replay '" + log + "' --config '" + cfg + "' >/dev/null";
  EXPECT_EQ(std::system(replay_cmd.c_str()), 0);
}

}  // namespace
