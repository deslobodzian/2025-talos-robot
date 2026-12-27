// The Studio Auto paths the autonomous routines follow, against the field's
// structures.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include "core/field_layout.hpp"
#include "frc/trajectory/spatial_path.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/geometry/footprint_clearance.h"
#include "vision/data/field_layout_2025.h"

namespace talos::config {
namespace {

using ::frc::trajectory::AllianceFlip;
using ::frc::trajectory::LoadSpatialPathFile;
using ::frc::trajectory::SpatialPath;
using ::talos::geometry::EvaluateFootprintClearance;
using ::talos::geometry::FootprintPose2d;
using ::talos::geometry::RectangularFootprint;

constexpr const char* kConfig = "main_processor/configuration/robot.toml";
// Over the bumpers, as mujoco/robot_params.toml models them.
constexpr RectangularFootprint kBumpers{.length_m = 0.85344,
                                        .width_m = 0.80264};
// Scoring at L4 puts the bumpers 0.12 m from the Reef's face.
constexpr double kMinReefClearanceM = 0.10;
constexpr double kMaxCurvatureRadPerM = 4.5;
constexpr double kStructureToleranceM = 0.001;
constexpr std::string_view kReefSuffix = "_reef";
constexpr double kTagSizeM = 0.1651;
constexpr int kBlueReefWallFaceTag = 21;

// The field with only its two Reefs: a path ends against a Station or the
// Processor's wall on purpose.
FieldConfig ReefsOnly(const RobotConfig& config) {
  FieldConfig field = *config.field;
  std::erase_if(field.keepouts, [](const FieldKeepout& keepout) {
    return !keepout.name.ends_with(kReefSuffix);
  });
  return field;
}

// REQ-DEV-51, REQ-DEV-57
TEST(TrajectoriesTest, ReefKeepoutStandsAtItsTag) {
  const auto config = ParseRobotConfig(kConfig);
  ASSERT_TRUE(config.field.has_value());
  ::vision::FieldLayout layout;
  std::string error;
  ASSERT_TRUE(::vision::LoadFieldLayoutFromJson(::vision::kFieldLayoutJson,
                                                kTagSizeM, &layout, &error))
      << error;
  const auto* tag = layout.FindTag(kBlueReefWallFaceTag);
  ASSERT_NE(tag, nullptr);
  const FieldConfig field = ReefsOnly(config);
  ASSERT_EQ(field.keepouts.size(), 2u);
  ASSERT_EQ(field.keepouts.front().name, "blue_reef");
  double face_x_m = field.length_m;
  for (const FieldPoint2d& vertex : field.keepouts.front().vertices) {
    face_x_m = std::min(face_x_m, vertex.x_m);
  }
  EXPECT_NEAR(face_x_m, tag->wpi_pose.x_m, kStructureToleranceM);
}

// REQ-R2, REQ-DEV-57
TEST(TrajectoriesTest, PathsKeepTheBumpersOffTheReefs) {
  const auto config = ParseRobotConfig(kConfig);
  ASSERT_TRUE(config.field.has_value());
  const FieldConfig field = ReefsOnly(config);
  ASSERT_EQ(field.keepouts.size(), 2u);
  const auto paths = config.trajectories.find("autonomous");
  ASSERT_NE(paths, config.trajectories.end());
  ASSERT_FALSE(paths->second.empty());
  for (const auto& [name, file] : paths->second) {
    SCOPED_TRACE(name);
    const auto blue = LoadSpatialPathFile(file);
    ASSERT_TRUE(blue.ok()) << blue.error;
    const SpatialPath red = blue.path.flipped(
        AllianceFlip::kRotate,
        {.length_m = field.length_m, .width_m = field.width_m});
    for (const SpatialPath* path : {&blue.path, &red}) {
      std::vector<FootprintPose2d> poses;
      for (const auto& sample : path->samples()) {
        poses.push_back({sample.x_m, sample.y_m, sample.heading_rad});
      }
      for (const auto& sample :
           EvaluateFootprintClearance(poses, kBumpers, field).samples) {
        // The other structures are the field's walls.
        if (!sample.structure_name.ends_with(kReefSuffix)) continue;
        EXPECT_GE(sample.clearance_m, kMinReefClearanceM)
            << sample.structure_name << " at (" << sample.pose.x_m << ", "
            << sample.pose.y_m << ")";
      }
    }
  }
}

// REQ-R2, REQ-DEV-57
TEST(TrajectoriesTest, PathsDoNotPenetrateAnyKeepoutOrPerimeter) {
  const auto config = ParseRobotConfig(kConfig);
  ASSERT_TRUE(config.field.has_value());
  const FieldConfig& field = *config.field;
  ASSERT_GE(field.keepouts.size(), 7u);
  const auto paths = config.trajectories.find("autonomous");
  ASSERT_NE(paths, config.trajectories.end());
  ASSERT_FALSE(paths->second.empty());
  for (const auto& [name, file] : paths->second) {
    SCOPED_TRACE(name);
    const auto blue = LoadSpatialPathFile(file);
    ASSERT_TRUE(blue.ok()) << blue.error;
    const SpatialPath red = blue.path.flipped(
        AllianceFlip::kRotate,
        {.length_m = field.length_m, .width_m = field.width_m});
    for (const SpatialPath* path : {&blue.path, &red}) {
      std::vector<FootprintPose2d> poses;
      for (const auto& sample : path->samples()) {
        poses.push_back({sample.x_m, sample.y_m, sample.heading_rad});
      }
      const auto eval =
          EvaluateFootprintClearance(poses, kBumpers, field, /*margin_m=*/0.0);
      EXPECT_FALSE(eval.collided)
          << eval.structure_name << " clearance=" << eval.min_clearance_m
          << " m at (" << eval.worst_pose.x_m << ", " << eval.worst_pose.y_m
          << ", yaw=" << eval.worst_pose.yaw_rad << ")";
      for (const auto& sample : eval.samples) {
        EXPECT_GE(sample.clearance_m, 0.0)
            << sample.structure_name << " at (" << sample.pose.x_m << ", "
            << sample.pose.y_m << ")";
      }
    }
  }
}

// REQ-R4, REQ-DEV-57: every autonomous path is configured and free of hairpin
// curvature spikes (> 4.5 rad/m).
TEST(TrajectoriesTest, AllAutonomousPathsArePresentAndSmooth) {
  const auto config = ParseRobotConfig(kConfig);
  const auto paths = config.trajectories.find("autonomous");
  ASSERT_NE(paths, config.trajectories.end());
  for (const char* expected :
       {"algae_to_processor", "mark_1_to_reef_kl", "reef_a_to_algae_f3",
        "reef_a_to_mark_1", "reef_a_to_station", "start_to_reef_a",
        "station_to_reef_b"}) {
    EXPECT_TRUE(paths->second.contains(expected)) << "missing path " << expected;
  }
  for (const auto& [name, file] : paths->second) {
    SCOPED_TRACE(name);
    const auto loaded = LoadSpatialPathFile(file);
    ASSERT_TRUE(loaded.ok()) << loaded.error;
    for (const auto& sample : loaded.path.samples()) {
      EXPECT_LE(std::abs(sample.curvature_radpm), kMaxCurvatureRadPerM)
          << "s=" << sample.s_m << " m at (" << sample.x_m << ", " << sample.y_m
          << ")";
    }
  }
}

}  // namespace
}  // namespace talos::config
