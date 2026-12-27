#include "vision/stepped_vision.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/detector.hpp"
#include "core/field_layout.hpp"
#include "core/frame.hpp"
#include "geometry/geometry_generated.h"
#include "gpu_apriltags/camera_model.hpp"
#include "gpu_apriltags/pose.hpp"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/hardware/sim_vision_id.h"
#include "talOS/node/params.h"
#include "vision/data/field_layout_2025.h"

namespace stepped_vision {
namespace {

constexpr std::size_t kCorners = 4;
constexpr double kCertainMargin = 100.0;  // a tag no detector could doubt
// The synthetic calibration error Theia's server records for camera i of a
// simulated rig, which the solver's covariance floors on.
constexpr double kCalibrationBasePx = 0.21;
constexpr double kCalibrationStepPx = 0.03;

using Tags = std::vector<vision::RenderedTagGroundTruth>;

// Answers with the tags already projected for this frame.
class ProjectedTagBackend final : public vision::DetectorBackend {
 public:
  explicit ProjectedTagBackend(std::shared_ptr<const Tags> tags)
      : tags_{std::move(tags)} {}

  std::string name() const override { return "stepped-sim"; }
  bool is_gpu() const override { return false; }
  vision::BackendDetectionOutput Detect(
      const std::uint8_t*, std::uint32_t, std::uint32_t, std::uint32_t,
      const gpu_apriltags::CameraModel&) override {
    vision::BackendDetectionOutput out;
    for (const vision::RenderedTagGroundTruth& tag : *tags_) {
      vision::TagDetection seen;
      seen.tag_id = tag.tag_id;
      seen.family = "tag36h11";
      seen.hamming = 0;
      seen.decision_margin = kCertainMargin;
      seen.corners_px = tag.corners_px;
      for (const auto& corner : tag.corners_px) {
        seen.center_px[0] += corner[0] / kCorners;
        seen.center_px[1] += corner[1] / kCorners;
      }
      seen.valid = true;
      out.tags.push_back(std::move(seen));
    }
    return out;
  }
  void UpdateSettings(const vision::DetectorSettings&) override {}

 private:
  std::shared_ptr<const Tags> tags_;
};

struct Camera {
  std::uint32_t id;  // in sim::VisionVisibility
  gpu_apriltags::CameraModel model;
  vision::CameraExtrinsics mount;
  vision::SyntheticRenderOptions visibility;
  std::normal_distribution<double> pixel_noise_px;
  std::mt19937_64 random;
  std::shared_ptr<Tags> tags;
  std::unique_ptr<vision::VisionPipeline> pipeline;
  std::uint64_t frames;
  talos::Publisher<geometry::PoseObservation> pose;
};

gpu_apriltags::SE3 PoseOf(const sim::ChassisPose& pose) {
  const auto rotation = [](double angle_rad, int axis) {
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    if (axis == 0) return gpu_apriltags::Mat3{1, 0, 0, 0, c, -s, 0, s, c};
    if (axis == 1) return gpu_apriltags::Mat3{c, 0, s, 0, 1, 0, -s, 0, c};
    return gpu_apriltags::Mat3{c, -s, 0, s, c, 0, 0, 0, 1};
  };
  gpu_apriltags::SE3 field_robot;
  field_robot.R = gpu_apriltags::mat3_mul(
      rotation(pose.yaw_rad(), 2),
      gpu_apriltags::mat3_mul(rotation(pose.pitch_rad(), 1),
                              rotation(pose.roll_rad(), 0)));
  field_robot.t = {pose.x_m(), pose.y_m(), pose.z_m()};
  return field_robot;
}

}  // namespace

struct SteppedVision::Impl {
  explicit Impl(talos::Node& node)
      : chassis{node.subscribe<sim::ChassisPose>(sim::topics::kChassis)},
        visibility{
            node.subscribe<sim::VisionVisibility>(sim::topics::kVision)} {
    std::string error;
    const talos::Params params(node);
    if (!vision::LoadFieldLayoutFromJson(vision::kFieldLayoutJson,
                                         params.positive("tag_size_m"), &layout,
                                         &error)) {
      throw std::invalid_argument("stepped_vision: field layout: " + error);
    }
    const auto names = params.get<std::vector<std::string>>("camera_names");
    for (std::size_t i = 0; i < names.size(); ++i) {
      AddCamera(node, params, names[i], i);
    }
  }

  void AddCamera(talos::Node& node, const talos::Params& params,
                 const std::string& name, std::size_t i) {
    const talos::Params cam = params.section("cameras").section(name);
    const int width = cam.positive_int("width");
    const int height = cam.positive_int("height");

    vision::PipelineConfig config;
    config.camera_id = static_cast<std::uint32_t>(i);
    config.camera_name = name;
    config.camera_model = gpu_apriltags::CameraModel::make_pinhole(
        cam.positive("fx"), cam.positive("fy"), cam.finite("cx"),
        cam.finite("cy"), width, height);
    config.extrinsics = vision::CameraExtrinsics{
        cam.finite("x_m"),      cam.finite("y_m"),       cam.finite("z_m"),
        cam.finite("roll_rad"), cam.finite("pitch_rad"), cam.finite("yaw_rad")};
    config.layout = layout;
    config.calibration_reproj_error_px =
        kCalibrationBasePx + kCalibrationStepPx * static_cast<double>(i);
    config.max_tag_range_m = params.positive("max_range_m");
    config.default_corner_sigma_px = params.positive("pixel_std_px");
    config.floor_z_std_m = params.non_negative("floor_z_std_m");
    config.floor_tilt_std_rad = params.non_negative("floor_tilt_std_rad");
    config.mount_angle_std_rad = params.non_negative("mount_angle_std_rad");
    config.mount_translation_std_m =
        params.non_negative("mount_translation_std_m");
    config.min_xy_std_m = params.non_negative("min_xy_std_m");
    config.min_yaw_std_rad = params.non_negative("min_yaw_std_rad");

    vision::SyntheticRenderOptions seen;
    seen.max_range_m = config.max_tag_range_m;
    seen.min_facing_cos = params.in_range("facing_min", 0.0, 1.0);
    seen.min_tag_edge_px = params.positive("min_tag_px");

    auto tags = std::make_shared<Tags>();
    auto pipeline = std::make_unique<vision::VisionPipeline>(
        config, std::make_shared<ProjectedTagBackend>(tags));
    blank.resize(std::max(blank.size(), static_cast<std::size_t>(width) *
                                            static_cast<std::size_t>(height)));
    cameras.push_back(Camera{
        .id = talos::hardware::sim::VisionCameraId(name),
        .model = config.camera_model,
        .mount = *config.extrinsics,
        .visibility = seen,
        .pixel_noise_px =
            std::normal_distribution<double>{
                0.0, params.non_negative("pixel_noise_std")},
        .random = std::mt19937_64{static_cast<std::uint64_t>(
            cam.get<std::int64_t>("rng_seed"))},
        .tags = std::move(tags),
        .pipeline = std::move(pipeline),
        .frames = 0,
        .pose = node.publish<geometry::PoseObservation>("state/" + name)});
  }

  std::optional<std::uint64_t> VisibleTags(const Camera& camera) const {
    for (std::uint32_t i = 0; i < visibility->camera_count(); ++i) {
      if (visibility->camera_id()->Get(i) == camera.id) {
        return visibility->visible_tag_mask()->Get(i);
      }
    }
    return std::nullopt;
  }

  void Capture(Camera& camera, const gpu_apriltags::SE3& field_robot,
               std::uint64_t sample_time_ns) {
    camera.visibility.visible_tag_mask = VisibleTags(camera);
    *camera.tags = vision::ProjectFieldTags(layout, camera.model, camera.mount,
                                            field_robot, camera.visibility);
    for (vision::RenderedTagGroundTruth& tag : *camera.tags) {
      for (auto& corner : tag.corners_px) {
        corner[0] += camera.pixel_noise_px(camera.random);
        corner[1] += camera.pixel_noise_px(camera.random);
      }
    }
    if (camera.tags->empty()) return;

    vision::FrameMetadata meta;
    meta.sequence_number = ++camera.frames;
    meta.capture_time_ns = static_cast<std::int64_t>(sample_time_ns);
    meta.raw_timestamp_ns = meta.capture_time_ns;
    meta.width = static_cast<std::uint32_t>(camera.model.width);
    meta.height = static_cast<std::uint32_t>(camera.model.height);
    meta.stride = meta.width;
    const vision::FrameResult result = camera.pipeline->ProcessFrame(
        vision::Frame::Borrowed(meta, blank.data(), blank.size()));
    const auto& pose = result.pose;
    // The poses Theia's server publishes as valid.
    const bool trusted = result.pose_trust == "multi_tag" ||
                         result.pose_trust == "single_tag_low_trust";
    if (!result.success || !pose.valid || !trusted || pose.tag_count == 0 ||
        !std::isfinite(pose.pose_2d.x_m) || !std::isfinite(pose.pose_2d.y_m) ||
        !std::isfinite(pose.pose_2d.yaw_rad)) {
      return;
    }
    camera.pose.send(geometry::PoseObservation{
        sample_time_ns,
        geometry::Pose2d{pose.pose_2d.x_m, pose.pose_2d.y_m,
                         pose.pose_2d.yaw_rad},
        pose.x_std_m, pose.y_std_m, pose.yaw_std_rad,
        static_cast<std::uint32_t>(pose.tag_count), true});
  }

  talos::Subscription<sim::ChassisPose> chassis;
  talos::Subscription<sim::VisionVisibility> visibility;
  vision::FieldLayout layout;
  std::vector<std::uint8_t> blank;  // the image no detector reads
  std::vector<Camera> cameras;
};

SteppedVision::SteppedVision(talos::Node& node)
    : impl_{std::make_unique<Impl>(node)} {}
SteppedVision::~SteppedVision() = default;

void SteppedVision::update() {
  Impl& impl = *impl_;
  if (!impl.visibility.updated() || !impl.chassis.fresh()) return;
  const sim::ChassisPose& chassis = impl.chassis.value();
  const gpu_apriltags::SE3 field_robot = PoseOf(chassis);
  for (Camera& camera : impl.cameras) {
    impl.Capture(camera, field_robot, chassis.sample_time_ns());
  }
}

}  // namespace stepped_vision
