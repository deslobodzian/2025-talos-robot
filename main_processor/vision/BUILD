load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_python//python:defs.bzl", "py_test")
load("@talos_vision//:vision_node.bzl", "talos_vision_server")

package(default_visibility = ["//visibility:public"])

# Unified multi-camera Theia VisionServer talOS subsystem node (`vision`).
# Publishes `/vision/state/<cam>` (geometry::PoseObservation), `/vision/status`
# (vision::VisionStatus), and `/vision/event/detections`
# (world::ObjectDetectionFrame), while serving the Theia Web UI on :5806.
talos_vision_server(
    name = "vision",
    data = [
        "//main_processor/vision/data:2025-reefscape-welded-centre.json",
    ],
)

cc_library(
    name = "stepped_vision",
    testonly = True,
    srcs = ["stepped_vision.cc"],
    hdrs = ["stepped_vision.h"],
    implementation_deps = [
        "//main_processor/vision/data:field_layout_2025",
        "@gpu_apriltags//:pose",
        "@talos//talOS/hardware:sim_messages",
        "@talos//talOS/hardware:sim_vision_id",
        "@talos//talOS/msgs:geometry",
        "@vision//core:detector_hdr",
        "@vision//core:field_layout",
        "@vision//core:frame",
        "@vision//core:pipeline",
    ],
    include_prefix = "vision",
    strip_include_prefix = ".",
    visibility = ["//main_processor/simulation/reefscape_2025:__pkg__"],
    deps = ["@talos//talOS/node"],
)

py_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.py"],
    data = [
        ":vision",
        "testdata/robot.toml",
        "testdata/robot_physics_sim.toml",
        "testdata/vision.toml",
    ],
    env = {
        "VISION_NODE": "$(rlocationpath :vision)",
        "ROBOT_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "PHYSICS_SIM_CONFIG": "$(rlocationpath testdata/robot_physics_sim.toml)",
    },
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)
