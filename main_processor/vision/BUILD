load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_python//python:defs.bzl", "py_test")
load("@talos//talOS/build:contract.bzl", "talos_node")
load("@talos_vision//:vision_node.bzl", "talos_vision_server")
load("//:tools/theia_prebuilt.bzl", "theia_bool_flag", "theia_prebuilt_node")

package(default_visibility = ["//visibility:public"])

# Pass `--//main_processor/vision:from_source` to compile Theia from local
# sources (e.g. while developing `vision/`); defaults to False (prebuilt binary).
theia_bool_flag(
    name = "from_source",
    build_setting_default = False,
)

config_setting(
    name = "use_source",
    flag_values = {":from_source": "true"},
)

# Default: prebuilt -O3/-O2 Theia binary from deslobodzian/theia Releases
# (skips compiling ~208 @vision / @gpu_apriltags / Metal targets locally).
theia_prebuilt_node(
    name = "vision_prebuilt",
    binary = "@theia_prebuilt//:vision_bin",
    data = [
        "//main_processor/vision/data:2025-reefscape-welded-centre.json",
    ],
    node_name = "vision",
    node_target = "//main_processor/vision:vision",
)

# Opt-in source build for local Theia development.
talos_vision_server(
    name = "vision_from_source",
    data = [
        "//main_processor/vision/data:2025-reefscape-welded-centre.json",
    ],
    node_name = "vision",
)

# Wrap the selected implementation in a concrete `talos_node` so the output
# executable always lands at `bazel-bin/main_processor/vision/vision`.
talos_node(
    name = "vision",
    binary = select({
        ":use_source": ":vision_from_source",
        "//conditions:default": ":vision_prebuilt",
    }),
    language = "cpp",
    node_name = "vision",
    node_target = "//main_processor/vision:vision",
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
        "testdata/robot.toml",
        "testdata/robot_physics_sim.toml",
        "testdata/vision.toml",
        ":vision",
    ],
    env = {
        "VISION_NODE": "$(rlocationpath :vision)",
        "ROBOT_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "PHYSICS_SIM_CONFIG": "$(rlocationpath testdata/robot_physics_sim.toml)",
    },
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)
