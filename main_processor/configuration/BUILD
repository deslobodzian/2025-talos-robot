load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_graph_test")
load("@talos//tools:sync_manifest.bzl", "manifest_sync_test")
load(":robot_field_manifest.bzl", FIELD_CONFIG_FILES = "CONFIG_FILES", FIELD_NODES = "NODES")
load(":robot_manifest.bzl", "CONFIG_FILES", "NODES")
load(":robot_physics_sim_manifest.bzl", PHYSICS_CONFIG_FILES = "CONFIG_FILES", PHYSICS_NODES = "NODES")

package(default_visibility = ["//visibility:public"])

exports_files([
    "auto_actions.json",
    "robot.toml",
    "robot_field.toml",
    "robot_physics_sim.toml",
])

exports_files(glob(["subsystems/*.toml"]))

exports_files(glob(["fields/*.toml"]))

exports_files(glob(
    ["trajectories/*"],
    allow_empty = True,
))

filegroup(
    name = "robot_config",
    srcs = ["robot.toml"] + CONFIG_FILES,
)

filegroup(
    name = "robot_physics_sim_config",
    srcs = ["robot_physics_sim.toml"] + PHYSICS_CONFIG_FILES,
)

cc_test(
    name = "config_golden_test",
    size = "small",
    srcs = ["config_golden_test.cc"],
    data = [
        "//main_processor/configuration/mujoco:robot_params.toml",
        "robot_field.toml",
        "robot_physics_sim.toml",
        ":robot_config",
    ] + PHYSICS_CONFIG_FILES,
    deps = [
        "//main_processor/vision/data:field_layout_2025",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
        "@talos//frc/kinematics:swerve",
        "@talos//talOS/configuration",
        "@talos//talOS/configuration:xbox_symbols",
        "@talos//talOS/telemetry:dashboard_layout",
        "@vision//core:field_layout",
    ],
)

cc_test(
    name = "trajectories_test",
    size = "small",
    srcs = ["trajectories_test.cc"],
    data = [":robot_config"],
    deps = [
        "//main_processor/vision/data:field_layout_2025",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
        "@talos//frc/trajectory",
        "@talos//talOS/configuration",
        "@talos//talOS/configuration:field_config",
        "@talos//talOS/geometry:footprint_clearance",
        "@vision//core:field_layout",
    ],
)

talos_graph_test(
    name = "graph_test",
    config = "robot.toml",
    data = CONFIG_FILES,
    nodes = NODES,
    tags = [
        "no_asan",
        "no_tsan",
    ],
)

manifest_sync_test(
    name = "manifest_sync_test",
    config = "robot.toml",
    config_files = CONFIG_FILES,
    manifest = "robot_manifest.bzl",
)

talos_graph_test(
    name = "field_graph_test",
    config = "robot_field.toml",
    data = FIELD_CONFIG_FILES,
    nodes = FIELD_NODES,
    tags = [
        "no_asan",
        "no_tsan",
    ],
)

manifest_sync_test(
    name = "field_manifest_sync_test",
    config = "robot_field.toml",
    config_files = FIELD_CONFIG_FILES,
    manifest = "robot_field_manifest.bzl",
)

talos_graph_test(
    name = "physics_sim_graph_test",
    config = "robot_physics_sim.toml",
    data = PHYSICS_CONFIG_FILES,
    nodes = PHYSICS_NODES,
    tags = [
        "no_asan",
        "no_tsan",
    ],
)

manifest_sync_test(
    name = "physics_sim_manifest_sync_test",
    config = "robot_physics_sim.toml",
    config_files = PHYSICS_CONFIG_FILES,
    manifest = "robot_physics_sim_manifest.bzl",
)
