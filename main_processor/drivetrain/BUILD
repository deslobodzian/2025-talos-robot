load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node")

cc_library(
    name = "drivetrain",
    hdrs = ["drivetrain.h"],
    include_prefix = "drivetrain",
    strip_include_prefix = ".",
    # The integration tests run drivetrain with the real driver and autonomous.
    visibility = [
        "//main_processor/integration:__pkg__",
        "//main_processor/simulation/reefscape_2025:__pkg__",
    ],
    deps = [
        "@talos//frc/drivetrain:messages",
        "@talos//frc/drivetrain:swerve_drivetrain",
        "@talos//talOS/devices",
        "@talos//talOS/msgs:world",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["drivetrain.cc"],
    node_name = "drivetrain",
    visibility = ["//visibility:public"],
    deps = [":drivetrain"],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = [
        "testdata/drivetrain.toml",
        "testdata/robot.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":drivetrain",
        "//main_processor/testing:node_binary_test_support",
        "@googletest//:gtest_main",
        "@talos//frc/drivetrain:messages",
        "@talos//frc/kinematics:swerve",
        "@talos//talOS/configuration",
        "@talos//talOS/devices:testing",
        "@talos//talOS/introspection:describe",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)
