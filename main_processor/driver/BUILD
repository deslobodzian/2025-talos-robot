load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["driver_message.fbs"],
    topics = {
        "state": "/driver/state",
        "status": "/driver/status",
    },
)

cc_library(
    name = "driver",
    hdrs = ["driver.h"],
    include_prefix = "driver",
    strip_include_prefix = ".",
    # The teleop-chain integration test runs driver with the real drivetrain.
    visibility = [
        "//main_processor/integration:__pkg__",
        "//main_processor/simulation/reefscape_2025:__pkg__",
    ],
    deps = [
        ":messages",
        "@talos//frc/driver:driver_controls",
        "@talos//frc/driver:teleop_drive",
        "@talos//frc/drivetrain:messages",
        "@talos//talOS/devices",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["driver.cc"],
    node_name = "driver",
    visibility = ["//visibility:public"],
    deps = [":driver"],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = [
        "testdata/robot.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":driver",
        "//main_processor/testing:node_binary_test_support",
        "@googletest//:gtest_main",
        "@talos//frc/drivetrain:messages",
        "@talos//talOS/devices:testing",
        "@talos//talOS/driver_station",
        "@talos//talOS/introspection:describe",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)
