load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node")

talos_cc_node(
    name = "node",
    srcs = ["node.cc"],
    node_name = "world",
    visibility = ["//visibility:public"],
    deps = [
        "@talos//frc/perception/world_tracker:world_tracker_node",
    ],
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
        "//main_processor/testing:node_binary_test_support",
        "@googletest//:gtest_main",
        "@talos//frc/perception/world_tracker:topics",
        "@talos//frc/perception/world_tracker:world_tracker_node",
        "@talos//talOS/msgs:world",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
    ],
)
