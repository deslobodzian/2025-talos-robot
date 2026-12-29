load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node")

talos_cc_node(
    name = "node",
    srcs = ["node.cc"],
    node_name = "pose_estimator",
    visibility = ["//visibility:public"],
    deps = [
        "@talos//frc/pose_estimator:pose_estimator_cc",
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
        "POSE_ESTIMATOR_BINARY": "$(rlocationpath :node)",
        "POSE_ESTIMATOR_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = [
        "//main_processor/testing:node_binary_test_support",
        "@googletest//:gtest_main",
        "@talos//frc/drivetrain:messages",
        "@talos//frc/pose_estimator:messages",
        "@talos//frc/pose_estimator:pose_estimator_cc",
        "@talos//talOS/devices:testing",
        "@talos//talOS/driver_station",
        "@talos//talOS/msgs:geometry",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
    ],
)
