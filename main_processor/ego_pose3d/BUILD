load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node")

talos_cc_node(
    name = "node",
    srcs = ["node.cc"],
    node_name = "ego_pose3d",
    visibility = ["//visibility:public"],
    deps = [
        "@talos//frc/pose_estimator:ego_pose3d_cc",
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
        "@talos//frc/pose_estimator:ego_pose3d_cc",
        "@talos//talOS/msgs:geometry",
        "@talos//talOS/msgs:world",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
    ],
)
