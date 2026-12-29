load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["end_effector.fbs"],
    topics = {
        "state": "/end_effector/state",
    },
    visibility = ["//visibility:public"],
)

cc_library(
    name = "end_effector",
    hdrs = ["end_effector.h"],
    include_prefix = "end_effector",
    strip_include_prefix = ".",
    visibility = [
        "//main_processor/simulation/reefscape_2025:__pkg__",
        "//main_processor/superstructure:__pkg__",
    ],
    deps = [
        ":messages",
        "//main_processor/end_effector/control:intake_controller",
        "@talos//talOS/devices",
        "@talos//talOS/mechanisms",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["end_effector.cc"],
    node_name = "end_effector",
    visibility = ["//visibility:public"],
    deps = [":end_effector"],
)

cc_test(
    name = "end_effector_test",
    size = "small",
    srcs = ["end_effector_test.cc"],
    data = [
        "testdata/end_effector.toml",
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":end_effector",
        "//main_processor/testing:node_binary_test_support",
        "@googletest//:gtest_main",
        "@talos//talOS/devices:testing",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)
