load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["elevator.fbs"],
    topics = {
        "state": "/elevator/state",
    },
    visibility = ["//visibility:public"],
)

cc_library(
    name = "elevator",
    hdrs = ["elevator.h"],
    include_prefix = "elevator",
    strip_include_prefix = ".",
    visibility = ["//main_processor/superstructure:__pkg__"],
    deps = [
        ":messages",
        "@talos//talOS/devices",
        "@talos//talOS/mechanisms",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["elevator.cc"],
    node_name = "elevator",
    visibility = ["//visibility:public"],
    deps = [":elevator"],
)

cc_test(
    name = "elevator_test",
    size = "small",
    srcs = ["elevator_test.cc"],
    data = [
        "testdata/elevator.toml",
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":elevator",
        "@googletest//:gtest_main",
        "@talos//talOS/devices:testing",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)
