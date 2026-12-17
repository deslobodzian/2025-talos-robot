load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["coral_intake.fbs"],
    topics = {
        "state": "/coral_intake/state",
    },
    visibility = ["//visibility:public"],
)

cc_library(
    name = "coral_intake",
    hdrs = ["coral_intake.h"],
    include_prefix = "coral_intake",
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
    srcs = ["coral_intake.cc"],
    node_name = "coral_intake",
    visibility = ["//visibility:public"],
    deps = [":coral_intake"],
)

cc_test(
    name = "coral_intake_test",
    size = "small",
    srcs = ["coral_intake_test.cc"],
    data = [
        "testdata/coral_intake.toml",
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":coral_intake",
        "@googletest//:gtest_main",
        "@talos//talOS/devices:testing",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)
