load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["shoulder.fbs"],
    topics = {
        "state": "/shoulder/state",
    },
    visibility = ["//visibility:public"],
)

cc_library(
    name = "shoulder",
    hdrs = ["shoulder.h"],
    include_prefix = "shoulder",
    strip_include_prefix = ".",
    visibility = [
        "//main_processor/simulation/reefscape_2025:__pkg__",
        "//main_processor/superstructure:__pkg__",
    ],
    deps = [
        ":messages",
        "@talos//talOS/configuration",
        "@talos//talOS/devices",
        "@talos//talOS/mechanisms",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["shoulder.cc"],
    node_name = "shoulder",
    visibility = ["//visibility:public"],
    deps = [":shoulder"],
)

cc_test(
    name = "shoulder_test",
    size = "small",
    srcs = ["shoulder_test.cc"],
    data = [
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        "testdata/shoulder.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":shoulder",
        "//main_processor/testing:node_binary_test_support",
        "@googletest//:gtest_main",
        "@talos//talOS/devices:testing",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)
