load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["extension.fbs"],
    topics = {
        "state": "/extension/state",
    },
    visibility = ["//visibility:public"],
)

cc_library(
    name = "extension",
    hdrs = ["extension.h"],
    include_prefix = "extension",
    strip_include_prefix = ".",
    visibility = [
        "//main_processor/simulation/reefscape_2025:__pkg__",
        "//main_processor/superstructure:__pkg__",
    ],
    deps = [
        ":messages",
        "@talos//talOS/devices",
        "@talos//talOS/mechanisms",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["extension.cc"],
    node_name = "extension",
    visibility = ["//visibility:public"],
    deps = [":extension"],
)

cc_test(
    name = "extension_test",
    size = "small",
    srcs = ["extension_test.cc"],
    data = [
        "testdata/extension.toml",
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":extension",
        "//main_processor/testing:node_binary_test_support",
        "@googletest//:gtest_main",
        "@talos//talOS/devices:testing",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)
