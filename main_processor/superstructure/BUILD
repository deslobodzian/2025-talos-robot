load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["superstructure.fbs"],
    topics = {
        "state": "/superstructure/state",
    },
    visibility = ["//visibility:public"],
)

cc_library(
    name = "superstructure",
    srcs = ["superstructure.cc"],
    hdrs = [
        "balance.h",
        "superstructure.h",
    ],
    include_prefix = "superstructure",
    strip_include_prefix = ".",
    visibility = ["//main_processor/simulation/reefscape_2025:__pkg__"],
    deps = [
        ":messages",
        "//main_processor/end_effector:messages",
        "//main_processor/extension:messages",
        "//main_processor/shoulder:messages",
        "//main_processor/wrist:messages",
        "@talos//talOS/devices",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["superstructure_main.cc"],
    node_name = "superstructure",
    visibility = ["//visibility:public"],
    deps = [":superstructure"],
)

cc_test(
    name = "superstructure_test",
    size = "small",
    srcs = ["superstructure_test.cc"],
    data = [
        "testdata/end_effector.toml",
        "testdata/extension.toml",
        "testdata/robot.toml",
        "testdata/shoulder.toml",
        "testdata/superstructure.toml",
        "testdata/wrist.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":superstructure",
        "//main_processor/end_effector",
        "//main_processor/extension",
        "//main_processor/shoulder",
        "//main_processor/testing:node_binary_test_support",
        "//main_processor/wrist",
        "@googletest//:gtest_main",
        "@talos//talOS/devices:testing",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)
