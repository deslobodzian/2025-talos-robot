load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node")

cc_library(
    name = "autonomous",
    srcs = [
        "actions.cc",
        "autonomous.cc",
    ],
    hdrs = [
        "actions.h",
        "autonomous.h",
    ],
    include_prefix = "autonomous",
    strip_include_prefix = ".",
    visibility = ["//visibility:public"],
    deps = [
        "//main_processor/superstructure:messages",
        "@talos//frc/autonomous:action",
        "@talos//frc/autonomous:auto_coordinator",
        "@talos//frc/autonomous:messages",
        "@talos//frc/autonomous:params",
        "@talos//frc/drivetrain:messages",
        "@talos//frc/pose_estimator:messages",
        "@talos//talOS/bridge:messages",
        "@talos//talOS/configuration:field_config",
        "@talos//talOS/devices",
        "@talos//talOS/msgs:geometry",
        "@talos//talOS/msgs:world",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["autonomous_main.cc"],
    node_name = "autonomous",
    visibility = ["//visibility:public"],
    deps = [":autonomous"],
)

cc_library(
    name = "test_harness",
    testonly = True,
    srcs = ["autonomous_test_support.cc"],
    hdrs = ["autonomous_test_support.h"],
    include_prefix = "autonomous",
    strip_include_prefix = ".",
    deps = [
        ":autonomous",
        "@googletest//:gtest",
        "@talos//frc/trajectory",
        "@talos//talOS/configuration",
        "@talos//talOS/devices:testing",
        "@talos//talOS/node:testing",
        "@talos//talOS/process:runfile_test_support",
    ],
)

_COMMON_TEST_DATA = [
    "//main_processor/configuration:robot.toml",
    "//main_processor/configuration:robot_config",
]

_COMMON_TEST_ENV = {
    "TALOS_TEST_CONFIG": "$(rlocationpath //main_processor/configuration:robot.toml)",
}

_COMMON_TEST_DEPS = [
    ":autonomous",
    ":test_harness",
    "@googletest//:gtest_main",
    "@talos//talOS/bridge:messages",
    "@talos//talOS/devices:testing",
    "@talos//talOS/node:testing",
]

cc_test(
    name = "autonomous_test",
    size = "small",
    srcs = ["autonomous_test.cc"],
    data = _COMMON_TEST_DATA + [
        ":node",
        "//main_processor/configuration:auto_actions.json",
    ],
    env = {
        "TALOS_TEST_ACTIONS": "$(rlocationpath //main_processor/configuration:auto_actions.json)",
        "TALOS_TEST_CONFIG": "$(rlocationpath //main_processor/configuration:robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = _COMMON_TEST_DEPS + [
        "//main_processor/testing:node_binary_test_support",
        "@nlohmann_json//:json",
        "@talos//frc/autonomous:progress",
        "@talos//talOS/configuration",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/process:test_support",
    ],
)
