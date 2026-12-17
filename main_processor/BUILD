load("@rules_python//python:defs.bzl", "py_test")
load("@talos//talOS/build:contract.bzl", "talos_bundle")
load("//main_processor/configuration:robot_field_manifest.bzl", "CONFIG_FILES", "NODES")

package(default_visibility = ["//visibility:public"])

talos_bundle(
    name = "robot_bundle",
    config = "//main_processor/configuration:robot_field.toml",
    config_files = CONFIG_FILES,
    nodes = ["@talos//talOS/bridge:hardware_node"] + NODES,
)

talos_bundle(
    name = "robot_bundle_studio",
    config = "//main_processor/configuration:robot_field.toml",
    config_files = CONFIG_FILES,
    nodes = ["@talos//talOS/bridge:hardware_node"] + NODES,
    studio_bridge = "@talos//studio/bridge:studio_bridge",
    studio_webroot = "//:studio_webroot",
    tags = ["manual"],
)

py_test(
    name = "bundle_test",
    size = "small",
    srcs = ["bundle_test.py"],
    data = [
        ":robot_bundle",
        "@talos//tools:deploy.sh",
        "@talos//tools:deploy_helper.py",
    ],
    env = {"DEPLOY_SH": "$(rlocationpath @talos//tools:deploy.sh)"},
    legacy_create_init = False,
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        "@talos//frc/simulation:sim_harness",
        "@talos//talOS/build:bundle_smoke_test",
    ],
)

py_test(
    name = "bundle_studio_test",
    size = "small",
    srcs = ["bundle_test.py"],
    data = [
        ":robot_bundle_studio",
        "@talos//tools:deploy.sh",
        "@talos//tools:deploy_helper.py",
    ],
    env = {
        "BUNDLE": "_main/main_processor/robot_bundle_studio",
        "DEPLOY_SH": "$(rlocationpath @talos//tools:deploy.sh)",
    },
    legacy_create_init = False,
    main = "bundle_test.py",
    tags = [
        "manual",
        "no_asan",
        "no_tsan",
    ],
    deps = [
        "@talos//frc/simulation:sim_harness",
        "@talos//talOS/build:bundle_smoke_test",
    ],
)
