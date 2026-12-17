load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")
load("//main_processor/configuration:robot_physics_sim_manifest.bzl", "CONFIG_FILES", "NODES")

package(default_visibility = ["//visibility:public"])

# REQ-DEV-05: the 2025 dashboard's pre-match Battery check threshold in
# dashboard.toml is satisfied by the simulator's resting supply voltage.
py_test(
    name = "resting_supply_test",
    size = "small",
    srcs = ["resting_supply_test.py"],
    data = ["//main_processor/configuration:robot_config"],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# Bounded scripted match proving full-graph startup/shutdown and teleop gating.
py_test(
    name = "startup_test",
    size = "medium",
    timeout = "short",
    srcs = ["startup_test.py"],
    data = [
        "//main_processor/configuration:robot_physics_sim.toml",
        "//main_processor/simulation/reefscape_2025:sim_gateway",
        "@talos//talOS/bridge:hardware_node",
        "@talos//talOS/launcher",
        "@talos//talOS/launcher:log_dump",
    ] + CONFIG_FILES + NODES,
    env = {
        "LAUNCHER": "$(rlocationpath @talos//talOS/launcher)",
        "LOG_DUMP": "$(rlocationpath @talos//talOS/launcher:log_dump)",
    },
    legacy_create_init = False,
    tags = [
        "cpu:4",
        "e2e",
        "no_asan",
        "no_tsan",
    ],
    deps = ["@talos//frc/simulation:sim_harness"],
)

# Full graph match rehearsal, with an intentional critical-node restart.
py_test(
    name = "match_rehearsal_test",
    size = "medium",
    timeout = "moderate",
    srcs = ["match_rehearsal_test.py"],
    data = [
        "//main_processor/configuration:robot_physics_sim.toml",
        "//main_processor/simulation/reefscape_2025:sim_gateway",
        "@talos//talOS/bridge:hardware_node",
        "@talos//talOS/launcher",
        "@talos//talOS/launcher:log_dump",
    ] + CONFIG_FILES + NODES,
    env = {
        "LAUNCHER": "$(rlocationpath @talos//talOS/launcher)",
        "LOG_DUMP": "$(rlocationpath @talos//talOS/launcher:log_dump)",
    },
    legacy_create_init = False,
    tags = [
        "cpu:4",
        "e2e",
        "no_asan",
        "no_tsan",
    ],
    deps = ["@talos//frc/simulation:match_rehearsal"],
)

py_library(
    name = "accuracy",
    srcs = ["accuracy.py"],
    data = [
        "//main_processor/configuration:robot_physics_sim.toml",
        "@talos//talOS/bridge:hardware_node",
        "@talos//talOS/launcher",
        "@talos//talOS/launcher:log_dump",
        "@talos//talOS/simulation:sim_gateway",
    ] + CONFIG_FILES + NODES,
    imports = ["."],
    deps = ["@talos//frc/simulation:accuracy"],
)

py_binary(
    name = "accuracy_scenario",
    srcs = ["accuracy_scenario.py"],
    data = [
        "@talos//talOS/launcher",
        "@talos//talOS/launcher:log_dump",
    ],
    env = {
        "LAUNCHER": "$(rlocationpath @talos//talOS/launcher)",
        "LOG_DUMP": "$(rlocationpath @talos//talOS/launcher:log_dump)",
    },
    legacy_create_init = False,
    deps = [":accuracy"],
)

py_test(
    name = "accuracy_test",
    srcs = ["accuracy_test.py"],
    data = [
        "@talos//talOS/launcher",
        "@talos//talOS/launcher:log_dump",
    ],
    env = {
        "LAUNCHER": "$(rlocationpath @talos//talOS/launcher)",
        "LOG_DUMP": "$(rlocationpath @talos//talOS/launcher:log_dump)",
    },
    legacy_create_init = False,
    tags = [
        "cpu:4",
        "e2e",
        "no_asan",
        "no_tsan",
    ],
    deps = [":accuracy"],
)

_SIM_TESTER_DATA = [
    "//:studio_webroot",
    "//main_processor/configuration:robot_glb",
    "//main_processor/configuration:robot_physics_sim.toml",
    "//main_processor/simulation/reefscape_2025:reefscape_2025_glb",
    "//main_processor/simulation/reefscape_2025:sim_gateway",
    "@talos//studio/bridge:studio_bridge",
    "@talos//talOS/bridge:hardware_node",
    "@talos//talOS/launcher",
    "@talos//talOS/launcher:log_dump",
] + CONFIG_FILES + NODES

_SIM_TESTER_ENV = {
    "LAUNCHER": "$(rlocationpath @talos//talOS/launcher)",
    "LOG_DUMP": "$(rlocationpath @talos//talOS/launcher:log_dump)",
    "PHYSICS_SIM_CONFIG": "$(rlocationpath //main_processor/configuration:robot_physics_sim.toml)",
}

py_library(
    name = "sim_tester_lib",
    srcs = [
        "sim_tester.py",
        "sim_tester_client.py",
        "sim_tester_grading.py",
        "sim_tester_metrics.py",
        "sim_tester_scenarios.py",
    ],
    imports = ["."],
    deps = [
        "@rules_python//python/runfiles",
        "@talos//frc/simulation:gauntlet",
        "@talos//frc/simulation:sim_harness",
    ],
)

py_binary(
    name = "sim_tester",
    srcs = ["sim_tester.py"],
    data = _SIM_TESTER_DATA,
    env = _SIM_TESTER_ENV,
    legacy_create_init = False,
    deps = [":sim_tester_lib"],
)

# REQ-R4, REQ-DEV-05, REQ-DEV-37, REQ-DEV-38, REQ-DEV-43, REQ-DEV-57, REQ-SAFE-33,
# REQ-SAFE-49:
# fast hermetic unit tests for Sim Tester metric parsers, WS/PCS1/PCS2 decoders,
# gauntlet tier generation, and acceptance graders (C1-C5).
py_test(
    name = "sim_tester_unit_test",
    size = "small",
    srcs = ["sim_tester_unit_test.py"],
    legacy_create_init = False,
    deps = [":sim_tester_lib"],
)

# REQ-R2, REQ-R3, REQ-R4, REQ-DEV-05, REQ-DEV-37, REQ-DEV-38, REQ-DEV-43,
# REQ-DEV-57, REQ-SAFE-33, REQ-SAFE-49:
# live full-stack acceptance suite exercising Studio endpoints, Virtual DS
# driving, Coral+Algae interaction, teleop Coral L4 & Algae Processor scoring,
# and Studio `/api/auto` selector + all 5 autonomous routines across T0 & T1.
py_test(
    name = "sim_acceptance_test",
    size = "large",
    timeout = "long",
    srcs = ["sim_acceptance_test.py"],
    data = _SIM_TESTER_DATA,
    env = _SIM_TESTER_ENV,
    legacy_create_init = False,
    tags = [
        "cpu:4",
        "e2e",
        "no_asan",
        "no_tsan",
    ],
    deps = [":sim_tester_lib"],
)
