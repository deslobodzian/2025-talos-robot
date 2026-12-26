load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")
load("@talos//talOS/build:mujoco.bzl", "talos_field_glb_parity_test", "talos_mujoco_gateway", "talos_mujoco_stepped_sim")

# The 2025 FRC field (REEFSCAPE) as a MuJoCo model, deterministic glTF binary
# for Studio, 2025 game rules, and MuJoCo simulation gateway binary.
# REQ-R2, REQ-DEV-38, REQ-DEV-62, REQ-DEV-58, REQ-RT-06.
#
# Keep `rules` package-private (and no `package(default_visibility = ...)`):
# talos/tools/check_layers.py verifies this package as a standalone MuJoCo
# gateway plugin package only when no C++ library is exported outside it.

py_library(
    name = "generate_field_lib",
    srcs = ["generate_field.py"],
    imports = ["."],
    deps = [
        "@talos//frc/simulation:field_glb",
        "@talos//frc/simulation:field_mjcf",
    ],
)

py_binary(
    name = "generate_field",
    srcs = ["generate_field.py"],
    legacy_create_init = False,
    deps = [
        "@talos//frc/simulation:field_glb",
        "@talos//frc/simulation:field_mjcf",
    ],
)

genrule(
    name = "reefscape_2025_xml",
    srcs = ["//main_processor/vision/data:2025-reefscape-welded.json"],
    outs = ["reefscape_2025.xml"],
    cmd = "$(execpath :generate_field) " +
          "--tags $(location //main_processor/vision/data:2025-reefscape-welded.json) " +
          "--out $@",
    tools = [":generate_field"],
    visibility = ["//visibility:public"],
)

# The field as glTF for Studio's 3D viewport (REQ-DEV-58). Checked in, since
# [studio] field_glb must name a file that exists when the config loads;
# `:generate_field_test` keeps it byte-equal to generate_field.py. Regenerate:
#   bazel run //main_processor/simulation/reefscape_2025:generate_field -- \
#     --tags "$PWD/main_processor/vision/data/2025-reefscape-welded.json" \
#     --glb "$PWD/main_processor/simulation/reefscape_2025/reefscape_2025.glb"
exports_files(
    ["reefscape_2025.glb"],
    visibility = ["//visibility:public"],
)

filegroup(
    name = "reefscape_2025",
    srcs = [":reefscape_2025_xml"],
    visibility = ["//visibility:public"],
)

# REQ-DEV-38, REQ-R2: field dimensions, symmetry, 22 AprilTags, model_audit,
# and dynamic stability of staged Coral and Reef Algae.
cc_test(
    name = "field_test",
    size = "small",
    srcs = ["field_test.cc"],
    data = [
        ":reefscape_2025.xml",
        "//main_processor/vision/data:2025-reefscape-welded.json",
    ],
    env = {
        "FIELD_XML": "$(rlocationpath :reefscape_2025.xml)",
        "TAGS_JSON": "$(rlocationpath //main_processor/vision/data:2025-reefscape-welded.json)",
    },
    deps = [
        "@googletest//:gtest_main",
        "@mujoco",
        "@nlohmann_json//:json",
        "@talos//talOS/process:runfile_test_support",
        "@talos//talOS/simulation/mujoco:model_audit",
    ],
)

# REQ-DEV-58: 100% static geom parity between reefscape_2025.glb and XML.
talos_field_glb_parity_test(
    name = "field_gltf_test",
    glb = "reefscape_2025.glb",
    xml = ":reefscape_2025.xml",
)

# REQ-DEV-58: deterministic MJCF and GLB generation.
py_test(
    name = "generate_field_test",
    size = "small",
    srcs = ["generate_field_test.py"],
    data = [
        "reefscape_2025.glb",
        "//main_processor/vision/data:2025-reefscape-welded.json",
    ],
    env = {
        "FIELD_GLB": "$(rlocationpath reefscape_2025.glb)",
        "TAGS_JSON": "$(rlocationpath //main_processor/vision/data:2025-reefscape-welded.json)",
    },
    legacy_create_init = False,
    deps = [
        ":generate_field_lib",
        "@rules_python//python/runfiles",
    ],
)

# REQ-DEV-62, REQ-RT-06: 2025 REEFSCAPE game rules (package-private).
cc_library(
    name = "rules",
    srcs = [
        "rules.cc",
        "rules_geometry.cc",
        "rules_internal.h",
    ],
    hdrs = ["rules.h"],
    deps = [
        "@mujoco",
        "@talos//talOS/simulation/mujoco:frc_match_rules",
        "@talos//talOS/simulation/mujoco:game",
        "@talos//talOS/simulation/mujoco:world_rules",
    ],
)

# REQ-DEV-62, REQ-RT-06, REQ-R2: rules behaviour, timing, and zero allocation.
cc_test(
    name = "rules_test",
    size = "small",
    srcs = ["rules_test.cc"],
    data = [":reefscape_2025.xml"],
    env = {"FIELD_XML": "$(rlocationpath :reefscape_2025.xml)"},
    deps = [
        ":rules",
        "@googletest//:gtest_main",
        "@mujoco",
        "@talos//talOS/hardware:sim_messages",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/process:runfile_test_support",
        "@talos//talOS/simulation/mujoco:game",
        "@talos//talOS/simulation/mujoco:plant_testing",
        "@talos//talOS/simulation/mujoco:world_rules",
    ],
)

# REQ-R2, REQ-R3, REQ-DEV-38, REQ-DEV-62: the robot model on the field with the
# end_effector's own IntakeController: every reef level, carpet and station
# Coral, reef and carpet Algae, Processor and Net, by contact alone.
cc_test(
    name = "full_game_test",
    size = "medium",
    srcs = ["full_game_test.cc"],
    data = [
        ":reefscape_2025.xml",
        "//main_processor/configuration/mujoco:robot.xml",
        "//main_processor/configuration/mujoco:robot_params.toml",
    ],
    env = {
        "FIELD_XML": "$(rlocationpath :reefscape_2025.xml)",
        "ROBOT_PARAMS": "$(rlocationpath //main_processor/configuration/mujoco:robot_params.toml)",
        "ROBOT_XML": "$(rlocationpath //main_processor/configuration/mujoco:robot.xml)",
    },
    shard_count = 6,
    deps = [
        ":rules",
        "//main_processor/end_effector/control:intake_controller",
        "@googletest//:gtest_main",
        "@mujoco",
        "@talos//talOS/configuration",
        "@talos//talOS/process:runfile_test_support",
        "@talos//talOS/simulation/mujoco:game",
        "@talos//talOS/simulation/mujoco:plant_testing",
        "@talos//talOS/simulation/mujoco:world_rules",
    ],
)

# REQ-R2: static and dynamic MuJoCo audit (S1, S2, S3, S6, S10) of
# //main_processor/configuration/mujoco:robot.xml on reefscape_2025.xml.
cc_test(
    name = "robot_model_audit_test",
    size = "small",
    srcs = ["robot_model_audit_test.cc"],
    data = [
        ":reefscape_2025.xml",
        "//main_processor/configuration/mujoco:robot.xml",
    ],
    env = {
        "FIELD_XML": "$(rlocationpath :reefscape_2025.xml)",
        "ROBOT_XML": "$(rlocationpath //main_processor/configuration/mujoco:robot.xml)",
    },
    deps = [
        "@googletest//:gtest_main",
        "@mujoco",
        "@talos//talOS/process:runfile_test_support",
        "@talos//talOS/simulation/mujoco:model_audit",
        "@talos//talOS/simulation/mujoco:plant_testing",
    ],
)

# 2025 REEFSCAPE MuJoCo simulation gateway carrying Reefscape2025Rules and
# reefscape_2025.xml as its bundled default field model.
talos_mujoco_gateway(
    name = "sim_gateway",
    field_model = ":reefscape_2025.xml",
    rules = ":rules",
    visibility = ["//visibility:public"],
)

# The robot's nodes, this field and its rules on one simulated clock, as fast
# as the host runs them (REQ-R2):
#   bazel run //main_processor/simulation/reefscape_2025:stepped_sim -- \
#     --auto ground_coral_cycle
talos_mujoco_stepped_sim(
    name = "stepped_sim",
    srcs = ["stepped_sim_main.cc"],
    args = [
        "--config",
        "$(rootpath //main_processor/configuration:robot_physics_sim.toml)",
    ],
    data = [
        "//main_processor/configuration:robot_physics_sim.toml",
        "//main_processor/configuration:robot_physics_sim_config",
    ],
    field_model = ":reefscape_2025.xml",
    rules = ":rules",
    visibility = ["//visibility:public"],
    deps = [
        "//main_processor/autonomous",
        "//main_processor/driver",
        "//main_processor/drivetrain",
        "//main_processor/end_effector",
        "//main_processor/extension",
        "//main_processor/shoulder",
        "//main_processor/superstructure",
        "//main_processor/vision:stepped_vision",
        "//main_processor/wrist",
        "@talos//frc/autonomous:messages",
        "@talos//frc/perception/world_tracker:world_tracker_node",
        "@talos//frc/pose_estimator:ego_pose3d_cc",
        "@talos//frc/pose_estimator:pose_estimator_cc",
    ],
)

# component (REQ-R2, REQ-R3, REQ-R4): every scoring routine on the stepped
# simulator, 15 runs of 7 to 18 simulated seconds.
py_test(
    name = "stepped_sim_test",
    size = "medium",
    srcs = ["stepped_sim_test.py"],
    data = [
        ":stepped_sim",
        "//main_processor/configuration:robot_physics_sim.toml",
        "//main_processor/configuration:robot_physics_sim_config",
    ],
    env = {
        "CONFIG": "$(rlocationpath //main_processor/configuration:robot_physics_sim.toml)",
        "STEPPED_SIM": "$(rlocationpath :stepped_sim)",
    },
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)
