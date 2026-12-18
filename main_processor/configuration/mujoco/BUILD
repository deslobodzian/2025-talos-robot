load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")

package(default_visibility = ["//visibility:public"])

exports_files([
    "2025-reefscape-welded.json",
    "generate_robot_2025.py",
    "robot.xml",
    "robot_mechanisms_2025.py",
    "robot_params.toml",
])

py_library(
    name = "generate_robot_2025_lib",
    srcs = [
        "generate_robot_2025.py",
        "robot_mechanisms_2025.py",
    ],
)

py_binary(
    name = "generate_robot_2025",
    srcs = ["generate_robot_2025.py"],
    main = "generate_robot_2025.py",
    deps = [":generate_robot_2025_lib"],
)

# REQ-DEV-41: fails with the regenerate command when mujoco/robot.xml is not
# what mujoco/generate_robot_2025.py + mujoco/robot_params.toml generates.
py_test(
    name = "robot_model_sync_test",
    size = "small",
    srcs = ["robot_model_sync_test.py"],
    data = [
        "robot.xml",
        "robot_params.toml",
    ],
    legacy_create_init = False,
    main = "robot_model_sync_test.py",
    deps = [":generate_robot_2025_lib"],
)

# Articulated Team 2910 Spectre 2025 REEFSCAPE robot glTF 2.0 binary built from
# mujoco/robot.xml with 14 talos_joint bindings for Studio's 3D viewport.
genrule(
    name = "robot_glb",
    srcs = ["robot.xml"],
    outs = ["robot.glb"],
    cmd = "$(execpath @talos//frc/simulation:robot_glb) --xml $(location robot.xml) --out $@",
    tools = ["@talos//frc/simulation:robot_glb"],
)

py_test(
    name = "robot_glb_test",
    size = "small",
    srcs = ["robot_glb_test.py"],
    data = [
        "robot.xml",
        ":robot_glb",
    ],
    legacy_create_init = False,
    main = "robot_glb_test.py",
    deps = ["@talos//frc/simulation:robot_glb_lib"],
)
