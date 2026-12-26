load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")

package(default_visibility = ["//visibility:public"])

exports_files([
    "2025-reefscape-welded-centre.json",
    "claw_2025.py",
    "generate_robot_2025.py",
    "robot.glb",
    "robot.xml",
    "robot_cad.glb",
    "robot_mechanisms_2025.py",
    "robot_params.toml",
])

py_library(
    name = "generate_robot_2025_lib",
    srcs = [
        "claw_2025.py",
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

# Articulated Team 2910 Spectre glTF 2.0 binary with 16 talos_joint bindings for
# Studio's 3D viewport. Checked in, since [studio] robot_glb must name a file
# that exists when the config loads; `:robot_glb_test` keeps it byte-equal to
# robot.xml. Regenerate after changing robot.xml:
#   bazel run @talos//frc/simulation:robot_glb -- \
#     --xml "$PWD/main_processor/configuration/mujoco/robot.xml" \
#     --out "$PWD/main_processor/configuration/mujoco/robot.glb"
py_test(
    name = "robot_glb_test",
    size = "small",
    srcs = ["robot_glb_test.py"],
    data = [
        "robot.glb",
        "robot.xml",
    ],
    legacy_create_init = False,
    main = "robot_glb_test.py",
    deps = ["@talos//frc/simulation:robot_glb_lib"],
)

# What Studio shows: robot.glb's joints carrying Team 2910's own CAD, simplified.
# robot_cad_glb.py makes it by hand from their Onshape export, which is not kept
# here; this fails when robot.glb's joints have moved on without it.
py_test(
    name = "robot_cad_glb_test",
    size = "small",
    srcs = ["robot_cad_glb_test.py"],
    data = [
        "robot.glb",
        "robot_cad.glb",
    ],
    legacy_create_init = False,
    main = "robot_cad_glb_test.py",
)
