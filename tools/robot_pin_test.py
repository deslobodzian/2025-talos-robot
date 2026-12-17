"""This repository's pin checks beyond talOS's copied fixture test.

talos_pin_test.py at the repository root stays byte-identical to
talos/examples/robot_repo/talos_pin_test.py. This test delegates to
@talos//tools:robot_pin_lib to check that copy and enforce the 2025-robot
shared bazel_dep versions, apple_support order, vision/gpu_apriltags
local_path_overrides, and recorded submodule commits.
"""

import unittest

from tools.robot_pin_lib import (
    SharedDepsSpec,
    SubmodulePinSpec,
    make_robot_pin_test_case,
)

REQUIRED_SHARED_TALOS_DEPS = (
    "apple_support",
    "googletest",
    "nlohmann_json",
    "rules_cc",
    "rules_python",
)

REQUIRED_SHARED_VISION_DEPS = (
    "apple_support",
    "googletest",
    "gpu_apriltags",
    "nlohmann_json",
    "rules_cc",
)

REQUIRED_SHARED_GPU_APRILTAGS_DEPS = (
    "apple_support",
    "rules_cc",
)

VISION_LOCAL_OVERRIDES = {
    "vision": "vision",
    "talos_vision": "vision/adapters/talos",
    "gpu_apriltags": "vision/third_party/gpu-apriltags",
}

_RobotPinTestBase = make_robot_pin_test_case(
    shared_deps=(
        SharedDepsSpec(
            label="talOS",
            required_deps=REQUIRED_SHARED_TALOS_DEPS,
            use_talos_module=True,
        ),
        SharedDepsSpec(
            label="vision",
            required_deps=REQUIRED_SHARED_VISION_DEPS,
            module_rel_path="vision/MODULE.bazel",
        ),
        SharedDepsSpec(
            label="gpu_apriltags",
            required_deps=REQUIRED_SHARED_GPU_APRILTAGS_DEPS,
            module_rel_path="vision/third_party/gpu-apriltags/MODULE.bazel",
        ),
    ),
    local_overrides=VISION_LOCAL_OVERRIDES,
    submodules=(
        SubmodulePinSpec(
            submodule_rel="talos",
            skip_if_outside_workspace=True,
            display_path="talos/",
            hint=(
                "run `git submodule update` "
                "(or `git add talos` when intentionally moving the pin)"
            ),
        ),
        SubmodulePinSpec(
            submodule_rel="vision",
            display_path="vision/",
            hint=(
                "run `git submodule update --init --recursive` "
                "(or `git add vision` when intentionally moving the pin)"
            ),
        ),
        SubmodulePinSpec(
            submodule_rel="third_party/gpu-apriltags",
            superproject_rel="vision",
            display_path="vision/third_party/gpu-apriltags",
            hint="run `git submodule update --init --recursive`",
        ),
    ),
    check_apple_support=True,
    check_talos_pin_fixture=True,
)


# REQ-DEV-30
class RobotPinTest(_RobotPinTestBase):
    pass


if __name__ == "__main__":
    unittest.main()
