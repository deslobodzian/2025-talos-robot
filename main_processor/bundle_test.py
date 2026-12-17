"""This robot's deployable bundle installs and runs from where it is installed.

Delegates to @talos//talOS/build:bundle_smoke_test for deploy.sh install,
boot-command --describe-only, build-tree isolation, Studio /drive dashboard
serving, and verifies all 2025 robot nodes are native C++ binaries.
"""

import unittest

from frc.simulation import sim_harness
from talOS.build.bundle_smoke_test import make_bundle_smoke_test_case

_EXPECTED_CPP_CORE_NODES = frozenset({
    "autonomous",
    "coral_intake",
    "driver",
    "drivetrain",
    "ego_pose3d",
    "elevator",
    "end_effector",
    "hardware_node",
    "pose_estimator",
    "superstructure",
    "telemetry",
    "teleop",
    "vision",
    "world",
    "wrist",
})

_InstalledBundleTestBase = make_bundle_smoke_test_case(
    "_main/main_processor/robot_bundle",
    check_no_build_tree_refs=True,
    check_single_interpreter=False,
    on_session_cleanup=sim_harness.remove_autonomous_progress,
    class_name="_InstalledBundleTestBase",
)


# REQ-OPS-34
# REQ-OPS-47
# REQ-OPS-48
# REQ-OPS-50
# REQ-DEV-30
class InstalledBundleTest(_InstalledBundleTestBase):
    def test_bundle_node_languages(self) -> None:
        by_name = {n["name"]: n["language"] for n in self.manifest["nodes"]}
        python_nodes = frozenset(
            name for name, lang in by_name.items() if lang == "python"
        )
        self.assertEqual(python_nodes, frozenset())
        for core_node in _EXPECTED_CPP_CORE_NODES:
            self.assertEqual(
                by_name.get(core_node),
                "cpp",
                f"expected core node {core_node!r} to remain native C++",
            )


if __name__ == "__main__":
    unittest.main()
