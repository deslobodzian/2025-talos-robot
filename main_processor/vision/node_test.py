"""Contract smoke tests for the managed Theia `vision` talOS subsystem node."""

import json
import os
import subprocess
import unittest

from python.runfiles import runfiles

_EXPECTED_CAMERAS = (
    "front_left",
    "front_right",
    "rear_left",
    "rear_right",
)


def _rlocation(env_var: str) -> str:
    resolver = runfiles.Create()
    self_path = resolver.Rlocation(os.environ[env_var])
    if not self_path:
        raise RuntimeError(f"missing runfile for {env_var}")
    return self_path


class VisionNodeDescribeTest(unittest.TestCase):
    def _describe(self, config_env: str, *, sim: bool = False) -> dict:
        cmd = [
            _rlocation("VISION_NODE"),
            "--config",
            _rlocation(config_env),
            "--describe",
        ]
        if sim:
            cmd.append("--sim")
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        return json.loads(proc.stdout)

    # REQ-CONTRACT-27
    def test_describe_declares_all_four_camera_topics_without_opening_hardware(self):
        described = self._describe("ROBOT_CONFIG", sim=False)
        self.assertEqual(described["name"], "vision")
        published = {
            s["name"]: s.get("schema")
            for s in described.get("sources", [])
            if s.get("kind") == "SENDER"
        }
        for cam in _EXPECTED_CAMERAS:
            self.assertEqual(
                published.get(f"/vision/state/{cam}"),
                "geometry.PoseObservation",
            )
        self.assertEqual(published.get("/vision/status"), "vision.VisionStatus")
        self.assertEqual(
            published.get("/vision/event/detections"),
            "world.ObjectDetectionFrame",
        )

    # REQ-DEV-11
    def test_sim_describe_subscribes_to_sim_truth_and_visibility(self):
        described = self._describe("PHYSICS_SIM_CONFIG", sim=True)
        sources = {s["name"] for s in described.get("sources", [])}
        self.assertIn("/sim/state/chassis", sources)
        self.assertIn("/sim/state", sources)
        self.assertIn("/sim/state/vision", sources)


if __name__ == "__main__":
    unittest.main()
