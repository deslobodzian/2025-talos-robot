"""Verifies the generated articulated robot.glb for Studio's 3D viewport (REQ-DEV-42, REQ-DEV-56)."""

import json
import math
from pathlib import Path
import struct
import unittest

from frc.simulation import robot_glb

_ROBOT_XML = Path("main_processor/configuration/mujoco/robot.xml")
_ROBOT_GLB = Path("main_processor/configuration/mujoco/robot.glb")
_GLB_MAGIC = b"glTF"
_GLB_VERSION = 2
_GLB_HEADER_BYTES = 12
_GLB_CHUNK_HEADER_BYTES = 8
_GLB_ALIGN = 4
_EXPECTED_JOINT_COUNT = 16
_SHOULDER_ZERO_OFFSET_RAD = math.radians(-1.678)


def _parse_glb(raw: bytes) -> tuple[dict, bytes]:
    if len(raw) < _GLB_HEADER_BYTES + 2 * _GLB_CHUNK_HEADER_BYTES:
        raise AssertionError(f"GLB too short: {len(raw)}")
    magic, version, total_len = struct.unpack_from("<4sII", raw, 0)
    if magic != _GLB_MAGIC or version != _GLB_VERSION or total_len != len(raw):
        raise AssertionError("invalid GLB header")
    json_len, json_type = struct.unpack_from("<I4s", raw, _GLB_HEADER_BYTES)
    if json_type != b"JSON" or json_len % _GLB_ALIGN != 0:
        raise AssertionError("invalid GLB JSON chunk")
    json_start = _GLB_HEADER_BYTES + _GLB_CHUNK_HEADER_BYTES
    json_end = json_start + json_len
    model = json.loads(raw[json_start:json_end].decode("utf-8"))
    bin_len, bin_type = struct.unpack_from("<I4s", raw, json_end)
    if bin_type != b"BIN\0" or bin_len % _GLB_ALIGN != 0:
        raise AssertionError("invalid GLB BIN chunk")
    bin_start = json_end + _GLB_CHUNK_HEADER_BYTES
    return model, raw[bin_start : bin_start + bin_len]


class RobotGlbTest(unittest.TestCase):
    # REQ-DEV-42
    # REQ-DEV-56
    # REQ-R3
    def test_robot_glb_is_deterministic_and_has_articulated_joints(self) -> None:
        raw = _ROBOT_GLB.read_bytes()
        scene = robot_glb.parse_robot_mjcf_scene(_ROBOT_XML.read_text(encoding="utf-8"))
        regenerated = robot_glb.build_robot_glb(
            scene.meshes, scene.geoms, joints=scene.joints
        )
        self.assertEqual(raw, regenerated)

        model, binary = _parse_glb(raw)
        self.assertGreater(len(binary), 1024)
        self.assertEqual(model["asset"]["version"], "2.0")

        joints = {}
        for node in model["nodes"]:
            extras = node.get("extras")
            if isinstance(extras, dict) and "talos_joint" in extras:
                tj = extras["talos_joint"]
                joints[tj["name"]] = tj

        self.assertEqual(len(joints), _EXPECTED_JOINT_COUNT)
        self.assertEqual(
            joints["shoulder_hinge"]["channel"],
            "shoulder/state/angle_rad",
        )
        self.assertEqual(joints["shoulder_hinge"]["mode"], "position_rad")
        self.assertEqual(joints["shoulder_hinge"]["axis"], [0.0, -1.0, 0.0])
        self.assertEqual(joints["shoulder_hinge"]["range"], [-0.04, 2.05])

        self.assertEqual(
            joints["extension_carriage_slide"]["channel"],
            "extension/state/length_m",
        )
        self.assertEqual(joints["extension_carriage_slide"]["mode"], "position_m")
        self.assertEqual(joints["extension_carriage_slide"]["scale"], 1.0)
        # The arm slides along the shoulder's zero offset (robot_params.toml).
        for axis in (
            joints["extension_carriage_slide"]["axis"],
            joints["extension_stage1_slide"]["axis"],
        ):
            self.assertAlmostEqual(axis[0], math.cos(_SHOULDER_ZERO_OFFSET_RAD), 6)
            self.assertAlmostEqual(axis[1], 0.0, 6)
            self.assertAlmostEqual(axis[2], math.sin(_SHOULDER_ZERO_OFFSET_RAD), 6)
        self.assertEqual(joints["extension_carriage_slide"]["range"], [0.0, 1.18])

        self.assertEqual(
            joints["extension_stage1_slide"]["channel"],
            "extension/state/length_m",
        )
        self.assertEqual(joints["extension_stage1_slide"]["mode"], "position_m")
        self.assertEqual(joints["extension_stage1_slide"]["scale"], 0.5)
        self.assertEqual(joints["extension_stage1_slide"]["range"], [0.0, 0.59])

        self.assertEqual(joints["wrist_hinge"]["channel"], "wrist/state/angle_rad")
        self.assertEqual(joints["wrist_hinge"]["mode"], "position_rad")
        self.assertEqual(joints["wrist_hinge"]["axis"], [0.0, -1.0, 0.0])
        self.assertEqual(joints["wrist_hinge"]["range"], [-1.85, 2.60])

        for joint, channel, scale in (
            ("intake_top_hinge", "top", -1.0),
            ("intake_top_upper_hinge", "top", -1.0),
            ("intake_left_hinge", "left", 1.0),
            ("intake_right_hinge", "right", -1.0),
        ):
            self.assertEqual(
                joints[joint]["channel"],
                f"end_effector/state/{channel}_velocity_rps",
            )
            self.assertEqual(joints[joint]["mode"], "velocity_rps")
            self.assertEqual(joints[joint]["scale"], scale)
        for idx, mod in enumerate(("back_left", "back_right", "front_left", "front_right")):
            self.assertEqual(
                joints[f"{mod}_steer_joint"]["channel"],
                f"drivetrain/state/module{idx}/angle_rad",
            )
            self.assertEqual(
                joints[f"{mod}_drive_joint"]["channel"],
                f"drivetrain/state/module{idx}/distance_m",
            )


if __name__ == "__main__":
    unittest.main()
