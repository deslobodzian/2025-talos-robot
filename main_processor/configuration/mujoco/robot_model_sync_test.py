"""Verifies mujoco/robot.xml matches generate_robot_2025.py + robot_params.toml."""

import math
from pathlib import Path
import tomllib
import unittest
import xml.etree.ElementTree as ET

from main_processor.configuration.mujoco import generate_robot_2025

_AXIS_TOL = 1e-5
_EXPECTED_POSES = frozenset({
    "STOW",
    "HANDOFF",
    "CORAL_GROUND_INTAKE",
    "CORAL_STATION",
    "CORAL_L1",
    "CORAL_L2",
    "CORAL_L3",
    "CORAL_L4",
    "ALGAE_GROUND",
    "ALGAE_REEF_L2",
    "ALGAE_REEF_L3",
    "ALGAE_PROCESSOR",
    "ALGAE_BARGE",
})


class RobotModelSyncTest(unittest.TestCase):
    # REQ-DEV-41
    def test_robot_xml_matches_generator(self) -> None:
        mujoco_dir = Path("main_processor/configuration/mujoco")
        params_path = mujoco_dir / "robot_params.toml"
        xml_path = mujoco_dir / "robot.xml"
        expected = generate_robot_2025.generate_xml(params_path)
        actual = xml_path.read_text(encoding="utf-8")
        self.assertEqual(
            actual,
            expected,
            "mujoco/robot.xml is out of sync with robot_params.toml; run:\n"
            "  python3 main_processor/configuration/mujoco/generate_robot_2025.py "
            "--parameters main_processor/configuration/mujoco/robot_params.toml "
            "--out main_processor/configuration/mujoco/robot.xml",
        )

    # REQ-R2
    # REQ-R3
    def test_mujoco_317_hygiene_and_swerve_contract(self) -> None:
        mujoco_dir = Path("main_processor/configuration/mujoco")
        params_path = mujoco_dir / "robot_params.toml"
        params = tomllib.loads(params_path.read_text(encoding="utf-8"))
        root = ET.fromstring(generate_robot_2025.generate_xml(params_path))

        option = root.find("option")
        self.assertIsNotNone(option)
        assert option is not None
        self.assertEqual(option.attrib["timestep"], "0.0025")
        self.assertEqual(option.attrib["integrator"], "implicitfast")
        self.assertEqual(option.attrib["cone"], "elliptic")
        self.assertEqual(option.attrib["solver"], "Newton")
        self.assertEqual(option.attrib["iterations"], "40")
        self.assertEqual(option.attrib["noslip_iterations"], "0")
        self.assertNotIn("solmix", option.attrib)
        self.assertNotIn("fricmix", option.attrib)
        self.assertNotIn("primalnoslip", option.attrib)

        default_geom = root.find("default/geom")
        self.assertIsNotNone(default_geom)
        assert default_geom is not None
        self.assertEqual(default_geom.attrib["margin"], "0")
        self.assertEqual(default_geom.attrib["gap"], "0")

        for geom in root.iter("geom"):
            if "solref" in geom.attrib:
                solref0 = float(geom.attrib["solref"].split()[0])
                self.assertGreaterEqual(solref0, 0.005, geom.attrib.get("name"))

        geoms = {
            g.attrib["name"]: g
            for g in root.iter("geom")
            if "name" in g.attrib
        }
        for mod in params["swerve"]["modules"]:
            wheel = geoms[f"{mod['name']}_wheel_geom"]
            self.assertEqual(wheel.attrib["type"], "sphere")
            self.assertEqual(wheel.attrib["condim"], "3")
            self.assertEqual(wheel.attrib["friction"], "1.2 0.005 0.0001")
            self.assertEqual(float(wheel.attrib["size"]), 0.0508)

        self.assertEqual(set(params["kinematics"]["poses"].keys()), _EXPECTED_POSES)

        sites = {s.attrib["name"] for s in root.iter("site") if "name" in s.attrib}
        for required_site in (
            "coral_hold",
            "coral_capture",
            "coral_eject",
            "algae_hold",
            "algae_capture",
            "algae_eject",
            "intake_capture",
            "intake_eject",
            "funnel_slot_0",
            "funnel_handoff",
            "preload_0",
            "coral_beam",
            "algae_beam",
            "funnel_beam",
        ):
            self.assertIn(required_site, sites)

        sensors = {s.attrib["name"] for s in root.iter("rangefinder")}
        self.assertEqual(sensors, {"coral_beam", "algae_beam", "funnel_beam"})

    # REQ-DEV-41
    def test_camera_housings_follow_nwu_pitch_convention(self) -> None:
        mujoco_dir = Path("main_processor/configuration/mujoco")
        params_path = mujoco_dir / "robot_params.toml"
        params = tomllib.loads(params_path.read_text(encoding="utf-8"))
        root = ET.fromstring(generate_robot_2025.generate_xml(params_path))
        geoms = {
            g.attrib["name"]: g
            for g in root.iter("geom")
            if "name" in g.attrib
        }
        cameras = {
            c.attrib["name"]: c
            for c in root.iter("camera")
            if "name" in c.attrib
        }
        for cam in params["cameras"]:
            name = cam["name"]
            pitch_rad = float(cam["pitch_rad"])
            yaw_rad = float(cam["yaw_rad"])
            self.assertLess(pitch_rad, 0.0, f"{name} should be pitched up")
            self.assertIn(name, cameras)
            housing = geoms[f"{name}_camera_housing"]
            xyaxes = [float(v) for v in housing.attrib["xyaxes"].split()]
            fwd_x, fwd_y, fwd_z = xyaxes[0], xyaxes[1], xyaxes[2]
            self.assertAlmostEqual(
                fwd_x, math.cos(yaw_rad) * math.cos(pitch_rad), delta=_AXIS_TOL
            )
            self.assertAlmostEqual(
                fwd_y, math.sin(yaw_rad) * math.cos(pitch_rad), delta=_AXIS_TOL
            )
            self.assertAlmostEqual(
                fwd_z, -math.sin(pitch_rad), delta=_AXIS_TOL
            )
            self.assertGreater(fwd_z, 0.0, f"{name} housing must tilt upward")


if __name__ == "__main__":
    unittest.main()
