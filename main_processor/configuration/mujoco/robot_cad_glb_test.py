"""REQ-R2: Studio's CAD model moves on the same joints as the simulated robot."""

import json
import pathlib
import struct
import unittest

_HERE = pathlib.Path(__file__).resolve().parent
_JSON_START = 20


def _document(name: str) -> dict:
    data = (_HERE / name).read_bytes()
    length = struct.unpack_from("<I", data, 12)[0]
    return json.loads(data[_JSON_START : _JSON_START + length])


def _joints(document: dict) -> dict[str, dict]:
    """Each joint's binding, placement and parent joint, by name."""
    nodes = document["nodes"]
    found = {}

    def walk(index: int, parent: str) -> None:
        node = nodes[index]
        joint = node.get("extras", {}).get("talos_joint")
        if joint is not None:
            found[node["name"]] = {
                "joint": joint,
                "parent": parent,
                "translation": node.get("translation"),
                "rotation": node.get("rotation"),
            }
            parent = node["name"]
        for child in node.get("children", ()):
            walk(child, parent)

    for root in document["scenes"][document.get("scene", 0)]["nodes"]:
        walk(root, "")
    return found


class RobotCadGlbTest(unittest.TestCase):
    def test_joints_are_those_of_the_simulated_robot(self) -> None:
        simulated = _joints(_document("robot.glb"))
        self.assertTrue(simulated)
        self.assertEqual(
            _joints(_document("robot_cad.glb")),
            simulated,
            "robot.glb's joints changed: run robot_cad_glb.py again (see its docstring)",
        )

    def test_every_joint_carries_cad(self) -> None:
        document = _document("robot_cad.glb")
        nodes = document["nodes"]
        for node in nodes:
            if "talos_joint" not in node.get("extras", {}):
                continue
            with self.subTest(joint=node["name"]):
                self.assertTrue(any("mesh" in nodes[c] for c in node["children"]))

    def test_every_surface_has_normals(self) -> None:
        # Without them Studio shades each triangle flat, and wheels look faceted.
        for mesh in _document("robot_cad.glb")["meshes"]:
            for primitive in mesh["primitives"]:
                with self.subTest(mesh=mesh["name"]):
                    self.assertIn("NORMAL", primitive["attributes"])


if __name__ == "__main__":
    unittest.main()
