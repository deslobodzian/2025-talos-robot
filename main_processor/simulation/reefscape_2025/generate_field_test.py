"""REQ-DEV-58: generate_field writes byte-identical MJCF and GLB outputs."""

import json
import math
import os
import tempfile
import unittest
import xml.etree.ElementTree as ET

from python.runfiles import runfiles

import generate_field


def _write_json(directory, name, payload):
    path = os.path.join(directory, name)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle)
    return path


# REQ-DEV-58, REQ-R2
class GenerateFieldTest(unittest.TestCase):

    def test_generations_are_byte_identical(self):
        tags = runfiles.Create().Rlocation(os.environ["TAGS_JSON"])
        xml_first = generate_field.build(tags)
        self.assertEqual(xml_first, generate_field.build(tags))
        root = ET.fromstring(xml_first)
        self.assertEqual(root.tag, "mujoco")
        self.assertEqual(root.attrib["model"], "reefscape_2025")
        first = generate_field.build_glb(tags)
        self.assertEqual(first, generate_field.build_glb(tags))
        self.assertEqual(first[:4], b"glTF")

    def test_checked_in_glb_is_what_the_generator_writes(self):
        resolver = runfiles.Create()
        tags = resolver.Rlocation(os.environ["TAGS_JSON"])
        with open(resolver.Rlocation(os.environ["FIELD_GLB"]), "rb") as handle:
            self.assertEqual(handle.read(), generate_field.build_glb(tags))

    def test_reordered_tags_produce_identical_xml_and_glb(self):
        tags = runfiles.Create().Rlocation(os.environ["TAGS_JSON"])
        with open(tags, encoding="utf-8") as handle:
            data = json.load(handle)
        reversed_data = dict(data)
        reversed_data["field-tags"] = list(reversed(data["field-tags"]))
        with tempfile.TemporaryDirectory() as tmp:
            reordered = _write_json(tmp, "reordered.json", reversed_data)
            self.assertEqual(
                generate_field.build(tags), generate_field.build(reordered)
            )
            self.assertEqual(
                generate_field.build_glb(tags),
                generate_field.build_glb(reordered),
            )

    def test_no_capsule_or_deprecated_physics_attributes(self):
        tags = runfiles.Create().Rlocation(os.environ["TAGS_JSON"])
        xml_text = generate_field.build(tags)
        self.assertNotIn('type="capsule"', xml_text)
        self.assertNotIn("solmix", xml_text)
        self.assertNotIn("fricmix", xml_text)
        self.assertNotIn("primalnoslip", xml_text)

    def test_hollow_coral_and_clean_official_reef_xml(self):
        tags = runfiles.Create().Rlocation(os.environ["TAGS_JSON"])
        root = ET.fromstring(generate_field.build(tags))
        worldbody = root.find("worldbody")
        self.assertIsNotNone(worldbody)
        geom_names = {g.attrib["name"] for g in worldbody.findall("geom")}
        # Zero fake shoebox saddles or gray Algae cradle trays.
        for forbidden in ("algae_cradle", "algae_guide", "rail_in", "rail_out"):
            self.assertFalse(
                any(forbidden in n for n in geom_names),
                f"unexpected fake reef geometry matching {forbidden!r}",
            )
        # Coral 00 has 1 visual cylinder, 12 colliding wall staves, and the smooth
        # cylinder a robot's grip surfaces push on.
        coral0 = worldbody.find("body[@name='coral_00']")
        self.assertIsNotNone(coral0)
        coral_geoms = coral0.findall("geom")
        self.assertEqual(len(coral_geoms), 14)
        self.assertEqual(coral_geoms[0].attrib["name"], "coral_00_geom")
        self.assertEqual(coral_geoms[0].attrib["type"], "cylinder")
        self.assertEqual(coral_geoms[0].attrib["contype"], "0")
        self.assertEqual(coral_geoms[0].attrib["conaffinity"], "0")
        for idx, wall in enumerate(coral_geoms[1:13]):
            self.assertEqual(wall.attrib["name"], f"coral_00_wall_{idx:02d}")
            self.assertEqual(wall.attrib["type"], "box")
            self.assertEqual(wall.attrib["contype"], "2")
            self.assertEqual(wall.attrib["conaffinity"], "15")
        grip = coral_geoms[13]
        self.assertEqual(grip.attrib["name"], "coral_00_grip")
        self.assertEqual(grip.attrib["type"], "cylinder")
        self.assertEqual(grip.attrib["contype"], "32")
        self.assertEqual(grip.attrib["conaffinity"], "0")
        self.assertEqual(grip.attrib["mass"], "0")

    def test_rejects_non_finite_tag_inputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = _write_json(
                tmp,
                "zero_q.json",
                {
                    "field-tags": [
                        {
                            "ID": 1,
                            "pose": {
                                "translation": {"x": 1.0, "y": 2.0, "z": 1.0},
                                "rotation": {
                                    "quaternion": {
                                        "W": 0.0,
                                        "X": 0.0,
                                        "Y": 0.0,
                                        "Z": 0.0,
                                    }
                                },
                            },
                        }
                    ]
                },
            )
            with self.assertRaises(ValueError):
                generate_field.build(bad)
            with self.assertRaises(ValueError):
                generate_field.build_glb(bad)
            with self.assertRaises(ValueError):
                generate_field.fmt([math.nan])


if __name__ == "__main__":
    unittest.main()
