"""REQ-R2: the tag layouts the robot loads are WPILib's, in the centre frame."""

import json
import pathlib
import unittest

from main_processor.vision.data import centre_field_layout

_HERE = pathlib.Path(__file__).resolve().parent
_SOURCE = _HERE / "2025-reefscape-welded.json"
_CENTRED = "2025-reefscape-welded-centre.json"
_MUJOCO = _HERE.parents[1] / "configuration" / "mujoco"
# Reef tag 21 faces midfield; Station tag 12 is by the Blue wall.
_REEF_TAG_ID = 21
_STATION_TAG_ID = 12


class CentreFieldLayoutTest(unittest.TestCase):
    def test_checked_in_layouts_are_the_converted_source(self) -> None:
        expected = centre_field_layout.centred(_SOURCE.read_text(encoding="utf-8"))
        for path in (_HERE / _CENTRED, _MUJOCO / _CENTRED):
            with self.subTest(path=path):
                self.assertEqual(path.read_text(encoding="utf-8"), expected)

    def test_blue_is_on_positive_x(self) -> None:
        layout = json.loads((_HERE / _CENTRED).read_text(encoding="utf-8"))
        self.assertEqual(layout["origin"], "field_center")
        poses = {tag["ID"]: tag["pose"] for tag in layout["field-tags"]}
        reef = poses[_REEF_TAG_ID]
        self.assertAlmostEqual(reef["translation"]["x"], 3.452954)
        self.assertAlmostEqual(reef["translation"]["y"], 0.0001)
        # Half a turn about Z: it faces -X, towards midfield.
        self.assertAlmostEqual(abs(reef["rotation"]["quaternion"]["Z"]), 1.0)
        self.assertAlmostEqual(
            poses[_STATION_TAG_ID]["translation"]["x"], 7.922846
        )

    def test_refuses_a_layout_already_centred(self) -> None:
        text = (_HERE / _CENTRED).read_text(encoding="utf-8")
        with self.assertRaises(ValueError):
            centre_field_layout.centred(text)


if __name__ == "__main__":
    unittest.main()
