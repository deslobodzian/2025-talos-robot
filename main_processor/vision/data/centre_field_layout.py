#!/usr/bin/env python3
"""Rewrites WPILib's 2025 tag layout in the field-centre frame talOS uses.

WPILib measured it from the Blue wall's corner, +X away from the wall. talOS's
frame (WPILib's own from 2027) is half a turn from that about the field's centre.
The vision library publishes poses in whatever frame its layout is in, so the
robot must be given a converted one:

    D=main_processor/vision/data
    python3 $D/centre_field_layout.py $D/2025-reefscape-welded.json \\
        $D/2025-reefscape-welded-centre.json \\
        main_processor/configuration/mujoco/2025-reefscape-welded-centre.json
"""

import json
import pathlib
import sys

_METRES_DECIMALS = 9
_QUATERNION_DECIMALS = 12


def _rounded(value: float, decimals: int) -> float:
    return round(value, decimals) + 0.0  # -0.0 becomes 0.0


def centred(source: str) -> str:
    """The layout `source`, measured from the Blue wall, in the centre frame."""
    layout = json.loads(source)
    if layout.get("origin", "blue_wall") != "blue_wall":
        raise ValueError("the layout is not measured from the Blue wall")
    half_length_m = 0.5 * layout["field-dimensions"]["length"]
    half_width_m = 0.5 * layout["field-dimensions"]["width"]
    for tag in layout["field-tags"]:
        at = tag["pose"]["translation"]
        at["x"] = _rounded(half_length_m - at["x"], _METRES_DECIMALS)
        at["y"] = _rounded(half_width_m - at["y"], _METRES_DECIMALS)
        q = tag["pose"]["rotation"]["quaternion"]
        turned = {"W": -q["Z"], "X": -q["Y"], "Y": q["X"], "Z": q["W"]}
        tag["pose"]["rotation"]["quaternion"] = {
            axis: _rounded(value, _QUATERNION_DECIMALS)
            for axis, value in turned.items()
        }
    return json.dumps({"origin": "field_center", **layout}, indent=2) + "\n"


def main() -> None:
    source, *outputs = map(pathlib.Path, sys.argv[1:])
    text = centred(source.read_text(encoding="utf-8"))
    for output in outputs:
        output.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
