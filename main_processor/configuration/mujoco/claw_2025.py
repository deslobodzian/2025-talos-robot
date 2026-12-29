"""The Team 2910 Spectre claw of the 2025 robot MJCF: rollers, plates, CANranges.

Frame: the wrist axis is the origin, +x out of the claw's mouth, +y left, +z up
with the claw level. Three motors turn six contact surfaces: `intake_top` two
counter-rotating horizontal rollers, `intake_left` and `intake_right` two
vertical wheels each. Pieces move by contact with these alone.

How the soft parts are modelled:

- A wheel is a sphere of the wheel's radius centred on its shaft. At the wheel's
  own height it squeezes a Coral exactly as a flat wheel does, and sphere against
  cylinder is an analytic contact; a flat cylinder's rim gave spurious vertical
  normals that jammed the Coral.
- The give of the wheels is in their shafts: each hangs on springs, so the
  squeeze force follows the compression. Along its shaft a wheel is rigid, though
  real rubber leans. Springs there too (2/3 as stiff) lost Coral lying crosswise on
  the floor and did not stop the wedging that `_GUIDE_CONTACT` is about.
- The claw touches only the massless solid `grip` geom of a piece, by contact
  bits of its own. Coral stays hollow to the Reef.
- An Algae is rigid here, while the real ball gives and wraps round the rollers.
  Its give is in springs: what an Algae touches of a roller is a surface of its
  own (`_add_algae_surface`) that turns with the roller but yields fore and aft
  and up and down. They let the ball seat between the rollers, and throw it into
  the Net when the rollers reverse. The contact itself is firm: a soft one creeps
  under friction, so the motors never stall, and the stall is how the robot knows
  that it has an Algae.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

# Bits of the pieces' `grip` geoms (simulation/reefscape_2025/generate_field.py).
CORAL_GRIP_BIT = "32"
ALGAE_GRIP_BIT = "64"

# Plates meet the field (1), robots (4) and the carpet (16) as the rest of the
# robot does, and pieces by their smooth `grip` solids. The twelve flat staves of
# a Coral stand up to 2 mm proud of its true diameter at their corners, enough to
# lock it between the guides, whose gap is narrower than a Coral.
_PLATE_CONTACT = {
    "contype": "0",
    "conaffinity": str(1 | 4 | 16 | int(CORAL_GRIP_BIT) | int(ALGAE_GRIP_BIT)),
    "condim": "3",
    "priority": "1",
    "solref": "0.006 1",
    "friction": "0.3 0.005 0.0001",
}
# The guides' gap is 2.7 mm a side narrower than a Coral, and a Coral pressed into it
# squeezes oval. MuJoCo's contact stiffness at rest is m / (d * tc^2 * (1 - d)), with d
# solimp's impedance and tc solref's time constant: some 2e5 N/m a contact here for a
# Coral of 0.6 kg, two contacts a side. A thin ring of the Coral's PVC (6 mm wall,
# 54 mm mean radius, 1.2 GPa, 0.17 m of it bearing) gives 3e5 N/m a side, an estimate.
# At d = 0.98, six times as stiff, a Coral wedged there for good in 1 release of 60.
_GUIDE_CONTACT = _PLATE_CONTACT | {
    "solref": "0.005 1",
    "solimp": "0.86 0.86 0.001",
}

_FLEX_INERTIA = "0.001 0.001 0.001"
# Keep the vertical wheel shaft's synthetic fore-aft compliance clear of the
# front corner CANrange rays (MuJoCo <rangefinder> hits all non-transparent
# child geoms regardless of geom group).
_WHEEL_SENSOR_CLEARANCE_M = 0.001
_CORAL_CONTACT = {
    "contype": "0",
    "conaffinity": CORAL_GRIP_BIT,
    "condim": "4",
    "priority": "1",
    "solref": "0.006 1",
    "solimp": "0.8 0.95 0.006",
}
_ALGAE_CONTACT = {
    "contype": "0",
    "conaffinity": ALGAE_GRIP_BIT,
    "condim": "6",
    "priority": "2",
    "solref": "0.008 1",
    "solimp": "0.9 0.97 0.005",
}


def _add_flex_body(
    b,
    parent,
    name,
    pos,
    axes,
    stiffness_n_per_m,
    mass_kg,
    com,
    axis_ranges=None,
):
    """A body on springs along `axes`, damped at half of critical."""
    ee = b.p["end_effector"]
    body = ET.SubElement(parent, "body", name=name, pos=b.nums(*pos))
    travel = float(ee["flex_travel_m"])
    damping = 2.0 * 0.5 * math.sqrt(stiffness_n_per_m * float(ee["flex_moving_mass_kg"]))
    for label, axis in axes:
        lo, hi = (
            axis_ranges[label]
            if axis_ranges and label in axis_ranges
            else (-travel, travel)
        )
        ET.SubElement(
            body,
            "joint",
            name=f"{name}_{label}",
            type="slide",
            axis=axis,
            stiffness=b.num(stiffness_n_per_m),
            damping=b.num(damping),
            limited="true",
            range=b.nums(lo, hi),
        )
    ET.SubElement(
        body,
        "inertial",
        pos=b.nums(*com),
        mass=b.num(mass_kg),
        diaginertia=_FLEX_INERTIA,
    )
    b.moving_mass += mass_kg
    return body


def _add_spin_body(b, parent, name, axis, armature):
    body = ET.SubElement(parent, "body", name=name)
    attrs = {"name": f"{name}_hinge", "type": "hinge", "axis": axis}
    if armature > 0.0:  # this body is the one its motor turns
        attrs["armature"] = b.num(armature)
        attrs["frictionloss"] = b.num(
            float(b.p["end_effector"]["breakaway_friction_nm"])
        )
    attrs["damping"] = b.num(float(b.p["end_effector"]["bearing_damping_nms_per_rad"]))
    ET.SubElement(body, "joint", attrs)
    return body


def _add_algae_surface(b, wrist, name, pos, axis) -> None:
    """What of a horizontal roller an Algae touches: turns with it, on springs."""
    ee = b.p["end_effector"]
    part = f"{name}_algae"
    travel = float(ee["algae_travel_m"])
    mass = float(ee["algae_surface_mass_kg"])
    flex = ET.SubElement(wrist, "body", name=f"{part}_flex", pos=b.nums(*pos))
    for label, direction in (("x", "1 0 0"), ("z", "0 0 1")):
        ET.SubElement(
            flex, "joint", name=f"{part}_flex_{label}", type="slide", axis=direction,
            stiffness=b.num(float(ee["algae_stiffness_n_per_m"])),
            damping=b.num(float(ee["algae_damping_ns_per_m"])),
            limited="true", range=b.nums(-travel, travel),
        )
    ET.SubElement(
        flex, "inertial", pos="0 0 0", mass=b.num(mass), diaginertia=_FLEX_INERTIA
    )
    surface = ET.SubElement(flex, "body", name=f"{part}_surface")
    ET.SubElement(
        surface, "joint", name=f"{part}_hinge", type="hinge", axis=axis,
        armature=b.num(float(ee["algae_surface_inertia_kgm2"])),
    )
    b._add_geom(
        surface, part, "capsule", (0.0, 0.0, 0.0),
        (float(ee["horizontal_radius_m"]), float(ee["horizontal_half_length_m"])),
        rot=b.rx(math.pi / 2.0), record_solid=False,
        rgba=b.rgba["coral_roller"], mass=b.num(mass), group="3",
        friction=b.nums(
            float(ee["algae_friction"]), 0.01, float(ee["algae_rolling_friction_m"])
        ),
        **_ALGAE_CONTACT,
    )
    b.moving_mass += 2.0 * mass
    ET.SubElement(
        b.equality, "joint", name=f"{part}_shaft", joint1=f"{part}_hinge",
        joint2=f"{name}_hinge", polycoef="0 1 0 0 0", solref="0.005 1",
        solimp="0.99 0.999 0.001",
    )


def _add_horizontal_roller(b, wrist, name, pos, axis, armature) -> None:
    ee = b.p["end_effector"]
    radius = float(ee["horizontal_radius_m"])
    half = float(ee["horizontal_half_length_m"])
    flex = _add_flex_body(
        b,
        wrist,
        f"{name}_flex",
        pos,
        (("x", "1 0 0"), ("z", "0 0 1")),
        float(ee["horizontal_stiffness_n_per_m"]),
        float(ee["horizontal_flex_mass_kg"]),
        (0.0, 0.0, 0.0),
    )
    body = _add_spin_body(b, flex, name, axis, armature)
    mass = float(ee["horizontal_mass_kg"])
    soft = {"rot": b.rx(math.pi / 2.0), "record_solid": False}
    b._add_geom(
        body, f"{name}_coral", "capsule", (0.0, 0.0, 0.0), (radius, half),
        rgba=b.rgba["coral_roller"], mass=b.num(mass),
        friction=f"{b.num(float(ee['coral_friction']))} 0.005 0.0005",
        **soft, **_CORAL_CONTACT,
    )
    _add_algae_surface(b, wrist, name, pos, axis)
    b._add_roller_flutes(body, name, radius, half)
    b.moving_mass += mass


def _add_vertical_wheels(b, wrist, name, side_y, axis) -> None:
    ee = b.p["end_effector"]
    radius = float(ee["wheel_radius_m"])
    mass = float(ee["wheel_mass_kg"])
    heights = [float(z) for z in ee["wheel_heights_m"]]
    shaft_stiffness = float(ee["wheel_stiffness_n_per_m"])
    lateral_stiffnesses = [
        float(k) for k in ee["wheel_lateral_stiffness_n_per_m"]
    ]
    if len(lateral_stiffnesses) != len(heights):
        raise ValueError(
            "wheel_lateral_stiffness_n_per_m must match wheel_heights_m length"
        )
    shaft_flex_mass = float(ee["wheel_flex_mass_kg"]) / (len(heights) + 1)
    shaft_x = float(ee["shaft_x_m"])
    shaft_y = side_y * float(ee["shaft_y_m"])
    colours = (b.rgba["wheel_upper"], b.rgba["wheel_lower"])
    half_width = float(ee["wheel_half_width_m"])

    # Shared fore-aft `flex_x` shaft carrying per-wheel independent lateral
    # `flex_y` slides coupled in spin via `<equality><joint>` so a ±3-5 mm
    # vertical Coral shift keeps all four vertical wheels firmly loaded.
    # Cap forward `+x` travel behind the front corner CANrange rays so synthetic
    # shaft compliance never pushes the spinning wheel under `coral_front_left`
    # or `coral_front_right`.
    # The upper wheel carries `<name>_hinge` at `(shaft_x, ±shaft_y, 0)` to
    # preserve Studio's articulated GLB joint hierarchy.
    travel = float(ee["flex_travel_m"])
    corner_sensor_xs = [
        float(sensor["position_m"][0])
        for sensor in b.p.get("range_sensors", ())
        if sensor.get("name") in ("coral_front_left", "coral_front_right")
    ]
    max_forward_x = travel
    if corner_sensor_xs:
        max_forward_x = min(
            travel,
            max(0.0, min(corner_sensor_xs) - shaft_x - radius - _WHEEL_SENSOR_CLEARANCE_M),
        )
    shaft_flex = _add_flex_body(
        b,
        wrist,
        f"{name}_flex",
        (shaft_x, shaft_y, 0.0),
        (("x", "1 0 0"),),
        shaft_stiffness,
        shaft_flex_mass,
        (0.0, 0.0, sum(heights) / len(heights)),
        axis_ranges={"x": (-travel, max_forward_x)},
    )
    primary_flex_y = _add_flex_body(
        b,
        shaft_flex,
        f"{name}_wheel_0_flex",
        (0.0, 0.0, 0.0),
        (("y", "0 1 0"),),
        lateral_stiffnesses[0],
        shaft_flex_mass,
        (0.0, 0.0, heights[0]),
    )
    primary_body = _add_spin_body(
        b, primary_flex_y, name, axis, b.armature(b.p["motors"][name])
    )
    for idx, (height, rgba, lat_k) in enumerate(
        zip(heights, colours, lateral_stiffnesses)
    ):
        if idx == 0:
            wheel_body = primary_body
            wheel_pos = (0.0, 0.0, height)
        else:
            wheel_flex_y = _add_flex_body(
                b,
                shaft_flex,
                f"{name}_wheel_{idx}_flex",
                (0.0, 0.0, height),
                (("y", "0 1 0"),),
                lat_k,
                shaft_flex_mass,
                (0.0, 0.0, 0.0),
            )
            wheel_body = _add_spin_body(
                b, wheel_flex_y, f"{name}_wheel_{idx}_body", axis, 0.0
            )
            wheel_pos = (0.0, 0.0, 0.0)
            ET.SubElement(
                b.equality,
                "joint",
                name=f"{name}_wheel_{idx}_shaft",
                joint1=f"{name}_wheel_{idx}_body_hinge",
                joint2=f"{name}_hinge",
                polycoef="0 1 0 0 0",
                solref="0.005 1",
                solimp="0.99 0.999 0.001",
            )
        b._add_geom(
            wheel_body, f"{name}_wheel_{idx}", "sphere", wheel_pos, (radius,),
            rgba=rgba, mass=b.num(mass), record_solid=False, group="3",
            friction=f"{b.num(float(ee['coral_friction']))} 0.005 0.0005",
            **_CORAL_CONTACT,
        )
        b._add_geom(
            primary_body, f"{name}_tread_{idx}", "cylinder", (0.0, 0.0, height),
            (radius, half_width), rgba=rgba, record_solid=False, **b.visual_only,
        )
        # A mark on the face, so that spin is visible.
        b._add_geom(
            primary_body, f"{name}_mark_{idx}", "box",
            (0.5 * radius, 0.0, height),
            (0.4 * radius, 0.004, half_width + 0.001),
            rgba=b.rgba["accent_gold"], record_solid=False, **b.visual_only,
        )
        b.moving_mass += mass


def _add_guides(guide, plate) -> None:
    """The guide plates' edges: capsules of the plate's thickness, end to end.

    A chain leaves no gap to catch the rim of a tilted Coral. The capsules lie half
    a thickness inside the outline, so their surfaces are on it.
    """
    radius = float(guide["half_thickness_m"])
    points = [(float(x), float(y)) for x, y in guide["edge_m"]]
    for i, ((x0, y0), (x1, y1)) in enumerate(zip(points, points[1:])):
        length = math.hypot(x1 - x0, y1 - y0)
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        cx, cy = 0.5 * (x0 + x1) - radius * uy, 0.5 * (y0 + y1) + radius * ux
        for sy, side in ((1.0, "left"), (-1.0, "right")):
            # Turns the capsule's own axis (z) onto the edge.
            rot = (
                (0.0, -sy * uy, ux),
                (0.0, ux, sy * uy),
                (-1.0, 0.0, 0.0),
            )
            plate(
                f"claw_guide_{side}_{i}", (cx, sy * cy, float(guide["z_m"])),
                (radius, 0.5 * length), "capsule", rot=rot, **_GUIDE_CONTACT,
            )


def build_claw(b, wrist, wrist_world) -> None:
    ee = b.p["end_effector"]
    motors = b.p["motors"]

    def plate(name, pos, half, kind="box", rgba="wrist", **extra):
        b._add_geom(
            wrist, name, kind, pos, half, rgba=b.rgba[rgba],
            body_world_pos=wrist_world, record_solid=False, **extra,
        )

    # Roof over the Coral, plates and posts beside it, and the lower guides hidden
    # under the vertical wheels. Smooth plastic and plate.
    for p in ee["plates"]:
        x, y, z = (float(v) for v in p["pos_m"])
        sides = (("_left", y), ("_right", -y)) if p.get("mirrored") else (("", y),)
        for suffix, side_y in sides:
            plate(
                p["name"] + suffix, (x, side_y, z), tuple(p["half_m"]),
                p.get("kind", "box"), **_PLATE_CONTACT,
            )
    _add_guides(ee["guide"], plate)
    # Arms that carry the upper roller, and the wrist tube: seen, not touched.
    up_x, up_z = (float(v) for v in ee["upper_roller_xz_m"])
    low_x, low_z = (float(v) for v in ee["lower_roller_xz_m"])
    arm_y = float(ee["horizontal_half_length_m"]) + float(ee["horizontal_radius_m"])
    dx, dz = up_x - 0.05, up_z
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        plate(
            f"claw_upper_arm_{side}",
            (0.5 * (up_x + 0.05), sy * arm_y, 0.5 * up_z),
            (0.5 * math.hypot(dx, dz), 0.003, 0.016),
            rgba="extension_stage1",
            rot=b.ry(-math.atan2(dz, dx)),
            **b.visual_only,
        )
    plate(
        "wrist_tube", (0.0, 0.0, 0.0), (0.020, arm_y),
        "cylinder", rot=b.rx(math.pi / 2.0), **b.visual_only,
    )

    # Joint directions follow the motors' `inverted` settings in
    # end_effector.toml: positive volts draw a Coral in on every motor.
    _add_horizontal_roller(
        b, wrist, "intake_top", (low_x, 0.0, low_z), "0 -1 0",
        b.armature(motors["intake_top"]),
    )
    _add_horizontal_roller(
        b, wrist, "intake_top_upper", (up_x, 0.0, up_z), "0 1 0", 0.0
    )
    ET.SubElement(
        b.equality, "joint", name="intake_top_belt",
        joint1="intake_top_upper_hinge", joint2="intake_top_hinge",
        polycoef=f"0 {b.num(1.0 / float(ee['upper_roller_reduction']))} 0 0 0",
    )
    _add_vertical_wheels(b, wrist, "intake_left", 1.0, "0 0 -1")
    _add_vertical_wheels(b, wrist, "intake_right", -1.0, "0 0 -1")
    for name in ("intake_top", "intake_left", "intake_right"):
        ET.SubElement(b.actuators, "motor", name=name, joint=f"{name}_hinge")

    # Where a seated Coral and a wedged Algae sit; nothing holds them there.
    # Local +z of coral_hold is the Coral's axis.
    ET.SubElement(
        wrist, "site", name="coral_hold", pos=b.nums(*ee["coral_hold_m"]),
        zaxis="1 0 0", size="0.02", rgba="0 1 1 0.5", group="4",
    )
    ET.SubElement(
        wrist, "site", name="algae_hold", pos=b.nums(*ee["algae_hold_m"]),
        size="0.02", rgba="0 0.9 0.8 0.5", group="4",
    )
