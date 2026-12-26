"""Mechanism sub-builders for the Team 2910 Spectre 2025 REEFSCAPE robot MJCF.

Builds the 3-DOF pivoting telescoping arm (shoulder pivot + 2-stage cascade
extension + articulated wrist) and the three-motor Coral/Algae claw, which moves
pieces by roller contact alone.
Factored out of `generate_robot_2025.py` to keep each generator module cohesive
and under the repository file-size cap while producing deterministic XML.
Stdlib-only Python 3.11+.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

if __package__:
    from . import claw_2025 as claw
else:
    import claw_2025 as claw

_SHOULDER_DAMPING_NMS_PER_RAD = 4.0
_SHOULDER_FRICTIONLOSS_NM = 0.4
_EXTENSION_DAMPING_NS_PER_M = 3.0
_EXTENSION_FRICTIONLOSS_N = 0.8
_STAGE1_DAMPING_NS_PER_M = 12.0
_WRIST_DAMPING_NMS_PER_RAD = 2.0
# A tendon range needs both ends; the lower one is out of the wrist's reach.
_WRIST_STOP_UNBOUNDED_RAD = -10.0


def _add_tower_strut(
    b,
    name: str,
    p0: tuple[float, float],
    p1: tuple[float, float],
    y_m: float,
    half_y: float,
    half_z: float,
    rgba: str,
) -> None:
    dx, dz = p1[0] - p0[0], p1[1] - p0[1]
    length = math.hypot(dx, dz)
    centre = ((p0[0] + p1[0]) / 2.0, y_m, (p0[1] + p1[1]) / 2.0)
    b._add_geom(
        b.chassis,
        name,
        "box",
        centre,
        (length / 2.0, half_y, half_z),
        rot=b.ry(-math.atan2(dz, dx)),
        rgba=rgba,
    )


def build_spectre_arm_and_claw(b) -> None:
    sh = b.p["shoulder"]
    ext = b.p["extension"]
    wr = b.p["wrist"]

    piv_x = float(sh["pivot_x_m"])
    piv_z = float(sh["pivot_z_m"])
    tower_y = float(sh["tower_y_m"])
    sh_min = float(sh["min_angle_rad"])
    sh_max = float(sh["max_angle_rad"])
    rail_x0 = float(sh["outer_rail_min_x_m"])
    rail_x1 = float(sh["outer_rail_max_x_m"])
    sh_mass = float(sh["mass_kg"])

    sh_leader = sh["leader_motor"]
    sh_followers = sh.get("followers", [])
    sh_armature = b.armature(b.p["motors"][sh_leader]) + sum(
        b.armature(b.p["motors"][f["name"]]) for f in sh_followers
    )

    # Twin angled aluminum A-frame shoulder pivot towers on chassis.
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        ty = sy * tower_y
        _add_tower_strut(
            b,
            f"shoulder_tower_front_{side}",
            (-0.070, 0.080),
            (piv_x, piv_z),
            ty,
            0.013,
            0.018,
            b.rgba["tower"],
        )
        _add_tower_strut(
            b,
            f"shoulder_tower_rear_{side}",
            (-0.335, 0.080),
            (piv_x, piv_z),
            ty,
            0.013,
            0.018,
            b.rgba["tower"],
        )
        b._add_geom(
            b.chassis,
            f"shoulder_tower_gusset_{side}",
            "box",
            (piv_x + 0.020, ty, piv_z - 0.035),
            (0.055, 0.010, 0.048),
            rgba=b.rgba["accent_gold"],
            record_solid=False,
            **b.visual_only,
        )
        b._add_geom(
            b.chassis,
            f"shoulder_pivot_hub_{side}",
            "cylinder",
            (piv_x, ty, piv_z),
            (0.034, 0.018),
            rot=b.rx(math.pi / 2.0),
            rgba=b.rgba["accent_gold"],
            record_solid=False,
            **b.visual_only,
        )
    b._add_geom(
        b.chassis,
        "shoulder_tower_crossbar",
        "box",
        (piv_x, 0.0, 0.110),
        (0.025, tower_y - 0.015, 0.020),
        rgba=b.rgba["tower"],
    )

    # 1-DOF arm shoulder body: axis (0, -1, 0) so q = 0 points +X forward and
    # q = +pi/2 points +Z straight up.
    sh_pos = (piv_x, 0.0, piv_z)
    sh_body = ET.SubElement(
        b.chassis,
        "body",
        name="shoulder",
        pos=b.nums(*sh_pos),
        xyaxes=b.xyaxes(b.ry(-float(sh["zero_offset_rad"]))),
    )
    b.bodies["shoulder"] = sh_body
    b._exclude("chassis", "shoulder")
    ET.SubElement(
        sh_body,
        "joint",
        name="shoulder_hinge",
        type="hinge",
        axis="0 -1 0",
        limited="true",
        range=f"{b.num(sh_min)} {b.num(sh_max)}",
        armature=b.num(sh_armature),
        damping=b.num(_SHOULDER_DAMPING_NMS_PER_RAD),
        frictionloss=b.num(_SHOULDER_FRICTIONLOSS_NM),
    )
    rail_cx = 0.5 * (rail_x0 + rail_x1)
    rail_hx = 0.5 * (rail_x1 - rail_x0)
    ET.SubElement(
        sh_body,
        "inertial",
        pos=b.nums(rail_cx * 0.7, 0.0, 0.0),
        mass=b.num(sh_mass),
        diaginertia="0.06 0.14 0.12",
    )
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            sh_body,
            f"shoulder_rail_{side}",
            "box",
            (rail_cx, sy * 0.130, 0.0),
            (rail_hx, 0.014, 0.028),
            rgba=b.rgba["shoulder"],
            body_world_pos=sh_pos,
        )
        b._add_geom(
            sh_body,
            f"shoulder_motor_can_{side}",
            "cylinder",
            (-0.030, sy * 0.156, -0.012),
            (0.030, 0.032),
            rot=b.rx(math.pi / 2.0),
            rgba=b.rgba["accent_gold"],
            body_world_pos=sh_pos,
            record_solid=False,
            **b.visual_only,
        )
    b._add_geom(
        sh_body,
        "shoulder_rear_crossbar",
        "box",
        (-0.035, 0.0, 0.0),
        (0.030, 0.116, 0.028),
        rgba=b.rgba["shoulder"],
        body_world_pos=sh_pos,
    )
    b._add_geom(
        sh_body,
        "shoulder_front_collar",
        "box",
        (rail_x1 - 0.020, 0.0, 0.0),
        (0.016, 0.116, 0.022),
        rgba=b.rgba["extension_stage1"],
        body_world_pos=sh_pos,
        record_solid=False,
        **b.visual_only,
    )
    b.moving_mass += sh_mass

    ET.SubElement(
        b.actuators, "motor", name=sh_leader, joint="shoulder_hinge"
    )
    for fol in sh_followers:
        attrs = {"name": fol["name"], "joint": "shoulder_hinge"}
        if fol.get("oppose"):
            attrs["gear"] = "-1"
        ET.SubElement(b.actuators, "motor", attrs)

    # 2-stage cascade telescoping extension (children of shoulder, axis +X).
    base_len = float(ext["base_length_m"])
    wrist_drop = float(wr["drop_m"])
    stroke = float(ext["stroke_m"])
    spool_r = float(ext["spool_radius_m"])
    stage1_mass = float(ext["stage1_mass_kg"])
    car_mass = float(ext["carriage_mass_kg"])
    ext_leader = ext["leader_motor"]
    ext_followers = ext.get("followers", [])
    actuator_gear = 1.0 / spool_r
    ext_leader_p = b.p["motors"][ext_leader]
    slide_armature = (
        (float(ext_leader_p["gear"]) / spool_r) ** 2
        * float(ext_leader_p["rotor_inertia_kg_m2"])
        * (1 + len(ext_followers))
    )

    stage1_body = ET.SubElement(
        sh_body, "body", name="extension_stage1", pos="0 0 0"
    )
    b.bodies["extension_stage1"] = stage1_body
    b._exclude("chassis", "extension_stage1")
    b._exclude("shoulder", "extension_stage1")
    ET.SubElement(
        stage1_body,
        "joint",
        name="extension_stage1_slide",
        type="slide",
        axis="1 0 0",
        limited="true",
        range=f"0 {b.num(0.5 * stroke)}",
        damping=b.num(_STAGE1_DAMPING_NS_PER_M),
    )
    ET.SubElement(
        stage1_body,
        "inertial",
        pos="0.30 0 0",
        mass=b.num(stage1_mass),
        diaginertia="0.03 0.07 0.06",
    )
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            stage1_body,
            f"extension_stage1_{side}",
            "box",
            (0.300, sy * 0.098, 0.0),
            (0.280, 0.011, 0.022),
            rgba=b.rgba["extension_stage1"],
            body_world_pos=sh_pos,
            record_solid=False,
            **b.visual_only,
        )
    b._add_geom(
        stage1_body,
        "extension_stage1_collar",
        "box",
        (0.565, 0.0, 0.0),
        (0.015, 0.088, 0.018),
        rgba=b.rgba["accent_gold"],
        body_world_pos=sh_pos,
        record_solid=False,
        **b.visual_only,
    )
    b.moving_mass += stage1_mass

    car_body = ET.SubElement(
        sh_body, "body", name="extension_carriage", pos="0 0 0"
    )
    b.bodies["extension_carriage"] = car_body
    b._exclude("chassis", "extension_carriage")
    b._exclude("shoulder", "extension_carriage")
    b._exclude("extension_stage1", "extension_carriage")
    ET.SubElement(
        car_body,
        "joint",
        name="extension_carriage_slide",
        type="slide",
        axis="1 0 0",
        limited="true",
        range=f"0 {b.num(stroke)}",
        armature=b.num(slide_armature),
        damping=b.num(_EXTENSION_DAMPING_NS_PER_M),
        frictionloss=b.num(_EXTENSION_FRICTIONLOSS_N),
    )
    ET.SubElement(
        car_body,
        "inertial",
        pos="0.38 0 0",
        mass=b.num(car_mass),
        diaginertia="0.03 0.08 0.07",
    )
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            car_body,
            f"extension_carriage_{side}",
            "box",
            (0.360, sy * 0.072, 0.0),
            (0.280, 0.009, 0.018),
            rgba=b.rgba["extension_carriage"],
            body_world_pos=sh_pos,
        )
        # The wrist axis hangs below the telescope on a drop plate.
        b._add_geom(
            car_body,
            f"extension_wrist_drop_{side}",
            "box",
            (base_len - 0.030, sy * 0.092, -0.5 * wrist_drop),
            (0.030, 0.006, 0.5 * wrist_drop + 0.018),
            rgba=b.rgba["extension_carriage"],
            body_world_pos=sh_pos,
            record_solid=False,
            **b.visual_only,
        )
        b._add_geom(
            car_body,
            f"wrist_pivot_hub_{side}",
            "cylinder",
            (base_len, sy * 0.102, -wrist_drop),
            (0.022, 0.010),
            rot=b.rx(math.pi / 2.0),
            rgba=b.rgba["accent_gold"],
            body_world_pos=sh_pos,
            record_solid=False,
            **b.visual_only,
        )
    b.moving_mass += car_mass

    ET.SubElement(
        b.equality,
        "joint",
        name="extension_stage1_sync",
        joint1="extension_stage1_slide",
        joint2="extension_carriage_slide",
        polycoef="0 0.5 0 0 0",
    )
    ET.SubElement(
        b.actuators,
        "motor",
        name=ext_leader,
        joint="extension_carriage_slide",
        gear=b.num(actuator_gear),
    )
    for fol in ext_followers:
        gear = -actuator_gear if fol.get("oppose") else actuator_gear
        ET.SubElement(
            b.actuators,
            "motor",
            name=fol["name"],
            joint="extension_carriage_slide",
            gear=b.num(gear),
        )

    wrist_world = (sh_pos[0] + base_len, sh_pos[1], sh_pos[2] - wrist_drop)
    wr_body = ET.SubElement(
        car_body,
        "body",
        name="wrist",
        pos=b.nums(base_len, 0.0, -wrist_drop),
        xyaxes=b.xyaxes(b.ry(-float(wr["zero_offset_rad"]))),
    )
    b.bodies["wrist"] = wr_body
    for other in ("chassis", "shoulder", "extension_stage1", "extension_carriage"):
        b._exclude(other, "wrist")
    ET.SubElement(
        wr_body,
        "joint",
        name="wrist_hinge",
        type="hinge",
        axis="0 -1 0",
        limited="true",
        range=(
            f"{b.num(float(wr['min_angle_rad']))} "
            f"{b.num(float(wr['max_angle_rad']))}"
        ),
        armature=b.num(b.armature(b.p["motors"][wr["motor"]])),
        damping=b.num(_WRIST_DAMPING_NMS_PER_RAD),
    )
    # The rails stop the wrist sooner the shorter the arm. A tendon limit, not a
    # contact: the claw and the arm are otherwise excluded from colliding.
    stop = ET.SubElement(
        b.tendons,
        "fixed",
        name="wrist_arm_stop",
        limited="true",
        range=(
            f"{b.num(_WRIST_STOP_UNBOUNDED_RAD)} "
            f"{b.num(float(wr['retracted_max_angle_rad']))}"
        ),
    )
    ET.SubElement(stop, "joint", joint="wrist_hinge", coef="1")
    ET.SubElement(
        stop,
        "joint",
        joint="extension_carriage_slide",
        coef=b.num(-float(wr["retracted_max_slope_rad_per_m"])),
    )
    ET.SubElement(
        wr_body,
        "inertial",
        pos=b.nums(*(float(v) for v in wr["com_m"])),
        mass=b.num(float(wr["mass_kg"])),
        diaginertia="0.02 0.03 0.03",
    )
    b.moving_mass += float(wr["mass_kg"])
    ET.SubElement(b.actuators, "motor", name=wr["motor"], joint="wrist_hinge")
    claw.build_claw(b, wr_body, wrist_world)
