"""Mechanism sub-builders for the Team 2910 Spectre 2025 REEFSCAPE robot MJCF.

Builds the 3-DOF pivoting telescoping arm (shoulder pivot + 2-stage cascade
extension + articulated wrist) and 3-roller multi-tool Coral/Algae claw.
Factored out of `generate_robot_2025.py` to keep each generator module cohesive
and under the repository file-size cap while producing deterministic XML.
Stdlib-only Python 3.11+.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

_SHOULDER_DAMPING_NMS_PER_RAD = 4.0
_SHOULDER_FRICTIONLOSS_NM = 0.4
_EXTENSION_DAMPING_NS_PER_M = 3.0
_EXTENSION_FRICTIONLOSS_N = 0.8
_STAGE1_DAMPING_NS_PER_M = 12.0
_WRIST_DAMPING_NMS_PER_RAD = 2.0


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
    ee = b.p["end_effector"]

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
        b.chassis, "body", name="shoulder", pos=b.nums(*sh_pos)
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
        b._add_geom(
            car_body,
            f"extension_wrist_clevis_{side}",
            "box",
            (base_len - 0.005, sy * 0.092, 0.0),
            (0.025, 0.008, 0.026),
            rgba=b.rgba["extension_carriage"],
            body_world_pos=sh_pos,
            record_solid=False,
            **b.visual_only,
        )
        b._add_geom(
            car_body,
            f"wrist_pivot_hub_{side}",
            "cylinder",
            (base_len, sy * 0.102, 0.0),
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

    # Articulated wrist & Spectre 3-roller pass-through Coral/Algae claw.
    wr_motor = wr["motor"]
    wr_mass = float(wr["mass_kg"])
    coral_hold = tuple(float(v) for v in wr["coral_hold_pos_m"])
    algae_hold = tuple(float(v) for v in wr["algae_hold_pos_m"])
    wr_world_pos = (sh_pos[0] + base_len, sh_pos[1], sh_pos[2])

    wr_body = ET.SubElement(
        car_body, "body", name="wrist", pos=b.nums(base_len, 0.0, 0.0)
    )
    b.bodies["wrist"] = wr_body
    b._exclude("chassis", "wrist")
    b._exclude("shoulder", "wrist")
    b._exclude("extension_stage1", "wrist")
    b._exclude("extension_carriage", "wrist")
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
        armature=b.num(b.armature(b.p["motors"][wr_motor])),
        damping=b.num(_WRIST_DAMPING_NMS_PER_RAD),
    )
    ET.SubElement(
        wr_body,
        "inertial",
        pos="0.11 0 0.03",
        mass=b.num(wr_mass),
        diaginertia="0.03 0.04 0.03",
    )

    # Colliding wrist hub stays strictly behind x <= +0.010 m so both Coral at
    # (0.160, 0, 0) and Algae at (0.220, 0, 0.020) (R = 0.2032 m) clear it with
    # zero release overlap; sculpted 3-roller claw cheeks are visual-only.
    b._add_geom(
        wr_body,
        "wrist_hub",
        "box",
        (-0.010, 0.0, 0.0),
        (0.020, 0.082, 0.024),
        rgba=b.rgba["wrist"],
        body_world_pos=wr_world_pos,
    )
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            wr_body,
            f"claw_cheek_{side}",
            "box",
            (0.115, sy * 0.110, 0.0),
            (0.115, 0.007, 0.048),
            rgba=b.rgba["wrist"],
            body_world_pos=wr_world_pos,
            record_solid=False,
            **b.visual_only,
        )
        b._add_geom(
            wr_body,
            f"claw_algae_jaw_{side}",
            "box",
            (0.068, sy * 0.110, 0.112),
            (0.016, 0.007, 0.105),
            rot=b.ry(0.32),
            rgba=b.rgba["extension_stage1"],
            body_world_pos=wr_world_pos,
            record_solid=False,
            **b.visual_only,
        )
        b._add_geom(
            wr_body,
            f"claw_trim_{side}",
            "box",
            (0.135, sy * 0.118, 0.0),
            (0.075, 0.002, 0.012),
            rgba=b.rgba["accent_gold"],
            body_world_pos=wr_world_pos,
            record_solid=False,
            **b.visual_only,
        )

    # Two passive front Coral pass-through guide rollers forming the 3-roller
    # tunnel with the rear driven coral_roller around coral_hold (0.160, 0, 0).
    r_hl = float(ee["roller_width_m"]) / 2.0
    coral_r = float(ee["coral_roller_radius_m"])
    for idx, rz in enumerate((0.056, -0.056)):
        b._add_geom(
            wr_body,
            f"coral_guide_roller_{idx}",
            "cylinder",
            (0.224, 0.0, rz),
            (0.014, r_hl),
            rot=b.rx(math.pi / 2.0),
            rgba=b.rgba["coral_roller"],
            body_world_pos=wr_world_pos,
            record_solid=False,
            **b.visual_only,
        )

    b.moving_mass += wr_mass
    ET.SubElement(b.actuators, "motor", name=wr_motor, joint="wrist_hinge")

    # Coral & Algae hold / capture / eject sites on wrist body.
    # coral_hold has identity orientation (local +Z = Coral tube axis):
    # - At alpha = 0 deg (CORAL_L4), wrist -Z points straight DOWN onto L4 pipe.
    # - At alpha = +55 deg (CORAL_L2/L3), wrist -Z points -35 deg down-forward
    #   coaxially along the 35 deg Reef branches.
    ET.SubElement(
        wr_body,
        "site",
        name="coral_hold",
        type="sphere",
        pos=b.nums(*coral_hold),
        quat="1 0 0 0",
        size="0.025",
        rgba="0 1 1 0.5",
        group="4",
    )
    ET.SubElement(
        wr_body,
        "site",
        name="coral_capture",
        type="box",
        pos="0.175 0 -0.015",
        size="0.14 0.14 0.175",
        rgba="0 1 0.5 0.25",
        group="4",
    )
    # coral_eject +X points along wrist -Z (0, 0, -1) for gentle coaxial slide-on.
    ET.SubElement(
        wr_body,
        "site",
        name="coral_eject",
        type="sphere",
        pos=b.nums(coral_hold[0], coral_hold[1], coral_hold[2] - 0.020),
        xyaxes="0 0 -1 0 1 0",
        size="0.025",
        rgba="1 0.4 0 0.6",
        group="4",
    )

    ET.SubElement(
        wr_body,
        "site",
        name="algae_hold",
        type="sphere",
        pos=b.nums(*algae_hold),
        size="0.03",
        rgba="0 0.9 0.8 0.5",
        group="4",
    )
    ET.SubElement(
        wr_body,
        "site",
        name="algae_capture",
        type="box",
        pos=b.nums(algae_hold[0] + 0.010, algae_hold[1], algae_hold[2]),
        size="0.14 0.18 0.14",
        rgba="0 0.8 0.7 0.25",
        group="4",
    )
    # algae_eject +X points along wrist +X for clean Barge Net lob & Processor push.
    ET.SubElement(
        wr_body,
        "site",
        name="algae_eject",
        type="sphere",
        pos=b.nums(*algae_hold),
        xyaxes="1 0 0 0 1 0",
        size="0.03",
        rgba="1 0.3 0 0.6",
        group="4",
    )

    # Driven Coral & Algae rollers on wrist body.
    r_mass = float(ee["roller_mass_kg"])

    coral_m = ee["coral_motor"]
    coral_r_pos = (0.084, 0.0, 0.0)
    coral_r_body = ET.SubElement(
        wr_body, "body", name="coral_roller", pos=b.nums(*coral_r_pos)
    )
    b._exclude("wrist", "coral_roller")
    ET.SubElement(
        coral_r_body,
        "joint",
        name="coral_roller_hinge",
        type="hinge",
        axis="0 1 0",
        armature=b.num(b.armature(b.p["motors"][coral_m])),
    )
    b._add_geom(
        coral_r_body,
        "coral_roller_geom",
        "cylinder",
        (0.0, 0.0, 0.0),
        (coral_r, r_hl),
        rot=b.rx(math.pi / 2.0),
        rgba=b.rgba["coral_roller"],
        body_world_pos=tuple(wr_world_pos[k] + coral_r_pos[k] for k in range(3)),
        mass=b.num(r_mass),
        record_solid=False,
        **b.visual_only,
    )
    b._add_roller_flutes(coral_r_body, "coral_roller", coral_r, r_hl)
    b.moving_mass += r_mass
    ET.SubElement(b.actuators, "motor", name=coral_m, joint="coral_roller_hinge")

    algae_m = ee["algae_motor"]
    algae_r = float(ee["algae_roller_radius_m"])
    algae_r_pos = (0.125, 0.0, 0.205)
    algae_r_body = ET.SubElement(
        wr_body, "body", name="algae_roller", pos=b.nums(*algae_r_pos)
    )
    b._exclude("wrist", "algae_roller")
    b._exclude("coral_roller", "algae_roller")
    ET.SubElement(
        algae_r_body,
        "joint",
        name="algae_roller_hinge",
        type="hinge",
        axis="0 1 0",
        armature=b.num(b.armature(b.p["motors"][algae_m])),
    )
    b._add_geom(
        algae_r_body,
        "algae_roller_geom",
        "cylinder",
        (0.0, 0.0, 0.0),
        (algae_r, r_hl),
        rot=b.rx(math.pi / 2.0),
        rgba=b.rgba["algae_roller"],
        body_world_pos=tuple(wr_world_pos[k] + algae_r_pos[k] for k in range(3)),
        mass=b.num(r_mass),
        record_solid=False,
        **b.visual_only,
    )
    b._add_roller_flutes(algae_r_body, "algae_roller", algae_r, r_hl)
    b.moving_mass += r_mass
    ET.SubElement(b.actuators, "motor", name=algae_m, joint="algae_roller_hinge")

    # ManipulatorRules aux directives: coaxial Coral alignment + t=0 preload claim.
    ET.SubElement(
        b.custom,
        "text",
        name="manipulator_aux:coral_roller",
        data="piece_prefix=coral_ align_hold=1 preload_capture=1",
    )
    ET.SubElement(
        b.custom,
        "text",
        name="manipulator_aux:algae_roller",
        data="piece_prefix=algae_",
    )
