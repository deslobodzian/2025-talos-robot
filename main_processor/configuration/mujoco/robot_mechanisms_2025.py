"""Mechanism sub-builders for the articulated 2025 REEFSCAPE robot MJCF.

Factored out of `generate_robot_2025.py` to keep each generator module cohesive
and under the repository file-size cap while producing deterministic XML.
Stdlib-only Python 3.11+.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

_ELEVATOR_DAMPING_NS_PER_M = 4.0
_ELEVATOR_FRICTIONLOSS_N = 1.0
_STAGE1_DAMPING_NS_PER_M = 15.0
_WRIST_DAMPING_NMS_PER_RAD = 2.5
_INTAKE_PIVOT_DAMPING_NMS_PER_RAD = 0.25


def build_elevator_and_wrist(b) -> None:
    el = b.p["elevator"]
    wr = b.p["wrist"]
    ee = b.p["end_effector"]

    mast_x = float(el["mast_x_m"])
    car_x = float(el["carriage_x_m"])
    base_z = float(el["wrist_base_z_m"])
    stroke = float(el["stroke_m"])
    spool_r = float(el["spool_radius_m"])
    stage1_mass = float(el["stage1_mass_kg"])
    car_mass = float(el["carriage_mass_kg"])

    leader_m = el["leader_motor"]
    followers = el.get("followers", [])
    actuator_gear = 1.0 / spool_r
    leader_p = b.p["motors"][leader_m]
    slide_armature = (
        (float(leader_p["gear"]) / spool_r) ** 2
        * float(leader_p["rotor_inertia_kg_m2"])
        * (1 + len(followers))
    )

    # Fixed outer elevator mast uprights on chassis (y = +/- 0.195 m, leaving
    # central y in [-0.165, +0.165] m unobstructed across full height).
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            b.chassis,
            f"elevator_mast_{side}",
            "box",
            (mast_x, sy * 0.195, 0.568),
            (0.025, 0.015, 0.482),
            rgba=b.rgba["elevator_mast"],
        )
    b._add_geom(
        b.chassis,
        "elevator_mast_base",
        "box",
        (mast_x, 0.0, 0.105),
        (0.025, 0.180, 0.018),
        rgba=b.rgba["elevator_mast"],
    )

    # Synchronized visual stage-1 elevator carriage (0.5x carriage travel).
    stage1_pos = (mast_x, 0.0, 0.568)
    stage1_body = ET.SubElement(
        b.chassis, "body", name="elevator_stage1", pos=b.nums(*stage1_pos)
    )
    b.bodies["elevator_stage1"] = stage1_body
    b._exclude("chassis", "elevator_stage1")
    ET.SubElement(
        stage1_body,
        "joint",
        name="elevator_stage1_slide",
        type="slide",
        axis="0 0 1",
        limited="true",
        range=f"0 {b.num(0.5 * stroke)}",
        damping=b.num(_STAGE1_DAMPING_NS_PER_M),
    )
    ET.SubElement(
        stage1_body,
        "inertial",
        pos="0 0 0",
        mass=b.num(stage1_mass),
        diaginertia="0.18 0.15 0.05",
    )
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            stage1_body,
            f"elevator_stage1_{side}",
            "box",
            (0.0, sy * 0.172, 0.0),
            (0.018, 0.010, 0.460),
            rgba=b.rgba["elevator_stage1"],
            body_world_pos=stage1_pos,
            record_solid=False,
            **b.visual_only,
        )
    b.moving_mass += stage1_mass

    # Elevator carriage body (1.0x travel, [0.00, 1.55] m).
    car_pos = (car_x, 0.0, base_z)
    car_body = ET.SubElement(
        b.chassis, "body", name="elevator_carriage", pos=b.nums(*car_pos)
    )
    b.bodies["elevator_carriage"] = car_body
    b._exclude("chassis", "elevator_carriage")
    b._exclude("elevator_stage1", "elevator_carriage")
    ET.SubElement(
        car_body,
        "joint",
        name="elevator_carriage_slide",
        type="slide",
        axis="0 0 1",
        limited="true",
        range=f"0 {b.num(stroke)}",
        armature=b.num(slide_armature),
        damping=b.num(_ELEVATOR_DAMPING_NS_PER_M),
        frictionloss=b.num(_ELEVATOR_FRICTIONLOSS_N),
    )
    ET.SubElement(
        car_body,
        "inertial",
        pos="-0.04 0 0",
        mass=b.num(car_mass),
        diaginertia="0.06 0.05 0.05",
    )
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            car_body,
            f"elevator_carriage_{side}",
            "box",
            (-0.04, sy * 0.152, 0.0),
            (0.040, 0.010, 0.070),
            rgba=b.rgba["elevator_carriage"],
            body_world_pos=car_pos,
        )
        b._add_geom(
            car_body,
            f"elevator_carriage_pivot_{side}",
            "box",
            (0.0, sy * 0.150, 0.0),
            (0.025, 0.008, 0.035),
            rgba=b.rgba["elevator_carriage"],
            body_world_pos=car_pos,
        )
    b.moving_mass += car_mass

    ET.SubElement(
        b.equality,
        "joint",
        name="elevator_stage1_sync",
        joint1="elevator_stage1_slide",
        joint2="elevator_carriage_slide",
        polycoef="0 0.5 0 0 0",
    )
    ET.SubElement(
        b.actuators,
        "motor",
        name=leader_m,
        joint="elevator_carriage_slide",
        gear=b.num(actuator_gear),
    )
    for fol in followers:
        gear = -actuator_gear if fol.get("oppose") else actuator_gear
        ET.SubElement(
            b.actuators,
            "motor",
            name=fol["name"],
            joint="elevator_carriage_slide",
            gear=b.num(gear),
        )

    # Articulated arm / wrist pivot on elevator carriage.
    wr_motor = wr["motor"]
    wr_mass = float(wr["mass_kg"])
    l_coral = float(wr["coral_arm_length_m"])
    l_algae = float(wr["algae_arm_length_m"])
    algae_deg = float(wr["algae_offset_deg"])
    algae_rad = math.radians(algae_deg)
    ax_algae = math.cos(algae_rad)
    az_algae = math.sin(algae_rad)

    wr_body = ET.SubElement(car_body, "body", name="wrist", pos="0 0 0")
    b.bodies["wrist"] = wr_body
    b._exclude("elevator_carriage", "wrist")
    b._exclude("elevator_stage1", "wrist")
    ET.SubElement(
        wr_body,
        "joint",
        name="wrist_hinge",
        type="hinge",
        axis="0 1 0",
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
        pos="-0.14 0 0.14",
        mass=b.num(wr_mass),
        diaginertia="0.06 0.08 0.05",
    )

    # Structural wrist base (x_local in [-0.14, 0.0], >= 0.18 m from coral_hold
    # at -0.32 m so Coral in any orientation clears all wrist solids on eject)
    # plus visual-only end-effector fork cheeks.
    coral_base_l = 0.14
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            wr_body,
            f"wrist_coral_arm_{side}",
            "box",
            (-0.5 * coral_base_l, sy * 0.168, 0.0),
            (0.5 * coral_base_l, 0.008, 0.014),
            rgba=b.rgba["wrist"],
            body_world_pos=car_pos,
        )
        b._add_geom(
            wr_body,
            f"wrist_coral_fork_{side}",
            "box",
            (-0.24, sy * 0.168, 0.0),
            (0.10, 0.006, 0.014),
            rgba=b.rgba["wrist"],
            body_world_pos=car_pos,
            record_solid=False,
            **b.visual_only,
        )
    b._add_geom(
        wr_body,
        "wrist_coral_backplate",
        "box",
        (-0.10, 0.0, 0.0),
        (0.04, 0.154, 0.008),
        rgba=b.rgba["wrist"],
        body_world_pos=car_pos,
    )

    # Algae arm fork rails along phi_algae(0) = +110 deg (length 0.18 m behind
    # algae_hold at L=0.40 m -> >= 0.262 m clear of 0.2064 m Algae sphere).
    algae_strut_l = 0.18
    algae_rot = b.ry(-algae_rad)
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            wr_body,
            f"wrist_algae_arm_{side}",
            "box",
            (0.5 * algae_strut_l * ax_algae, sy * 0.150, 0.5 * algae_strut_l * az_algae),
            (0.5 * algae_strut_l, 0.008, 0.014),
            rot=algae_rot,
            rgba=b.rgba["wrist"],
            body_world_pos=car_pos,
        )
    b.moving_mass += wr_mass
    ET.SubElement(b.actuators, "motor", name=wr_motor, joint="wrist_hinge")

    # Coral & Algae hold / capture / eject sites on wrist body.
    ET.SubElement(
        wr_body,
        "site",
        name="coral_hold",
        type="sphere",
        pos=b.nums(-l_coral, 0.0, 0.0),
        size="0.025",
        rgba="0 1 1 0.5",
        group="4",
    )
    ET.SubElement(
        wr_body,
        "site",
        name="coral_capture",
        type="box",
        pos=b.nums(-l_coral - 0.05, 0.0, 0.0),
        size="0.14 0.22 0.14",
        rgba="0 1 0.5 0.25",
        group="4",
    )
    # Coral eject +X tilts -75 deg from -X_wrist toward +Z_wrist so at
    # CORAL_L1..L4 (wrist ~ 2.15 rad) eject velocity shoots forward & -18 deg.
    coral_eject_angle = math.radians(105.0)
    ET.SubElement(
        wr_body,
        "site",
        name="coral_eject",
        type="sphere",
        pos=b.nums(-l_coral - 0.02, 0.0, 0.0),
        xyaxes=b.nums(
            math.cos(coral_eject_angle), 0.0, math.sin(coral_eject_angle),
            0.0, 1.0, 0.0,
        ),
        size="0.025",
        rgba="1 0.4 0 0.6",
        group="4",
    )

    algae_hold_pos = (l_algae * ax_algae, 0.0, l_algae * az_algae)
    algae_cap_pos = ((l_algae + 0.02) * ax_algae, 0.0, (l_algae + 0.02) * az_algae)
    ET.SubElement(
        wr_body,
        "site",
        name="algae_hold",
        type="sphere",
        pos=b.nums(*algae_hold_pos),
        size="0.03",
        rgba="0 0.9 0.8 0.5",
        group="4",
    )
    ET.SubElement(
        wr_body,
        "site",
        name="algae_capture",
        type="box",
        pos=b.nums(*algae_cap_pos),
        size="0.14 0.18 0.14",
        rgba="0 0.8 0.7 0.25",
        group="4",
    )
    algae_eject_angle = math.radians(algae_deg + 15.0)
    ET.SubElement(
        wr_body,
        "site",
        name="algae_eject",
        type="sphere",
        pos=b.nums(*algae_hold_pos),
        xyaxes=b.nums(
            math.cos(algae_eject_angle), 0.0, math.sin(algae_eject_angle),
            0.0, 1.0, 0.0,
        ),
        size="0.03",
        rgba="1 0.3 0 0.6",
        group="4",
    )

    # Coral & Algae rollers on wrist body.
    r_hl = float(ee["roller_width_m"]) / 2.0
    r_mass = float(ee["roller_mass_kg"])

    coral_m = ee["coral_motor"]
    coral_r = float(ee["coral_roller_radius_m"])
    coral_r_pos = (-l_coral + 0.03, 0.0, 0.055)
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
        body_world_pos=tuple(car_pos[k] + coral_r_pos[k] for k in range(3)),
        mass=b.num(r_mass),
        record_solid=False,
        **b.visual_only,
    )
    b._add_roller_flutes(coral_r_body, "coral_roller", coral_r, r_hl)
    b.moving_mass += r_mass
    ET.SubElement(b.actuators, "motor", name=coral_m, joint="coral_roller_hinge")

    algae_m = ee["algae_motor"]
    algae_r = float(ee["algae_roller_radius_m"])
    algae_r_pos = (0.30 * ax_algae, 0.0, 0.30 * az_algae)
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
        body_world_pos=tuple(car_pos[k] + algae_r_pos[k] for k in range(3)),
        mass=b.num(r_mass),
        record_solid=False,
        **b.visual_only,
    )
    b._add_roller_flutes(algae_r_body, "algae_roller", algae_r, r_hl)
    b.moving_mass += r_mass
    ET.SubElement(b.actuators, "motor", name=algae_m, joint="algae_roller_hinge")


def build_coral_intake_and_funnel(b) -> None:
    ci = b.p["coral_intake"]
    piv_motor = ci["pivot_motor"]
    rol_motor = ci["roller_motor"]
    fun_motor = ci["funnel_motor"]

    px = float(ci["pivot_x_m"])
    pz = float(ci["pivot_z_m"])
    arm_len = float(ci["arm_length_m"])
    stow_rad = math.radians(float(ci["stowed_angle_deg"]))
    arm_mass = float(ci["arm_mass_kg"])
    rol_mass = float(ci["roller_mass_kg"])
    rol_r = float(ci["roller_radius_m"])
    rol_hl = float(ci["roller_width_m"]) / 2.0
    fun_r = float(ci["funnel_roller_radius_m"])
    fun_hl = float(ci["funnel_roller_width_m"]) / 2.0

    # Rear-to-center funnel chute + translucent side walls on chassis.
    b._add_plate(
        b.chassis,
        "funnel_ramp",
        (-0.35, 0.40),
        (-0.16, 0.23),
        0.32,
        rgba=b.rgba["funnel_floor"],
    )
    b._add_plate(
        b.chassis,
        "funnel_floor",
        (-0.16, 0.23),
        (-0.08, 0.23),
        0.32,
        rgba=b.rgba["funnel_floor"],
    )
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            b.chassis,
            f"funnel_side_{side}",
            "box",
            (-0.22, sy * 0.180, 0.33),
            (0.14, 0.005, 0.10),
            rgba=b.rgba["funnel_wall"],
        )

    # Funnel handoff roller underneath funnel_slot_0.
    fun_pos = (-0.18, 0.0, 0.245)
    fun_body = ET.SubElement(
        b.chassis, "body", name="funnel_roller", pos=b.nums(*fun_pos)
    )
    b._exclude("chassis", "funnel_roller")
    ET.SubElement(
        fun_body,
        "joint",
        name="funnel_roller_hinge",
        type="hinge",
        axis="0 1 0",
        armature=b.num(b.armature(b.p["motors"][fun_motor])),
    )
    b._add_geom(
        fun_body,
        "funnel_roller_geom",
        "cylinder",
        (0.0, 0.0, 0.0),
        (fun_r, fun_hl),
        rot=b.rx(math.pi / 2.0),
        rgba=b.rgba["funnel_roller"],
        body_world_pos=fun_pos,
        mass=b.num(rol_mass),
        record_solid=False,
        **b.visual_only,
    )
    b._add_roller_flutes(fun_body, "funnel_roller", fun_r, fun_hl)
    b.moving_mass += rol_mass
    ET.SubElement(b.actuators, "motor", name=fun_motor, joint="funnel_roller_hinge")

    slot_pos = tuple(float(v) for v in ci["funnel_slot_pos_m"])
    handoff_pos = tuple(float(v) for v in ci["funnel_handoff_pos_m"])
    ET.SubElement(
        b.chassis,
        "site",
        name="funnel_slot_0",
        type="sphere",
        pos=b.nums(*slot_pos),
        size=b.num(float(b.p["game_piece"]["coral_radius_m"])),
        rgba="0 1 1 0.25",
        group="4",
    )
    # Handoff release site aims +X/+15 deg straight into coral_capture at HANDOFF.
    ET.SubElement(
        b.chassis,
        "site",
        name="funnel_handoff",
        type="sphere",
        pos=b.nums(*handoff_pos),
        xyaxes="0.965926 0 0.258819 0 1 0",
        size="0.025",
        rgba="0 0.6 1 0.5",
        group="4",
    )

    # Pivoting over-bumper ground Coral intake on rear (-X) chassis.
    piv_pos = (px, 0.0, pz)
    piv_body = ET.SubElement(
        b.chassis, "body", name="intake_pivot", pos=b.nums(*piv_pos)
    )
    b.bodies["intake_pivot"] = piv_body
    b._exclude("chassis", "intake_pivot")
    b._exclude("funnel_roller", "intake_pivot")
    ET.SubElement(
        piv_body,
        "joint",
        name="intake_pivot_hinge",
        type="hinge",
        axis="0 -1 0",
        limited="true",
        range=(
            f"{b.num(float(ci['min_angle_rad']))} "
            f"{b.num(float(ci['max_angle_rad']))}"
        ),
        armature=b.num(b.armature(b.p["motors"][piv_motor])),
        damping=b.num(_INTAKE_PIVOT_DAMPING_NMS_PER_RAD),
    )
    ax, az = math.cos(stow_rad), math.sin(stow_rad)
    tip_local = (arm_len * ax, 0.0, arm_len * az)
    arm_rot = b.ry(-stow_rad)
    ET.SubElement(
        piv_body,
        "inertial",
        pos=b.nums(0.5 * tip_local[0], 0.0, 0.5 * tip_local[2]),
        mass=b.num(arm_mass),
        diaginertia="0.04 0.03 0.04",
    )
    for sy, side in ((1.0, "left"), (-1.0, "right")):
        b._add_geom(
            piv_body,
            f"intake_arm_{side}",
            "box",
            (0.5 * tip_local[0], sy * 0.215, 0.5 * tip_local[2]),
            (0.5 * arm_len, 0.010, 0.012),
            rot=arm_rot,
            rgba=b.rgba["intake_arm"],
            body_world_pos=piv_pos,
        )
    b.moving_mass += arm_mass
    ET.SubElement(b.actuators, "motor", name=piv_motor, joint="intake_pivot_hinge")

    # Intake capture/eject sites on intake_pivot.
    ET.SubElement(
        piv_body,
        "site",
        name="intake_capture",
        type="box",
        pos=b.nums(tip_local[0] + 0.03 * ax, 0.0, tip_local[2] + 0.03 * az),
        size="0.14 0.22 0.14",
        rgba="0 1 0.5 0.25",
        group="4",
    )
    ET.SubElement(
        piv_body,
        "site",
        name="intake_eject",
        type="sphere",
        pos=b.nums(tip_local[0] + 0.05 * ax, 0.0, tip_local[2] + 0.05 * az),
        xyaxes=b.nums(ax, 0.0, az, 0.0, 1.0, 0.0),
        size="0.03",
        rgba="1 0.3 0 0.6",
        group="4",
    )

    # Spinning ground intake roller at the tip of intake_pivot.
    rol_body = ET.SubElement(
        piv_body, "body", name="intake_roller", pos=b.nums(*tip_local)
    )
    b._exclude("chassis", "intake_roller")
    b._exclude("intake_pivot", "intake_roller")
    ET.SubElement(
        rol_body,
        "joint",
        name="intake_roller_hinge",
        type="hinge",
        axis="0 -1 0",
        armature=b.num(b.armature(b.p["motors"][rol_motor])),
    )
    b._add_geom(
        rol_body,
        "intake_roller_geom",
        "cylinder",
        (0.0, 0.0, 0.0),
        (rol_r, rol_hl),
        rot=b.rx(math.pi / 2.0),
        rgba=b.rgba["intake_roller"],
        body_world_pos=tuple(piv_pos[k] + tip_local[k] for k in range(3)),
        mass=b.num(rol_mass),
        record_solid=False,
        **b.visual_only,
    )
    b._add_roller_flutes(rol_body, "intake_roller", rol_r, rol_hl)
    b.moving_mass += rol_mass
    ET.SubElement(b.actuators, "motor", name=rol_motor, joint="intake_roller_hinge")

    # ManipulatorRules piece-prefix filters for heterogeneous Coral + Algae field.
    for manip_name, prefix in (
        ("coral_intake", "coral_"),
        ("coral_roller", "coral_"),
        ("algae_roller", "algae_"),
    ):
        ET.SubElement(
            b.custom,
            "text",
            name=f"manipulator_aux:{manip_name}",
            data=f"piece_prefix={prefix}",
        )
