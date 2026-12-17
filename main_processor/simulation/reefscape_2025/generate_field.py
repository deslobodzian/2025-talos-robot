"""Writes the MuJoCo model (MJCF) of the 2025 FRC field, REEFSCAPE, and the
same field as a glTF binary for viewers.

    generate_field.py --tags <2025-reefscape-welded.json>
                      [--out <reefscape_2025.xml>] [--glb <reefscape_2025.glb>]

Stdlib + @talos//frc/simulation only; the build runs it (BUILD,
`:reefscape_2025_xml`, `:reefscape_2025_glb`). Both outputs come from one
static element list (`field`). REQ-R2, REQ-DEV-38, REQ-DEV-58.

Frame: WPILib Blue-origin NWU. Origin at the Blue alliance wall on the
scoring-table side, +X toward Red, +Y away from scoring table, +Z up, metres.
Every Red element is its Blue element rotated 180 degrees about the field
centre (8.774, 4.026, 0).
"""

import argparse
import math

from frc.simulation import field_glb
from frc.simulation.field_mjcf import (
    DEFAULT_TIMESTEP_S,
    IDENTITY,
    Item,
    apriltag_items,
    box,
    fmt,
    format_compiler,
    format_field_defaults,
    game_piece_geom,
    qaxis,
    qmul,
    rotate_item_180,
    rotate_point_180,
    write_item,
    write_mesh_assets,
    xml_attr,
)

INCH_M = 0.0254

# Field dimensions (2025-reefscape-welded.json & 2025 REEFSCAPE Manual).
FIELD_LENGTH_M = 17.548
FIELD_WIDTH_M = 8.052
CENTRE = (FIELD_LENGTH_M / 2.0, FIELD_WIDTH_M / 2.0, 0.0)
LIGHT_HEIGHT_M = 10.0

# Physics options & contact defaults (MuJoCo 3.17.0 hygiene).
TIMESTEP_S = DEFAULT_TIMESTEP_S
SOLVER_ITERATIONS = 40
CARPET_ROBOT_FRICTION = "1.0 0.005 0.0001"
CARPET_PIECE_FRICTION = "0.7 0.005 0.01"
STRUCTURE_SOLREF = "0.02 1"

# Perimeter guardrails, alliance walls, Coral Stations, and Processors.
GUARDRAIL_HEIGHT_M = 20.0 * INCH_M  # 0.508 m
GUARDRAIL_THICK_M = 0.05
ALLIANCE_WALL_HEIGHT_M = 78.0 * INCH_M  # 1.981 m
ALLIANCE_WALL_LOWER_M = 36.5 * INCH_M  # 0.927 m
ALLIANCE_WALL_THICK_M = 0.05

# Coral Stations (Tag 12 bottom-left, Tag 13 top-left).
STATION_TAG_X_M = 0.851154
STATION_TAG_Y_M = 0.65532
STATION_OPENING_WIDTH_M = 1.93
STATION_WALL_SPAN_M = 2.25
STATION_WALL_THICK_M = 0.05
STATION_LOWER_TOP_M = 0.82
STATION_UPPER_BOT_M = 1.38
STATION_TOP_M = 1.98
STATION_CHUTE_ANGLE_DEG = 55.0
STATION_CHUTE_LEN_M = 0.65
STATION_NORMAL_DEG = 54.0

# Processors (Tag 16 Blue on y = 0, Tag 3 Red on y = FIELD_WIDTH_M).
BLUE_PROCESSOR_X_M = 5.987542
PROCESSOR_OPENING_WIDTH_M = 0.711
PROCESSOR_OPENING_HEIGHT_M = 0.508
PROCESSOR_SILL_M = 0.178
PROCESSOR_TOP_M = PROCESSOR_SILL_M + PROCESSOR_OPENING_HEIGHT_M  # 0.686 m
PROCESSOR_HEADER_TOP_M = 1.55
PROCESSOR_BOX_DEPTH_M = 0.65
PROCESSOR_WALL_THICK_M = 0.05

# Blue Reef (midpoint of Tags 18 & 21 in 2025-reefscape-welded.json).
BLUE_REEF_X_M = 4.489323
BLUE_REEF_Y_M = 4.0259
REEF_FLATS_M = 1.664
REEF_APOTHEM_M = REEF_FLATS_M / 2.0  # 0.832 m
REEF_BASE_THICK_M = 0.05
REEF_L1_LIP_Z_M = 0.457
REEF_L1_FLOOR_Z_M = 0.400
REEF_CORE_APOTHEM_M = 0.475
REEF_CORE_TOP_Z_M = 1.640
REEF_BRANCH_RADIUS_M = 0.0211
REEF_BRANCH_LATERAL_M = 6.5 * INCH_M  # 0.1651 m (13 in pair spacing)
REEF_BRANCH_INNER_R_M = 0.540
REEF_BRANCH_TIP_R_M = 0.761
REEF_BRANCH_SLOPE_DEG = 35.0
REEF_L2_TIP_Z_M = 0.810
REEF_L3_TIP_Z_M = 1.210
REEF_L4_STRUT_TIP_Z_M = 1.630
REEF_L4_TIP_Z_M = 1.829
REEF_FACE_ANGLES_DEG = (180.0, 120.0, 60.0, 0.0, -60.0, -120.0)
REEF_L1_SITE_SIZE = (0.11, 0.38, 0.12)

# Branch catch saddles (hold solid Coral cylinders at rest on L2/L3/L4).
REEF_L23_INNER_CLEAR_LAT_M = 0.156
REEF_L23_SADDLE_HALF_W_M = 0.042
REEF_L4_SADDLE_HALF_W_M = 0.085
REEF_SADDLE_WALL_HALF_T_M = 0.006
REEF_L23_POCKET_R0_M = 0.600
REEF_L23_POCKET_R1_M = 0.790
REEF_L4_POCKET_R0_M = 0.515
REEF_L4_POCKET_R1_M = 0.740

# Reef Algae staging cradles (alternating L2/L3 across the 6 faces).
REEF_ALGAE_R_M = 0.695
REEF_ALGAE_L2_Z_M = 0.935
REEF_ALGAE_L3_Z_M = 1.365
REEF_ALGAE_CRADLE_PITCH_DEG = 20.0
REEF_ALGAE_GUIDE_ROLL_DEG = 12.0
REEF_ALGAE_CRADLE_HALF_THICK_M = 0.008

# Center Barge, Overhead Truss, Net, and Hanging Cages.
BARGE_TRUSS_Z_M = 2.565
BARGE_NET_BOT_Z_M = 1.930
BARGE_NET_TOP_Z_M = 2.550
BARGE_COLUMN_HALF_M = 0.15
BARGE_NET_DEPTH_M = 0.50
BARGE_CAGE_Y_M = (5.050, 6.138, 7.226)

# AprilTag panel sizing (2025 Reefscape 6.5 in square tags).
TAG_PANEL_SIZE_M = 8.125 * INCH_M
TAG_CODE_SIZE_M = 6.5 * INCH_M

# Game pieces: Coral (PVC cylinder) and Algae (teal sphere).
CORAL_RADIUS_M = 0.05715
CORAL_HALF_LENGTH_M = 0.151
CORAL_MASS_KG = 0.65
CORAL_MARK_X_M = 1.219
CORAL_MARK_Y_M = (2.197, 4.026, 5.855)
CORAL_RESERVE_COUNT = 25

ALGAE_RADIUS_M = 0.206375
ALGAE_MASS_KG = 0.60
ALGAE_MARK_X_M = 1.570  # clean separation beside mark Coral on carpet

# Reserve parking row (outside field walls, resting on ground plane).
RESERVE_X0_M = 1.0
RESERVE_Y_M = -2.2
RESERVE_PITCH_M = 0.40
RESERVE_Z_M = CORAL_HALF_LENGTH_M

COLOURS = {
    "carpet": "0.19 0.20 0.22 1",
    "guardrail": "0.24 0.26 0.30 1",
    "poly": "0.65 0.72 0.80 0.35",
    "blue": "0.14 0.36 0.78 1",
    "red": "0.78 0.18 0.18 1",
    "blue_dark": "0.10 0.24 0.52 1",
    "red_dark": "0.52 0.12 0.12 1",
    "branch_blue": "0.28 0.46 0.84 1",
    "branch_red": "0.84 0.26 0.26 1",
    "truss": "0.32 0.35 0.40 1",
    "net_blue": "0.16 0.38 0.76 0.55",
    "net_red": "0.76 0.18 0.18 0.55",
    "coral": "0.94 0.96 0.98 1",
    "algae": "0.08 0.72 0.65 1",
}

RED_COLOUR = {
    COLOURS["blue"]: COLOURS["red"],
    COLOURS["blue_dark"]: COLOURS["red_dark"],
    COLOURS["branch_blue"]: COLOURS["branch_red"],
    COLOURS["net_blue"]: COLOURS["net_red"],
}


def _red(item: Item) -> Item:
    name = item.name
    if name.startswith("blue_"):
        name = "red_" + name[len("blue_") :]
    elif name.startswith("red_"):
        name = "blue_" + name[len("red_") :]
    return rotate_item_180(item, CENTRE, name=name, rgba_map=RED_COLOUR)


def _hex_prism_vertices(apothem_m: float, z0_m: float, z1_m: float):
    r_vert = apothem_m / math.cos(math.pi / 6.0)
    verts = []
    for z in (z0_m, z1_m):
        for k in range(6):
            ang = math.radians(30.0 + 60.0 * k)
            verts.append((r_vert * math.cos(ang), r_vert * math.sin(ang), z))
    return verts


def _coral_station_items(
    prefix: str, cx: float, cy: float, normal_deg: float
) -> list[Item]:
    items: list[Item] = []
    q_face = qaxis((0.0, 0.0, 1.0), normal_deg)
    nx, ny = math.cos(math.radians(normal_deg)), math.sin(math.radians(normal_deg))
    tx, ty = -ny, nx
    half_span = STATION_WALL_SPAN_M / 2.0
    half_thick = STATION_WALL_THICK_M / 2.0

    items.append(Item(
        "geom", f"{prefix}_lower_wall", "box",
        (cx - nx * half_thick, cy - ny * half_thick, STATION_LOWER_TOP_M / 2.0),
        quat=q_face, size=(half_thick, half_span, STATION_LOWER_TOP_M / 2.0),
        rgba=COLOURS["blue_dark"],
    ))
    up_h = STATION_TOP_M - STATION_UPPER_BOT_M
    items.append(Item(
        "geom", f"{prefix}_upper_wall", "box",
        (cx - nx * half_thick, cy - ny * half_thick, STATION_UPPER_BOT_M + up_h / 2.0),
        quat=q_face, size=(half_thick, half_span, up_h / 2.0),
        rgba=COLOURS["poly"],
    ))
    slot_h = STATION_UPPER_BOT_M - STATION_LOWER_TOP_M
    post_w = (STATION_WALL_SPAN_M - STATION_OPENING_WIDTH_M) / 2.0
    for idx, sign in enumerate((-1.0, 1.0)):
        offset = sign * (STATION_OPENING_WIDTH_M / 2.0 + post_w / 2.0)
        items.append(Item(
            "geom", f"{prefix}_post_{idx}", "box",
            (cx - nx * half_thick + tx * offset,
             cy - ny * half_thick + ty * offset,
             STATION_LOWER_TOP_M + slot_h / 2.0),
            quat=q_face, size=(half_thick, post_w / 2.0, slot_h / 2.0),
            rgba=COLOURS["blue"],
        ))
    ramp_thick = 0.03
    ramp_rad = math.radians(STATION_CHUTE_ANGLE_DEG)
    ramp_mid_off = -0.5 * STATION_CHUTE_LEN_M * math.cos(ramp_rad) + 0.04
    ramp_mid_z = STATION_LOWER_TOP_M + 0.5 * STATION_CHUTE_LEN_M * math.sin(ramp_rad)
    q_ramp = qmul(q_face, qaxis((0.0, 1.0, 0.0), STATION_CHUTE_ANGLE_DEG))
    ramp_center_z = ramp_mid_z - ramp_thick / 2.0
    items.append(Item(
        "geom", f"{prefix}_chute_ramp", "box",
        (cx + nx * ramp_mid_off, cy + ny * ramp_mid_off, ramp_center_z),
        quat=q_ramp,
        size=(STATION_CHUTE_LEN_M / 2.0, STATION_OPENING_WIDTH_M / 2.0, ramp_thick / 2.0),
        rgba=COLOURS["truss"],
    ))
    q_release = qaxis((0.0, 0.0, 1.0), normal_deg + 90.0)
    # Place release site 0.10 m up-slope from ramp midpoint and 0.02 m clear above
    # the chute surface normal so Coral slides cleanly down into the field.
    s_up = -0.10
    perp_clear = CORAL_RADIUS_M + ramp_thick / 2.0 + 0.02
    rel_off = ramp_mid_off + s_up * math.cos(ramp_rad) + perp_clear * math.sin(ramp_rad)
    rel_z = ramp_center_z - s_up * math.sin(ramp_rad) + perp_clear * math.cos(ramp_rad)
    items.append(Item(
        "site", prefix, "sphere",
        (cx + nx * rel_off, cy + ny * rel_off, rel_z),
        quat=q_release, size=(0.06,), cls="marker",
    ))
    return items


def _blue_processor_items() -> list[Item]:
    px = BLUE_PROCESSOR_X_M
    ho = PROCESSOR_OPENING_WIDTH_M / 2.0
    wt = PROCESSOR_WALL_THICK_M
    return [
        box("blue_processor_sill", px - ho, px + ho, -wt, 0.0, 0.0,
            PROCESSOR_SILL_M, rgba=COLOURS["blue"]),
        box("blue_processor_header", px - ho - wt, px + ho + wt, -wt, 0.0,
            PROCESSOR_TOP_M, PROCESSOR_HEADER_TOP_M, rgba=COLOURS["blue"]),
        box("blue_processor_side_l", px - ho - wt, px - ho,
            -PROCESSOR_BOX_DEPTH_M, 0.0, 0.0, PROCESSOR_TOP_M,
            rgba=COLOURS["blue_dark"]),
        box("blue_processor_side_r", px + ho, px + ho + wt,
            -PROCESSOR_BOX_DEPTH_M, 0.0, 0.0, PROCESSOR_TOP_M,
            rgba=COLOURS["blue_dark"]),
        box("blue_processor_floor", px - ho - wt, px + ho + wt,
            -PROCESSOR_BOX_DEPTH_M, -wt, 0.0, PROCESSOR_SILL_M,
            rgba=COLOURS["blue_dark"]),
        box("blue_processor_back", px - ho - wt, px + ho + wt,
            -PROCESSOR_BOX_DEPTH_M - wt, -PROCESSOR_BOX_DEPTH_M, 0.0,
            PROCESSOR_TOP_M + 0.10, rgba=COLOURS["blue_dark"]),
        Item(
            "site", "blue_processor_score", "box",
            (px, -0.28, PROCESSOR_SILL_M + PROCESSOR_OPENING_HEIGHT_M / 2.0),
            size=(ho - 0.02, 0.25, PROCESSOR_OPENING_HEIGHT_M / 2.0 - 0.02),
            cls="marker",
        ),
    ]


def _blue_reef_items() -> list[Item]:
    cx, cy = BLUE_REEF_X_M, BLUE_REEF_Y_M
    base_face_w = 2.0 * REEF_APOTHEM_M * math.tan(math.pi / 6.0)
    slope_rad = math.radians(REEF_BRANCH_SLOPE_DEG)
    slope_tan = math.tan(slope_rad)
    dr = REEF_BRANCH_TIP_R_M - REEF_BRANCH_INNER_R_M
    arm_len = dr / math.cos(slope_rad)
    arm_mid_r = 0.5 * (REEF_BRANCH_INNER_R_M + REEF_BRANCH_TIP_R_M)

    items: list[Item] = [
        Item("geom", "blue_reef_core", "mesh", (cx, cy, 0.0),
             mesh="reef_core", rgba=COLOURS["blue_dark"]),
        Item("site", "blue_reef", "sphere", (cx, cy, 0.0),
             size=(0.05,), cls="marker"),
    ]

    for f, angle_deg in enumerate(REEF_FACE_ANGLES_DEG):
        q_face = qaxis((0.0, 0.0, 1.0), angle_deg)
        rad = math.radians(angle_deg)
        nx, ny = math.cos(rad), math.sin(rad)
        tx, ty = -ny, nx

        r_wall = REEF_APOTHEM_M - REEF_BASE_THICK_M / 2.0
        items.append(Item(
            "geom", f"blue_reef_base_f{f}", "box",
            (cx + nx * r_wall, cy + ny * r_wall, REEF_L1_LIP_Z_M / 2.0),
            quat=q_face,
            size=(REEF_BASE_THICK_M / 2.0, base_face_w / 2.0, REEF_L1_LIP_Z_M / 2.0),
            rgba=COLOURS["blue"],
        ))
        shelf_r0 = REEF_CORE_APOTHEM_M
        shelf_r1 = REEF_APOTHEM_M - REEF_BASE_THICK_M
        shelf_mid_r = 0.5 * (shelf_r0 + shelf_r1)
        items.append(Item(
            "geom", f"blue_reef_l1_floor_f{f}", "box",
            (cx + nx * shelf_mid_r, cy + ny * shelf_mid_r, REEF_L1_FLOOR_Z_M / 2.0),
            quat=q_face,
            size=(0.5 * (shelf_r1 - shelf_r0), base_face_w * 0.45, REEF_L1_FLOOR_Z_M / 2.0),
            rgba=COLOURS["blue_dark"],
        ))
        items.append(Item(
            "site", f"blue_reef_l1_f{f}", "box",
            (cx + nx * shelf_mid_r, cy + ny * shelf_mid_r,
             REEF_L1_FLOOR_Z_M + REEF_L1_SITE_SIZE[2]),
            quat=q_face, size=REEF_L1_SITE_SIZE, cls="marker",
        ))

        q_arm = qmul(q_face, qaxis((0.0, 1.0, 0.0), 90.0 - REEF_BRANCH_SLOPE_DEG))
        l23_strut_r0 = REEF_BRANCH_INNER_R_M
        l23_strut_r1 = REEF_L23_POCKET_R0_M - REEF_SADDLE_WALL_HALF_T_M
        l23_strut_dr = l23_strut_r1 - l23_strut_r0
        l23_strut_len = l23_strut_dr / math.cos(slope_rad)
        l23_strut_mid_r = 0.5 * (l23_strut_r0 + l23_strut_r1)
        l23_mid_r = 0.5 * (REEF_L23_POCKET_R0_M + REEF_L23_POCKET_R1_M)
        l23_half_r = 0.5 * (REEF_L23_POCKET_R1_M - REEF_L23_POCKET_R0_M)
        l4_mid_r = 0.5 * (REEF_L4_POCKET_R0_M + REEF_L4_POCKET_R1_M)
        l4_half_r = 0.5 * (REEF_L4_POCKET_R1_M - REEF_L4_POCKET_R0_M)
        for col_tag, lat_sign in (("a", -1.0), ("b", 1.0)):
            # Place L2/L3 pocket outer enough (inner rail >= 0.156 m) so
            # wrist_coral_arm (|lat|<=0.150 m) clears during Algae stripping.
            lat = lat_sign * REEF_BRANCH_LATERAL_M
            l23_lat = lat_sign * (REEF_L23_INNER_CLEAR_LAT_M + REEF_SADDLE_WALL_HALF_T_M * 2.0 + REEF_L23_SADDLE_HALF_W_M)
            px, py = cx + tx * lat, cy + ty * lat
            l23_px, l23_py = cx + tx * l23_lat, cy + ty * l23_lat
            for lvl_name, floor_z in (("l2", 0.700), ("l3", 1.130)):
                strut_mid_z = floor_z - 0.5 * l23_strut_dr * slope_tan
                items.append(Item(
                    "geom", f"blue_reef_{lvl_name}_f{f}_{col_tag}", "cylinder",
                    (px + nx * l23_strut_mid_r, py + ny * l23_strut_mid_r, strut_mid_z),
                    quat=q_arm, size=(REEF_BRANCH_RADIUS_M, l23_strut_len / 2.0),
                    rgba=COLOURS["branch_blue"],
                ))
                items.append(Item(
                    "geom", f"blue_reef_{lvl_name}_floor_f{f}_{col_tag}", "box",
                    (l23_px + nx * l23_mid_r, l23_py + ny * l23_mid_r, floor_z),
                    quat=q_face,
                    size=(l23_half_r, REEF_L23_SADDLE_HALF_W_M, REEF_SADDLE_WALL_HALF_T_M),
                    rgba=COLOURS["branch_blue"],
                ))
                items.append(Item(
                    "geom", f"blue_reef_{lvl_name}_back_f{f}_{col_tag}", "box",
                    (l23_px + nx * (REEF_L23_POCKET_R0_M - REEF_SADDLE_WALL_HALF_T_M),
                     l23_py + ny * (REEF_L23_POCKET_R0_M - REEF_SADDLE_WALL_HALF_T_M),
                     floor_z + 0.045),
                    quat=q_face,
                    size=(REEF_SADDLE_WALL_HALF_T_M, REEF_L23_SADDLE_HALF_W_M, 0.045),
                    rgba=COLOURS["branch_blue"],
                ))
                items.append(Item(
                    "geom", f"blue_reef_{lvl_name}_front_f{f}_{col_tag}", "box",
                    (l23_px + nx * (REEF_L23_POCKET_R1_M + REEF_SADDLE_WALL_HALF_T_M),
                     l23_py + ny * (REEF_L23_POCKET_R1_M + REEF_SADDLE_WALL_HALF_T_M),
                     floor_z + 0.035),
                    quat=q_face,
                    size=(REEF_SADDLE_WALL_HALF_T_M, REEF_L23_SADDLE_HALF_W_M, 0.035),
                    rgba=COLOURS["branch_blue"],
                ))
                for r_tag, r_sign in (("in", -lat_sign), ("out", lat_sign)):
                    rlat = l23_lat + r_sign * (REEF_L23_SADDLE_HALF_W_M + REEF_SADDLE_WALL_HALF_T_M)
                    items.append(Item(
                        "geom", f"blue_reef_{lvl_name}_rail_{r_tag}_f{f}_{col_tag}", "box",
                        (cx + tx * rlat + nx * l23_mid_r,
                         cy + ty * rlat + ny * l23_mid_r, floor_z + 0.035),
                        quat=q_face,
                        size=(l23_half_r, REEF_SADDLE_WALL_HALF_T_M, 0.035),
                        rgba=COLOURS["branch_blue"],
                    ))
                items.append(Item(
                    "site", f"blue_reef_{lvl_name}_f{f}_{col_tag}", "box",
                    (l23_px + nx * l23_mid_r, l23_py + ny * l23_mid_r, floor_z + 0.160),
                    quat=q_face,
                    size=(l23_half_r + 0.025, REEF_L23_SADDLE_HALF_W_M + 0.03, 0.19),
                    cls="marker",
                ))
            l4_mid_z = REEF_L4_STRUT_TIP_Z_M - 0.5 * dr * slope_tan
            items.append(Item(
                "geom", f"blue_reef_l4_strut_f{f}_{col_tag}", "cylinder",
                (px + nx * arm_mid_r, py + ny * arm_mid_r, l4_mid_z),
                quat=q_arm, size=(REEF_BRANCH_RADIUS_M, arm_len / 2.0),
                rgba=COLOURS["branch_blue"],
            ))
            tip_h = REEF_L4_TIP_Z_M - REEF_L4_STRUT_TIP_Z_M
            items.append(Item(
                "geom", f"blue_reef_l4_tip_f{f}_{col_tag}", "cylinder",
                (px + nx * (REEF_L4_POCKET_R1_M + REEF_BRANCH_RADIUS_M),
                 py + ny * (REEF_L4_POCKET_R1_M + REEF_BRANCH_RADIUS_M),
                 REEF_L4_STRUT_TIP_Z_M + tip_h / 2.0),
                quat=IDENTITY, size=(REEF_BRANCH_RADIUS_M, tip_h / 2.0),
                rgba=COLOURS["branch_blue"],
            ))
            l4_floor_z = REEF_L4_STRUT_TIP_Z_M + 0.025
            items.append(Item(
                "geom", f"blue_reef_l4_floor_f{f}_{col_tag}", "box",
                (px + nx * l4_mid_r, py + ny * l4_mid_r, l4_floor_z),
                quat=q_face,
                size=(l4_half_r, REEF_L4_SADDLE_HALF_W_M, REEF_SADDLE_WALL_HALF_T_M),
                rgba=COLOURS["branch_blue"],
            ))
            items.append(Item(
                "geom", f"blue_reef_l4_back_f{f}_{col_tag}", "box",
                (px + nx * (REEF_L4_POCKET_R0_M - REEF_SADDLE_WALL_HALF_T_M),
                 py + ny * (REEF_L4_POCKET_R0_M - REEF_SADDLE_WALL_HALF_T_M),
                 l4_floor_z + 0.220),
                quat=q_face,
                size=(REEF_SADDLE_WALL_HALF_T_M, REEF_L4_SADDLE_HALF_W_M, 0.220),
                rgba=COLOURS["branch_blue"],
            ))
            for r_tag, r_sign in (("in", -lat_sign), ("out", lat_sign)):
                rlat = lat + r_sign * (REEF_L4_SADDLE_HALF_W_M + REEF_SADDLE_WALL_HALF_T_M)
                items.append(Item(
                    "geom", f"blue_reef_l4_rail_{r_tag}_f{f}_{col_tag}", "box",
                    (cx + tx * rlat + nx * l4_mid_r,
                     cy + ty * rlat + ny * l4_mid_r, l4_floor_z + 0.045),
                    quat=q_face,
                    size=(l4_half_r, REEF_SADDLE_WALL_HALF_T_M, 0.045),
                    rgba=COLOURS["branch_blue"],
                ))
            items.append(Item(
                "site", f"blue_reef_l4_f{f}_{col_tag}", "box",
                (px + nx * l4_mid_r, py + ny * l4_mid_r, l4_floor_z + 0.170),
                quat=q_face,
                size=(l4_half_r + 0.025, REEF_L4_SADDLE_HALF_W_M + 0.015, 0.22),
                cls="marker",
            ))

        z_a = REEF_ALGAE_L2_Z_M if (f % 2 == 0) else REEF_ALGAE_L3_Z_M
        r_a = REEF_ALGAE_R_M
        pitch_rad = math.radians(REEF_ALGAE_CRADLE_PITCH_DEG)
        d_contact = ALGAE_RADIUS_M + REEF_ALGAE_CRADLE_HALF_THICK_M
        for pad_tag, pitch_sign in (("rear", 1.0), ("front", -1.0)):
            pn_r = pitch_sign * math.sin(pitch_rad)
            pn_z = math.cos(pitch_rad)
            pr, pz = r_a - d_contact * pn_r, z_a - d_contact * pn_z
            q_pad = qmul(
                q_face, qaxis((0.0, 1.0, 0.0), pitch_sign * REEF_ALGAE_CRADLE_PITCH_DEG)
            )
            items.append(Item(
                "geom", f"blue_reef_algae_cradle_{pad_tag}_f{f}", "box",
                (cx + nx * pr, cy + ny * pr, pz), quat=q_pad,
                size=(0.06, 0.095, REEF_ALGAE_CRADLE_HALF_THICK_M),
                rgba=COLOURS["truss"],
            ))
        side_roll_rad = math.radians(REEF_ALGAE_GUIDE_ROLL_DEG)
        for s_tag, s_sign in (("l", -1.0), ("r", 1.0)):
            sn_lat = -s_sign * math.sin(side_roll_rad)
            sn_z = math.cos(side_roll_rad)
            s_lat, s_z = -d_contact * sn_lat, z_a - d_contact * sn_z
            q_side = qmul(q_face, qaxis((1.0, 0.0, 0.0), s_sign * REEF_ALGAE_GUIDE_ROLL_DEG))
            items.append(Item(
                "geom", f"blue_reef_algae_guide_{s_tag}_f{f}", "box",
                (cx + nx * r_a + tx * s_lat, cy + ny * r_a + ty * s_lat, s_z),
                quat=q_side, size=(0.075, 0.025, REEF_ALGAE_CRADLE_HALF_THICK_M),
                rgba=COLOURS["truss"],
            ))
        items.append(Item(
            "site", f"blue_algae_reef_{f}", "sphere",
            (cx + nx * r_a, cy + ny * r_a, z_a), size=(0.04,), cls="marker",
        ))
    return items


def _center_barge_items() -> list[Item]:
    bx, by = CENTRE[0], CENTRE[1]
    items: list[Item] = [
        box("barge_center_column", bx - BARGE_COLUMN_HALF_M, bx + BARGE_COLUMN_HALF_M,
            by - BARGE_COLUMN_HALF_M, by + BARGE_COLUMN_HALF_M, 0.0, BARGE_TRUSS_Z_M,
            rgba=COLOURS["truss"]),
        box("barge_table_column", bx - BARGE_COLUMN_HALF_M, bx + BARGE_COLUMN_HALF_M,
            0.0, 0.14, 0.0, BARGE_TRUSS_Z_M, rgba=COLOURS["truss"]),
        box("barge_far_column", bx - BARGE_COLUMN_HALF_M, bx + BARGE_COLUMN_HALF_M,
            FIELD_WIDTH_M - 0.14, FIELD_WIDTH_M, 0.0, BARGE_TRUSS_Z_M,
            rgba=COLOURS["truss"]),
        box("barge_overhead_truss", bx - BARGE_COLUMN_HALF_M, bx + BARGE_COLUMN_HALF_M,
            0.0, FIELD_WIDTH_M, BARGE_TRUSS_Z_M - 0.10, BARGE_TRUSS_Z_M + 0.10,
            rgba=COLOURS["truss"]),
    ]
    blue_net: list[Item] = [
        box("blue_barge_net_floor", bx - BARGE_NET_DEPTH_M, bx - 0.02,
            0.25, FIELD_WIDTH_M - 0.25, BARGE_NET_BOT_Z_M - 0.02, BARGE_NET_BOT_Z_M,
            rgba=COLOURS["net_blue"]),
        box("blue_barge_net_back", bx - 0.02, bx, 0.25, FIELD_WIDTH_M - 0.25,
            BARGE_NET_BOT_Z_M, BARGE_NET_TOP_Z_M, rgba=COLOURS["net_blue"]),
        Item(
            "site", "blue_barge_score", "box",
            (bx - BARGE_NET_DEPTH_M / 2.0, by,
             0.5 * (BARGE_NET_BOT_Z_M + BARGE_NET_TOP_Z_M)),
            size=(BARGE_NET_DEPTH_M / 2.0 - 0.01, (FIELD_WIDTH_M - 0.60) / 2.0,
                  0.5 * (BARGE_NET_TOP_Z_M - BARGE_NET_BOT_Z_M)),
            cls="marker",
        ),
    ]
    for idx, cage_y in enumerate(BARGE_CAGE_Y_M):
        frame = box(f"blue_cage_{idx}_frame", bx - 0.12, bx + 0.12,
                    cage_y - 0.20, cage_y + 0.20, 0.90, 1.65,
                    cls="visual", rgba=COLOURS["blue"])
        strap = Item("geom", f"blue_cage_{idx}_strap", "cylinder",
                     (bx, cage_y, 2.05), size=(0.015, 0.41),
                     cls="visual", rgba=COLOURS["truss"])
        items += [frame, strap, _red(frame), _red(strap)]
    items += blue_net + [_red(it) for it in blue_net]
    return items


def _coral_positions() -> list[tuple[float, float, float]]:
    blue_marks = [(CORAL_MARK_X_M, y, CORAL_HALF_LENGTH_M) for y in CORAL_MARK_Y_M]
    red_marks = [rotate_point_180(p, CENTRE) for p in blue_marks]
    reserve = [(RESERVE_X0_M + i * RESERVE_PITCH_M, RESERVE_Y_M, RESERVE_Z_M)
               for i in range(CORAL_RESERVE_COUNT)]
    return blue_marks + red_marks + reserve


def _algae_positions() -> list[tuple[float, float, float]]:
    blue_reef_algae = []
    for f, angle_deg in enumerate(REEF_FACE_ANGLES_DEG):
        rad = math.radians(angle_deg)
        z_a = REEF_ALGAE_L2_Z_M if (f % 2 == 0) else REEF_ALGAE_L3_Z_M
        blue_reef_algae.append((
            BLUE_REEF_X_M + REEF_ALGAE_R_M * math.cos(rad),
            BLUE_REEF_Y_M + REEF_ALGAE_R_M * math.sin(rad),
            z_a,
        ))
    red_reef_algae = [rotate_point_180(p, CENTRE) for p in blue_reef_algae]
    blue_marks = [(ALGAE_MARK_X_M, y, ALGAE_RADIUS_M) for y in CORAL_MARK_Y_M]
    red_marks = [rotate_point_180(p, CENTRE) for p in blue_marks]
    return blue_reef_algae + red_reef_algae + blue_marks + red_marks


def field(tags_path: str):
    """Build `(meshes, items)` for the 2025 REEFSCAPE field."""
    meshes = {
        "reef_core": _hex_prism_vertices(
            REEF_CORE_APOTHEM_M, REEF_L1_FLOOR_Z_M, REEF_CORE_TOP_Z_M
        ),
    }
    carpet = {
        "pos": (CENTRE[0], CENTRE[1], 0.0),
        "size": (CENTRE[0], CENTRE[1], 0.1),
        "cls": None,
        "rgba": COLOURS["carpet"],
    }
    items: list[Item] = [
        Item("geom", "carpet_piece", "plane",
             extra=(f'contype="8" conaffinity="0" condim="6" '
                    f'friction="{CARPET_PIECE_FRICTION}" margin="0" gap="0" '
                    f'solref="{STRUCTURE_SOLREF}"'), **carpet),
        Item("geom", "carpet_robot", "plane",
             extra=(f'contype="16" conaffinity="0" condim="3" '
                    f'friction="{CARPET_ROBOT_FRICTION}" margin="0" gap="0" '
                    f'solref="{STRUCTURE_SOLREF}" group="3"'), **carpet),
    ]
    proc_left = BLUE_PROCESSOR_X_M - PROCESSOR_OPENING_WIDTH_M / 2.0
    proc_right = BLUE_PROCESSOR_X_M + PROCESSOR_OPENING_WIDTH_M / 2.0
    blue: list[Item] = [
        box("blue_alliance_wall_lower", -ALLIANCE_WALL_THICK_M, 0.0, 1.15,
            FIELD_WIDTH_M - 1.15, 0.0, ALLIANCE_WALL_LOWER_M, rgba=COLOURS["blue"]),
        box("blue_alliance_wall_upper", -ALLIANCE_WALL_THICK_M, 0.0, 1.15,
            FIELD_WIDTH_M - 1.15, ALLIANCE_WALL_LOWER_M, ALLIANCE_WALL_HEIGHT_M,
            rgba=COLOURS["poly"]),
        box("blue_guardrail_table_west", 1.58, proc_left, -GUARDRAIL_THICK_M, 0.0,
            0.0, GUARDRAIL_HEIGHT_M, rgba=COLOURS["guardrail"]),
        box("blue_guardrail_table_east", proc_right, FIELD_LENGTH_M - 1.58,
            -GUARDRAIL_THICK_M, 0.0, 0.0, GUARDRAIL_HEIGHT_M,
            rgba=COLOURS["guardrail"]),
    ]
    blue += _coral_station_items(
        "blue_coral_station_0", STATION_TAG_X_M, STATION_TAG_Y_M, STATION_NORMAL_DEG
    )
    blue += _coral_station_items(
        "blue_coral_station_1", STATION_TAG_X_M,
        FIELD_WIDTH_M - STATION_TAG_Y_M, -STATION_NORMAL_DEG,
    )
    blue += _blue_processor_items()
    blue += _blue_reef_items()

    items += blue + [_red(it) for it in blue]
    items += _center_barge_items()
    items.append(Item("site", "field_centre", "sphere",
                      (CENTRE[0], CENTRE[1], 0.0), size=(0.05,), cls="marker"))
    items += apriltag_items(
        tags_path, panel_size_m=TAG_PANEL_SIZE_M, code_size_m=TAG_CODE_SIZE_M
    )
    return meshes, items


def _piece_ranges():
    return (
        ("coral_blue_mark", 0, 3),
        ("coral_red_mark", 3, 3),
        ("coral_reserve", 6, CORAL_RESERVE_COUNT),
        ("algae_blue_reef", 0, 6),
        ("algae_red_reef", 6, 6),
        ("algae_blue_mark", 12, 3),
        ("algae_red_mark", 15, 3),
    )


def build(tags_path: str) -> str:
    """Build the 2025 REEFSCAPE MJCF XML string."""
    meshes, items = field(tags_path)
    corals, algae = _coral_positions(), _algae_positions()
    out = [
        "<!-- Generated by generate_field.py (REQ-R2, REQ-DEV-38); do not edit. -->",
        '<mujoco model="reefscape_2025">',
        format_compiler(angle="degree", autolimits=True),
        (f'  <option timestep="{TIMESTEP_S!r}" integrator="implicitfast" '
         f'cone="elliptic" solver="Newton" iterations="{SOLVER_ITERATIONS}" '
         f'noslip_iterations="0">'),
        '    <flag sleep="disable"/>',
        "  </option>",
        '  <size memory="64M"/>',
        "  <custom>",
    ]
    for group, first, count in _piece_ranges():
        out.append(f"    <numeric {xml_attr('name', f'{group}_first')} {xml_attr('data', first)}/>")
        out.append(f"    <numeric {xml_attr('name', f'{group}_count')} {xml_attr('data', count)}/>")
    out += [
        "  </custom>",
        *format_field_defaults(timestep_s=TIMESTEP_S),
        "  <default>",
        '    <default class="marker">',
        '      <site group="4" rgba="0.2 0.9 0.2 0.3"/>',
        "    </default>",
        "  </default>",
        "  <asset>",
    ]
    write_mesh_assets(out, meshes)
    out += [
        "  </asset>",
        "  <worldbody>",
        f'    <light name="sun" directional="true" pos="{fmt((CENTRE[0], CENTRE[1], LIGHT_HEIGHT_M))}" dir="0 0 -1"/>',
    ]
    for item in items:
        write_item(out, item)
    for i, pos in enumerate(corals):
        geom_item = game_piece_geom(
            f"coral_{i:02d}_geom", "cylinder",
            (CORAL_RADIUS_M, CORAL_HALF_LENGTH_M),
            mass_kg=CORAL_MASS_KG, rgba=COLOURS["coral"], timestep_s=TIMESTEP_S,
        )
        out.append(f"    <body {xml_attr('name', f'coral_{i:02d}')} {xml_attr('pos', fmt(pos))}>")
        out.append(f"      <freejoint {xml_attr('name', f'coral_{i:02d}_joint')}/>")
        write_item(out, geom_item)
        out.append("    </body>")
    for i, pos in enumerate(algae):
        geom_item = game_piece_geom(
            f"algae_{i:02d}_geom", "sphere", (ALGAE_RADIUS_M,),
            mass_kg=ALGAE_MASS_KG, rgba=COLOURS["algae"], timestep_s=TIMESTEP_S,
        )
        out.append(f"    <body {xml_attr('name', f'algae_{i:02d}')} {xml_attr('pos', fmt(pos))}>")
        out.append(f"      <freejoint {xml_attr('name', f'algae_{i:02d}_joint')}/>")
        write_item(out, geom_item)
        out.append("    </body>")
    out += ["  </worldbody>", "</mujoco>", ""]
    return "\n".join(out)


def build_glb(tags_path: str) -> bytes:
    """Build the deterministic self-contained glTF 2.0 binary of the field."""
    meshes, items = field(tags_path)
    return field_glb.build_field_glb(
        meshes, items, scene_name="reefscape_2025", generator="generate_field.py"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--tags", required=True, help="WPILib 2025-reefscape-welded.json")
    parser.add_argument("--out", help="MJCF XML output path")
    parser.add_argument("--glb", help="glTF binary output path")
    args = parser.parse_args()
    if args.out:
        with open(args.out, "w", encoding="utf-8") as handle:
            handle.write(build(args.tags))
    if args.glb:
        with open(args.glb, "wb") as handle:
            handle.write(build_glb(args.tags))


if __name__ == "__main__":
    main()
