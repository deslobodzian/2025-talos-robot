"""Writes the MuJoCo model (MJCF) of the 2025 FRC field, REEFSCAPE, and the
same field as a glTF binary for viewers.

    generate_field.py --tags <2025-reefscape-welded.json>
                      [--out <reefscape_2025.xml>] [--glb <reefscape_2025.glb>]

Stdlib + @talos//frc/simulation only; the build runs it (BUILD,
`:reefscape_2025_xml`, `:reefscape_2025_glb`). Both outputs come from one
static element list (`field`). Dimensions match the official FIRST FE-2025
Welded Field CAD (`Field3d_2025FRCFieldWeldedV3`). REQ-R2, REQ-DEV-38,
REQ-DEV-58.

Frame of the outputs: talOS's field frame (REQ-CONTRACT-03), origin at the field
centre, +X toward the Blue alliance wall, +Z up, metres. The dimensions below are
drawn in the frame of the official drawings and of the 2025 tag file, origin at
the Blue wall's scoring-table corner with +X toward Red; `_to_field_frame` turns
every finished item by the half turn between the two. Every Red element is its
Blue element rotated 180 degrees about the field centre (8.7741125, 4.0259, 0).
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
    format_item,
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

# Official FE-2025 Welded Field dimensions (690.875 in x 317.0 in).
FIELD_LENGTH_M = 690.875 * INCH_M  # 17.548225 m
FIELD_WIDTH_M = 317.0 * INCH_M  # 8.0518 m
CENTRE = (FIELD_LENGTH_M / 2.0, FIELD_WIDTH_M / 2.0, 0.0)
# A half turn about this point takes the corner-origin frame to the field frame.
_FRAME_PIVOT = (CENTRE[0] / 2.0, CENTRE[1] / 2.0, 0.0)
FIELD_CENTRE_SITE_HALF_HEIGHT_M = 0.01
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
GUARDRAIL_CORNER_X_M = 1.666
ALLIANCE_WALL_HEIGHT_M = 78.0 * INCH_M  # 1.9812 m
ALLIANCE_WALL_LOWER_M = 36.5 * INCH_M  # 0.9271 m
ALLIANCE_WALL_THICK_M = 0.05
ALLIANCE_WALL_CORNER_Y_M = 1.228

# Coral Stations (GE-25000; Tag 12 bottom-left, Tag 13 top-left).
STATION_TAG_X_M = 0.851154
STATION_TAG_Y_M = 0.65532
STATION_OPENING_WIDTH_M = 1.93
STATION_WALL_SPAN_M = 2.25
STATION_WALL_THICK_M = 0.05
STATION_LOWER_TOP_M = 0.920
STATION_UPPER_BOT_M = 1.380
STATION_TOP_M = ALLIANCE_WALL_HEIGHT_M
STATION_CHUTE_ANGLE_DEG = 35.0
STATION_CHUTE_EXIT_Z_M = 0.941
STATION_CHUTE_EXIT_N_M = 0.010
STATION_CHUTE_LEN_M = 0.520
STATION_CHUTE_THICK_M = 0.025
STATION_CHUTE_FRICTION = 0.25  # PVC on smooth plastic, an estimate: Coral slides
STATION_RELEASE_UP_SLOPE_M = -0.060
STATION_RELEASE_CLEARANCE_M = 0.025
STATION_SITE_RADIUS_M = 0.06
STATION_NORMAL_DEG = 54.0

# Processors (GE-25100; Tag 16 Blue on y = 0, Tag 3 Red on y = FIELD_WIDTH_M).
BLUE_PROCESSOR_X_M = 5.987542
PROCESSOR_OPENING_WIDTH_M = 28.0 * INCH_M  # 0.7112 m
PROCESSOR_SILL_M = 2.0 * INCH_M  # 0.0508 m
PROCESSOR_OPENING_HEIGHT_M = 25.0 * INCH_M  # 0.6350 m
PROCESSOR_TOP_M = PROCESSOR_SILL_M + PROCESSOR_OPENING_HEIGHT_M  # 0.6858 m
PROCESSOR_HEADER_TOP_M = 1.443
PROCESSOR_BOX_DEPTH_M = 0.550
PROCESSOR_WALL_THICK_M = 0.050
PROCESSOR_BACK_EXTRA_HEIGHT_M = 0.10
PROCESSOR_SITE_INSET_M = 0.020
PROCESSOR_SITE_Y_NEAR_M = -0.050

# Blue Reef (GE-25300; midpoint of Tags 18 & 21 in 2025-reefscape-welded.json).
BLUE_REEF_X_M = 4.489323
BLUE_REEF_Y_M = 4.0259
REEF_APOTHEM_M = 0.8315
REEF_SKIRT_INNER_R_M = 0.8190
REEF_SKIRT_BOT_Z_M = 0.003
REEF_SKIRT_TOP_Z_M = 18.0 * INCH_M  # 0.4572 m
REEF_TRIM_THICK_M = 0.004
REEF_TRIM_BOT_TOP_Z_M = 0.073
REEF_TRIM_UPPER_BOT_Z_M = 0.440
REEF_INNER_PLATFORM_APOTHEM_M = 0.576
REEF_INNER_PLATFORM_TOP_Z_M = 0.518

# Sloped L1 trough (GE-25313) & radial face dividers (GE-25312).
REEF_L1_INNER_R_M = 0.584
REEF_L1_OUTER_R_M = 0.816
REEF_L1_INNER_Z_M = 0.464
REEF_L1_OUTER_Z_M = 0.408
REEF_L1_FLOOR_THICK_M = 0.012
REEF_L1_FLOOR_HALF_W_M = 0.450
REEF_L1_DIVIDER_THICK_M = 0.008
REEF_L1_DIVIDER_INSET_M = 0.010
REEF_L1_DIVIDER_BOT_Z_M = 0.415
REEF_L1_DIVIDER_TOP_Z_M = 0.512
REEF_MARKER_SITE_RADIUS_M = 0.05
REEF_ALGAE_SITE_RADIUS_M = 0.04
CARPET_PLANE_Z_M = 0.1
REEF_L1_SITE_R0_M = 0.580
REEF_L1_SITE_R1_M = 0.820
REEF_L1_SITE_Z0_M = 0.410
REEF_L1_SITE_Z1_M = 0.600
REEF_L1_SITE_HALF_W_M = 0.360

# Official 12 Purple Schedule-40 steel pipe trees (GE-25301, 1.66 in OD).
REEF_PIPE_RADIUS_M = 0.0211
REEF_BRANCH_LATERAL_M = 0.1643
REEF_TRUNK_R_M = 0.5268
REEF_TRUNK_BOT_Z_M = 0.019
REEF_TRUNK_TOP_Z_M = 1.400
REEF_BRANCH_SLOPE_DEG = 35.0
REEF_L2_START_Z_M = 0.6161  # upper tip edge 0.809 m (31.875 in), tangent to L2 Algae
REEF_L3_START_Z_M = 1.0200  # upper tip edge 1.213 m (47.625 in), tangent to L3 Algae
REEF_L23_TIP_R_M = 0.7780
# Smooth PVC. MuJoCo takes the larger friction of a pair, so the structure's own 1.0
# would stand in for each piece's: an Algae pressed in then wedged between the pipes.
REEF_PIPE_FRICTION = 0.4
REEF_L4_ELBOW_R_M = 0.7808
REEF_L4_ELBOW_Z_M = 1.600
REEF_L4_TIP_Z_M = 72.0 * INCH_M  # 1.8288 m
REEF_FACE_ANGLES_DEG = (180.0, 120.0, 60.0, 0.0, -60.0, -120.0)

# Coaxial cylinder scoring sites for L2, L3, and L4 pipes.
REEF_PIPE_SITE_RADIUS_M = 0.095
REEF_PIPE_SITE_HALF_LEN_M = 0.160
REEF_L23_SITE_R0_M = 0.540
REEF_L23_SITE_R1_M = 0.790
REEF_L4_SITE_MID_Z_M = 1.720

# Reef Algae staging directly between the two purple pipes (NO fake trays).
# Face 0 (180 deg, Tag 18) = L3, Face 1 (120 deg, Tag 19) = L2, alternating.
REEF_ALGAE_R_M = 0.6795
REEF_ALGAE_L2_Z_M = 0.9094
REEF_ALGAE_L3_Z_M = 1.3133

# Official Center Barge (GE-25200), alliance-split Nets (GE-25228), and Cages.
BARGE_TRUSS_HALF_X_M = 0.1524  # 12 in truss width (x in [8.622, 8.927])
BARGE_TRUSS_BOT_Z_M = 1.5763
BARGE_TRUSS_TOP_Z_M = 1.8811
BARGE_TRUSS_RAIL_THICK_M = 0.044
BARGE_CENTER_COL_HALF_Y_M = 0.1524  # y in [3.873, 4.178]
BARGE_SIDE_COL_DEPTH_M = 0.305
BARGE_NET_HALF_X_M = 0.5035  # x in [8.271, 9.278]
BARGE_NET_BLUE_Y0_M = 4.191
BARGE_NET_BLUE_Y1_M = 7.849
BARGE_NET_FLOOR_BOT_Z_M = 1.885
BARGE_NET_BOT_Z_M = 1.908
BARGE_NET_TOP_Z_M = 2.209
BARGE_NET_RIM_TOP_Z_M = 2.239
BARGE_NET_WALL_THICK_M = 0.020
BARGE_NET_DIVIDER_TOP_Z_M = 2.567
BARGE_SCORE_HALF_X_M = 0.495  # x in [8.279, 9.269]
BARGE_SCORE_BLUE_Y0_M = 4.200
BARGE_SCORE_BLUE_Y1_M = 7.840
BARGE_SCORE_Z0_M = 1.920
BARGE_SCORE_Z1_M = 2.450

# 6 Hanging Cages (GE-25231; Blue y = Deep, Shallow, Deep; Red rotated 180 deg).
BARGE_CAGE_HALF_X_M = 0.093
BARGE_CAGE_HALF_Y_M = 0.093
BARGE_CAGE_BAR_THICK_M = 0.022
BARGE_CAGE_STRAP_TOP_Z_M = 1.660
BARGE_CAGE_STRAP_RADIUS_M = 0.014
BARGE_BLUE_CAGES = (
    # (y_center_m, z_bot_m, z_top_m) — Deep, Shallow, Deep
    (5.0782, 0.080, 0.690),
    (6.1688, 0.765, 1.370),
    (7.2594, 0.080, 0.690),
)

# AprilTag panel sizing (2025 Reefscape 6.5 in square tags).
TAG_PANEL_SIZE_M = 8.125 * INCH_M
TAG_CODE_SIZE_M = 6.5 * INCH_M

# Game pieces: hollow PVC Coral (GE-25500) and spherical Algae (GE-25501).
CORAL_OUTER_RADIUS_M = 2.25 * INCH_M  # 0.05715 m (4.50 in OD)
CORAL_INNER_RADIUS_M = 0.05077  # 4.00 in nominal Schedule-40 PVC ID
CORAL_HALF_LENGTH_M = 0.5 * 11.875 * INCH_M  # 0.1508125 m (11.875 in length)
CORAL_MASS_KG = 0.65
CORAL_WALL_STAVE_COUNT = 12
CORAL_WALL_MID_RADIUS_M = 0.5 * (CORAL_OUTER_RADIUS_M + CORAL_INNER_RADIUS_M)
CORAL_WALL_RADIAL_HALF_T_M = 0.5 * (CORAL_OUTER_RADIUS_M - CORAL_INNER_RADIUS_M)
CORAL_WALL_TANG_HALF_W_M = 0.0138
CORAL_WALL_MASS_KG = CORAL_MASS_KG / CORAL_WALL_STAVE_COUNT
CORAL_VISUAL_GROUP = 2
CORAL_COLLISION_GROUP = 3
CORAL_WALL_CONTYPE = 2
# Canonical talOS piece affinity: 1 (structure) | 2 (piece) | 4 (robot) | 8 (carpet_piece).
CORAL_WALL_CONAFFINITY = 15
CORAL_WALL_CONDIM = 3
CORAL_WALL_SLIDING_FRICTION = 0.40
CORAL_WALL_TORSIONAL_FRICTION_M = 0.005
CORAL_WALL_ROLLING_FRICTION_M = 0.0001
CORAL_WALL_SOLREF = (0.006, 1.0)
CORAL_WALL_SOLIMP = "0.95 0.99 0.001"
# Contact bits of the massless solid shape inside each piece that only a robot's
# claw touches (configuration/mujoco/claw_2025.py): one smooth cylinder or
# sphere to grip, while the hollow Coral still takes a Reef branch.
CORAL_GRIP_CONTYPE = 32
ALGAE_GRIP_CONTYPE = 64
# Friction stiffer than normal force, so a gripped piece does not creep out.
IMPRATIO = 10

CORAL_MARK_X_M = 48.0 * INCH_M  # 1.2192 m
CORAL_MARK_SPACING_Y_M = 72.0 * INCH_M  # 1.8288 m
CORAL_MARK_Y_M = (
    CENTRE[1] - CORAL_MARK_SPACING_Y_M,  # 2.1971 m
    CENTRE[1],  # 4.0259 m
    CENTRE[1] + CORAL_MARK_SPACING_Y_M,  # 5.8547 m
)
CORAL_RESERVE_COUNT = 25

ALGAE_RADIUS_M = 8.0 * INCH_M  # 0.2032 m (16.0 in OD, model_1.glb)
ALGAE_MASS_KG = 0.60
# Mark Algae rests directly in the open top rim of the upright hollow Coral.
ALGAE_MARK_Z_M = 2.0 * CORAL_HALF_LENGTH_M + math.sqrt(
    ALGAE_RADIUS_M**2 - CORAL_INNER_RADIUS_M**2
)  # 0.498380 m

# Reserve parking row (outside field walls, resting on ground plane).
RESERVE_X0_M = 1.0
RESERVE_Y_M = -2.2
RESERVE_PITCH_M = 0.40
RESERVE_Z_M = CORAL_HALF_LENGTH_M

COLOURS = {
    "carpet": "0.19 0.20 0.22 1",
    "guardrail": "0.24 0.26 0.30 1",
    "poly": "0.65 0.72 0.80 0.35",
    "reef_skirt": "0.16 0.18 0.21 1",
    "reef_deck": "0.13 0.15 0.18 1",
    "reef_pipe": "0.78 0.14 0.90 1",
    "blue": "0.14 0.36 0.78 1",
    "red": "0.78 0.18 0.18 1",
    "blue_dark": "0.10 0.24 0.52 1",
    "red_dark": "0.52 0.12 0.12 1",
    "truss": "0.32 0.35 0.40 1",
    "net_blue": "0.16 0.38 0.76 0.55",
    "net_red": "0.76 0.18 0.18 0.55",
    "coral": "0.94 0.96 0.98 1",
    "algae": "0.08 0.72 0.65 1",
}

RED_COLOUR = {
    COLOURS["blue"]: COLOURS["red"],
    COLOURS["blue_dark"]: COLOURS["red_dark"],
    COLOURS["net_blue"]: COLOURS["net_red"],
}


def _red(item: Item) -> Item:
    name = item.name
    if name.startswith("blue_"):
        name = "red_" + name[len("blue_") :]
    elif name.startswith("red_"):
        name = "blue_" + name[len("red_") :]
    return rotate_item_180(item, CENTRE, name=name, rgba_map=RED_COLOUR)


def _to_field_frame(point):
    """Corner-origin drawing point to field frame: (L/2 - x, W/2 - y, z)."""
    return rotate_point_180(point, _FRAME_PIVOT)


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
    nx = math.cos(math.radians(normal_deg))
    ny = math.sin(math.radians(normal_deg))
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

    # Official GE-25014 chute: exits at z = 0.941 m sloping 35 deg down into field.
    ramp_rad = math.radians(STATION_CHUTE_ANGLE_DEG)
    ramp_half_len = STATION_CHUTE_LEN_M / 2.0
    ramp_half_t = STATION_CHUTE_THICK_M / 2.0
    top_mid_n = STATION_CHUTE_EXIT_N_M - ramp_half_len * math.cos(ramp_rad)
    top_mid_z = STATION_CHUTE_EXIT_Z_M + ramp_half_len * math.sin(ramp_rad)
    ramp_n = top_mid_n - ramp_half_t * math.sin(ramp_rad)
    ramp_z = top_mid_z - ramp_half_t * math.cos(ramp_rad)
    q_ramp = qmul(q_face, qaxis((0.0, 1.0, 0.0), STATION_CHUTE_ANGLE_DEG))
    items.append(Item(
        "geom", f"{prefix}_chute_ramp", "box",
        (cx + nx * ramp_n, cy + ny * ramp_n, ramp_z),
        quat=q_ramp,
        size=(ramp_half_len, STATION_OPENING_WIDTH_M / 2.0, ramp_half_t),
        rgba=COLOURS["truss"], friction=STATION_CHUTE_FRICTION,
        extra='priority="1"',
    ))

    perp_clear = CORAL_OUTER_RADIUS_M + STATION_RELEASE_CLEARANCE_M
    rel_n = (
        top_mid_n
        + STATION_RELEASE_UP_SLOPE_M * math.cos(ramp_rad)
        + perp_clear * math.sin(ramp_rad)
    )
    rel_z = (
        top_mid_z
        - STATION_RELEASE_UP_SLOPE_M * math.sin(ramp_rad)
        + perp_clear * math.cos(ramp_rad)
    )
    items.append(Item(
        "site", prefix, "sphere",
        (cx + nx * rel_n, cy + ny * rel_n, rel_z),
        quat=q_ramp,  # local +x points down the chute: Coral comes endwise
        size=(STATION_SITE_RADIUS_M,), cls="marker",
    ))
    return items


def _blue_processor_items() -> list[Item]:
    px = BLUE_PROCESSOR_X_M
    ho = PROCESSOR_OPENING_WIDTH_M / 2.0
    wt = PROCESSOR_WALL_THICK_M
    bay_y0 = -PROCESSOR_BOX_DEPTH_M
    site_y_mid = 0.5 * (bay_y0 + PROCESSOR_SITE_Y_NEAR_M)
    site_half_y = 0.5 * (PROCESSOR_SITE_Y_NEAR_M - bay_y0)
    return [
        box("blue_processor_sill", px - ho, px + ho, -wt, 0.0, 0.0,
            PROCESSOR_SILL_M, rgba=COLOURS["blue"]),
        box("blue_processor_header", px - ho - wt, px + ho + wt, -wt, 0.0,
            PROCESSOR_TOP_M, PROCESSOR_HEADER_TOP_M, rgba=COLOURS["blue"]),
        box("blue_processor_side_l", px - ho - wt, px - ho,
            bay_y0, 0.0, 0.0, PROCESSOR_TOP_M, rgba=COLOURS["blue_dark"]),
        box("blue_processor_side_r", px + ho, px + ho + wt,
            bay_y0, 0.0, 0.0, PROCESSOR_TOP_M, rgba=COLOURS["blue_dark"]),
        box("blue_processor_floor", px - ho - wt, px + ho + wt,
            bay_y0, -wt, 0.0, PROCESSOR_SILL_M, rgba=COLOURS["blue_dark"]),
        box("blue_processor_back", px - ho - wt, px + ho + wt,
            bay_y0 - wt, bay_y0, 0.0,
            PROCESSOR_TOP_M + PROCESSOR_BACK_EXTRA_HEIGHT_M,
            rgba=COLOURS["blue_dark"]),
        Item(
            "site", "blue_processor_score", "box",
            (px, site_y_mid, PROCESSOR_SILL_M + PROCESSOR_OPENING_HEIGHT_M / 2.0),
            size=(
                ho - PROCESSOR_SITE_INSET_M,
                site_half_y,
                PROCESSOR_OPENING_HEIGHT_M / 2.0 - PROCESSOR_SITE_INSET_M,
            ),
            cls="marker",
        ),
    ]


def _blue_reef_items() -> list[Item]:
    cx, cy = BLUE_REEF_X_M, BLUE_REEF_Y_M
    base_face_w = 2.0 * REEF_APOTHEM_M * math.tan(math.pi / 6.0)
    skirt_half_t = 0.5 * (REEF_APOTHEM_M - REEF_SKIRT_INNER_R_M)
    skirt_mid_r = 0.5 * (REEF_APOTHEM_M + REEF_SKIRT_INNER_R_M)
    skirt_h = REEF_SKIRT_TOP_Z_M - REEF_SKIRT_BOT_Z_M
    skirt_mid_z = 0.5 * (REEF_SKIRT_BOT_Z_M + REEF_SKIRT_TOP_Z_M)
    trim_mid_r = REEF_APOTHEM_M + REEF_TRIM_THICK_M / 2.0

    # L1 trough sloped floor geometry (sloping down outward from inner to outer).
    l1_dr = REEF_L1_OUTER_R_M - REEF_L1_INNER_R_M
    l1_dz = REEF_L1_INNER_Z_M - REEF_L1_OUTER_Z_M
    l1_slope_rad = math.atan2(l1_dz, l1_dr)
    l1_slope_deg = math.degrees(l1_slope_rad)
    l1_half_len = 0.5 * math.hypot(l1_dr, l1_dz)
    l1_half_t = REEF_L1_FLOOR_THICK_M / 2.0
    l1_mid_r = 0.5 * (REEF_L1_INNER_R_M + REEF_L1_OUTER_R_M) - l1_half_t * math.sin(l1_slope_rad)
    l1_mid_z = 0.5 * (REEF_L1_INNER_Z_M + REEF_L1_OUTER_Z_M) - l1_half_t * math.cos(l1_slope_rad)
    l1_site_mid_r = 0.5 * (REEF_L1_SITE_R0_M + REEF_L1_SITE_R1_M)
    l1_site_half_r = 0.5 * (REEF_L1_SITE_R1_M - REEF_L1_SITE_R0_M)
    l1_site_mid_z = 0.5 * (REEF_L1_SITE_Z0_M + REEF_L1_SITE_Z1_M)
    l1_site_half_z = 0.5 * (REEF_L1_SITE_Z1_M - REEF_L1_SITE_Z0_M)

    # Purple pipe tree geometry (GE-25301).
    trunk_mid_z = 0.5 * (REEF_TRUNK_BOT_Z_M + REEF_TRUNK_TOP_Z_M)
    trunk_half_h = 0.5 * (REEF_TRUNK_TOP_Z_M - REEF_TRUNK_BOT_Z_M)
    slope_rad = math.radians(REEF_BRANCH_SLOPE_DEG)
    slope_tan = math.tan(slope_rad)
    l23_dr = REEF_L23_TIP_R_M - REEF_TRUNK_R_M
    l23_half_len = 0.5 * (l23_dr / math.cos(slope_rad))
    l23_mid_r = 0.5 * (REEF_TRUNK_R_M + REEF_L23_TIP_R_M)
    l23_site_mid_r = 0.5 * (REEF_L23_SITE_R0_M + REEF_L23_SITE_R1_M)

    l4_dr = REEF_L4_ELBOW_R_M - REEF_TRUNK_R_M
    l4_dz = REEF_L4_ELBOW_Z_M - REEF_TRUNK_TOP_Z_M
    l4_strut_half_len = 0.5 * math.hypot(l4_dr, l4_dz)
    l4_strut_mid_r = 0.5 * (REEF_TRUNK_R_M + REEF_L4_ELBOW_R_M)
    l4_strut_mid_z = 0.5 * (REEF_TRUNK_TOP_Z_M + REEF_L4_ELBOW_Z_M)
    l4_strut_tilt_deg = 90.0 - math.degrees(math.atan2(l4_dz, l4_dr))
    l4_tip_half_h = 0.5 * (REEF_L4_TIP_Z_M - REEF_L4_ELBOW_Z_M)
    l4_tip_mid_z = 0.5 * (REEF_L4_ELBOW_Z_M + REEF_L4_TIP_Z_M)

    # Low inner hex platform only (z <= 0.518 m); open pipework above.
    items: list[Item] = [
        Item("geom", "blue_reef_core", "mesh", (cx, cy, 0.0),
             mesh="reef_core", rgba=COLOURS["reef_deck"]),
        Item("site", "blue_reef", "sphere", (cx, cy, 0.0),
             size=(REEF_MARKER_SITE_RADIUS_M,), cls="marker"),
    ]

    # Radial L1 corner divider fins between adjacent faces (GE-25312).
    div_r0 = REEF_INNER_PLATFORM_APOTHEM_M / math.cos(math.pi / 6.0)
    div_r1 = REEF_SKIRT_INNER_R_M / math.cos(math.pi / 6.0) - REEF_L1_DIVIDER_INSET_M
    div_mid_r = 0.5 * (div_r0 + div_r1)
    div_half_len = 0.5 * (div_r1 - div_r0)
    div_mid_z = 0.5 * (REEF_L1_DIVIDER_BOT_Z_M + REEF_L1_DIVIDER_TOP_Z_M)
    div_half_h = 0.5 * (REEF_L1_DIVIDER_TOP_Z_M - REEF_L1_DIVIDER_BOT_Z_M)
    for k in range(6):
        corner_deg = 30.0 + 60.0 * k
        corner_rad = math.radians(corner_deg)
        items.append(Item(
            "geom", f"blue_reef_l1_divider_{k}", "box",
            (cx + div_mid_r * math.cos(corner_rad),
             cy + div_mid_r * math.sin(corner_rad), div_mid_z),
            quat=qaxis((0.0, 0.0, 1.0), corner_deg),
            size=(div_half_len, REEF_L1_DIVIDER_THICK_M / 2.0, div_half_h),
            rgba=COLOURS["reef_skirt"],
        ))

    for f, angle_deg in enumerate(REEF_FACE_ANGLES_DEG):
        q_face = qaxis((0.0, 0.0, 1.0), angle_deg)
        rad = math.radians(angle_deg)
        nx, ny = math.cos(rad), math.sin(rad)
        tx, ty = -ny, nx

        # Outer hex skirt wall (GE-25302) + alliance lower/upper visual trim accents.
        items.append(Item(
            "geom", f"blue_reef_base_f{f}", "box",
            (cx + nx * skirt_mid_r, cy + ny * skirt_mid_r, skirt_mid_z),
            quat=q_face,
            size=(skirt_half_t, base_face_w / 2.0, skirt_h / 2.0),
            rgba=COLOURS["reef_skirt"],
        ))
        trim_bot_h = REEF_TRIM_BOT_TOP_Z_M - REEF_SKIRT_BOT_Z_M
        items.append(Item(
            "geom", f"blue_reef_trim_bot_f{f}", "box",
            (cx + nx * trim_mid_r, cy + ny * trim_mid_r,
             REEF_SKIRT_BOT_Z_M + trim_bot_h / 2.0),
            quat=q_face,
            size=(REEF_TRIM_THICK_M / 2.0, base_face_w / 2.0, trim_bot_h / 2.0),
            cls="visual", rgba=COLOURS["blue"],
        ))
        trim_top_h = REEF_SKIRT_TOP_Z_M - REEF_TRIM_UPPER_BOT_Z_M
        items.append(Item(
            "geom", f"blue_reef_trim_top_f{f}", "box",
            (cx + nx * trim_mid_r, cy + ny * trim_mid_r,
             REEF_TRIM_UPPER_BOT_Z_M + trim_top_h / 2.0),
            quat=q_face,
            size=(REEF_TRIM_THICK_M / 2.0, base_face_w / 2.0, trim_top_h / 2.0),
            cls="visual", rgba=COLOURS["blue"],
        ))

        # Sloped L1 trough floor (GE-25313) & scoring box site.
        q_l1 = qmul(q_face, qaxis((0.0, 1.0, 0.0), l1_slope_deg))
        items.append(Item(
            "geom", f"blue_reef_l1_floor_f{f}", "box",
            (cx + nx * l1_mid_r, cy + ny * l1_mid_r, l1_mid_z),
            quat=q_l1,
            size=(l1_half_len, REEF_L1_FLOOR_HALF_W_M, l1_half_t),
            rgba=COLOURS["reef_deck"],
        ))
        items.append(Item(
            "site", f"blue_reef_l1_f{f}", "box",
            (cx + nx * l1_site_mid_r, cy + ny * l1_site_mid_r, l1_site_mid_z),
            quat=q_face,
            size=(l1_site_half_r, REEF_L1_SITE_HALF_W_M, l1_site_half_z),
            cls="marker",
        ))

        # Two official purple Schedule-40 pipe trees (GE-25301) per face.
        q_arm = qmul(q_face, qaxis((0.0, 1.0, 0.0), 90.0 - REEF_BRANCH_SLOPE_DEG))
        q_l4_strut = qmul(q_face, qaxis((0.0, 1.0, 0.0), l4_strut_tilt_deg))
        for col_tag, lat_sign in (("a", -1.0), ("b", 1.0)):
            lat = lat_sign * REEF_BRANCH_LATERAL_M
            px, py = cx + tx * lat, cy + ty * lat

            items.append(Item(
                "geom", f"blue_reef_trunk_f{f}_{col_tag}", "cylinder",
                (px + nx * REEF_TRUNK_R_M, py + ny * REEF_TRUNK_R_M, trunk_mid_z),
                quat=IDENTITY,
                size=(REEF_PIPE_RADIUS_M, trunk_half_h),
                rgba=COLOURS["reef_pipe"], friction=REEF_PIPE_FRICTION,
            ))
            for lvl_name, start_z in (
                ("l2", REEF_L2_START_Z_M),
                ("l3", REEF_L3_START_Z_M),
            ):
                branch_mid_z = start_z + 0.5 * l23_dr * slope_tan
                items.append(Item(
                    "geom", f"blue_reef_{lvl_name}_f{f}_{col_tag}", "cylinder",
                    (px + nx * l23_mid_r, py + ny * l23_mid_r, branch_mid_z),
                    quat=q_arm,
                    size=(REEF_PIPE_RADIUS_M, l23_half_len),
                    rgba=COLOURS["reef_pipe"], friction=REEF_PIPE_FRICTION,
                ))
                site_mid_z = start_z + (l23_site_mid_r - REEF_TRUNK_R_M) * slope_tan
                items.append(Item(
                    "site", f"blue_reef_{lvl_name}_f{f}_{col_tag}", "cylinder",
                    (px + nx * l23_site_mid_r, py + ny * l23_site_mid_r, site_mid_z),
                    quat=q_arm,
                    size=(REEF_PIPE_SITE_RADIUS_M, REEF_PIPE_SITE_HALF_LEN_M),
                    cls="marker",
                ))

            items.append(Item(
                "geom", f"blue_reef_l4_strut_f{f}_{col_tag}", "cylinder",
                (px + nx * l4_strut_mid_r, py + ny * l4_strut_mid_r, l4_strut_mid_z),
                quat=q_l4_strut,
                size=(REEF_PIPE_RADIUS_M, l4_strut_half_len),
                rgba=COLOURS["reef_pipe"], friction=REEF_PIPE_FRICTION,
            ))
            items.append(Item(
                "geom", f"blue_reef_l4_tip_f{f}_{col_tag}", "cylinder",
                (px + nx * REEF_L4_ELBOW_R_M, py + ny * REEF_L4_ELBOW_R_M,
                 l4_tip_mid_z),
                quat=IDENTITY,
                size=(REEF_PIPE_RADIUS_M, l4_tip_half_h),
                rgba=COLOURS["reef_pipe"], friction=REEF_PIPE_FRICTION,
            ))
            items.append(Item(
                "site", f"blue_reef_l4_f{f}_{col_tag}", "cylinder",
                (px + nx * REEF_L4_ELBOW_R_M, py + ny * REEF_L4_ELBOW_R_M,
                 REEF_L4_SITE_MID_Z_M),
                quat=IDENTITY,
                size=(REEF_PIPE_SITE_RADIUS_M, REEF_PIPE_SITE_HALF_LEN_M),
                cls="marker",
            ))

        # Reef Algae reference marker (Face 0 = L3, Face 1 = L2, alternating).
        z_a = REEF_ALGAE_L3_Z_M if (f % 2 == 0) else REEF_ALGAE_L2_Z_M
        items.append(Item(
            "site", f"blue_algae_reef_{f}", "sphere",
            (cx + nx * REEF_ALGAE_R_M, cy + ny * REEF_ALGAE_R_M, z_a),
            size=(REEF_ALGAE_SITE_RADIUS_M,), cls="marker",
        ))
    return items


def _center_barge_items() -> list[Item]:
    bx, by = CENTRE[0], CENTRE[1]
    tx0, tx1 = bx - BARGE_TRUSS_HALF_X_M, bx + BARGE_TRUSS_HALF_X_M
    rt = BARGE_TRUSS_RAIL_THICK_M
    items: list[Item] = [
        # Center & exterior side truss support columns.
        box("barge_center_column", tx0, tx1,
            by - BARGE_CENTER_COL_HALF_Y_M, by + BARGE_CENTER_COL_HALF_Y_M,
            0.0, BARGE_TRUSS_TOP_Z_M, rgba=COLOURS["truss"]),
        box("barge_table_column", tx0, tx1,
            -BARGE_SIDE_COL_DEPTH_M, 0.0, 0.0, BARGE_TRUSS_TOP_Z_M,
            rgba=COLOURS["truss"]),
        box("barge_far_column", tx0, tx1,
            FIELD_WIDTH_M, FIELD_WIDTH_M + BARGE_SIDE_COL_DEPTH_M,
            0.0, BARGE_TRUSS_TOP_Z_M, rgba=COLOURS["truss"]),
        # Open horizontal overhead steel truss rails (z = 1.576..1.881 m).
        box("barge_truss_lower_west", tx0, tx0 + rt, 0.0, FIELD_WIDTH_M,
            BARGE_TRUSS_BOT_Z_M, BARGE_TRUSS_BOT_Z_M + rt, rgba=COLOURS["truss"]),
        box("barge_truss_lower_east", tx1 - rt, tx1, 0.0, FIELD_WIDTH_M,
            BARGE_TRUSS_BOT_Z_M, BARGE_TRUSS_BOT_Z_M + rt, rgba=COLOURS["truss"]),
        box("barge_truss_upper_west", tx0, tx0 + rt, 0.0, FIELD_WIDTH_M,
            BARGE_TRUSS_TOP_Z_M - rt, BARGE_TRUSS_TOP_Z_M, rgba=COLOURS["truss"]),
        box("barge_truss_upper_east", tx1 - rt, tx1, 0.0, FIELD_WIDTH_M,
            BARGE_TRUSS_TOP_Z_M - rt, BARGE_TRUSS_TOP_Z_M, rgba=COLOURS["truss"]),
    ]

    # Alliance-split Blue Net (y in [4.191, 7.849]); _red() produces Red Net (y in [0.203, 3.861]).
    nx0, nx1 = bx - BARGE_NET_HALF_X_M, bx + BARGE_NET_HALF_X_M
    ny0, ny1 = BARGE_NET_BLUE_Y0_M, BARGE_NET_BLUE_Y1_M
    wt = BARGE_NET_WALL_THICK_M
    blue_net: list[Item] = [
        box("blue_barge_net_floor", nx0, nx1, ny0, ny1,
            BARGE_NET_FLOOR_BOT_Z_M, BARGE_NET_BOT_Z_M, rgba=COLOURS["net_blue"]),
        box("blue_barge_net_west", nx0, nx0 + wt, ny0, ny1,
            BARGE_NET_BOT_Z_M, BARGE_NET_TOP_Z_M, rgba=COLOURS["net_blue"]),
        box("blue_barge_net_east", nx1 - wt, nx1, ny0, ny1,
            BARGE_NET_BOT_Z_M, BARGE_NET_TOP_Z_M, rgba=COLOURS["net_blue"]),
        box("blue_barge_net_center_divider", nx0, nx1, ny0 - wt, ny0,
            BARGE_TRUSS_TOP_Z_M, BARGE_NET_DIVIDER_TOP_Z_M, rgba=COLOURS["truss"]),
        box("blue_barge_net_end_wall", nx0, nx1, ny1, ny1 + wt,
            BARGE_NET_FLOOR_BOT_Z_M, BARGE_NET_RIM_TOP_Z_M, rgba=COLOURS["truss"]),
        box("blue_barge_net_rim_west", nx0, nx0 + wt, ny0, ny1,
            BARGE_NET_TOP_Z_M, BARGE_NET_RIM_TOP_Z_M, rgba=COLOURS["blue"]),
        box("blue_barge_net_rim_east", nx1 - wt, nx1, ny0, ny1,
            BARGE_NET_TOP_Z_M, BARGE_NET_RIM_TOP_Z_M, rgba=COLOURS["blue"]),
        Item(
            "site", "blue_barge_score", "box",
            (bx, 0.5 * (BARGE_SCORE_BLUE_Y0_M + BARGE_SCORE_BLUE_Y1_M),
             0.5 * (BARGE_SCORE_Z0_M + BARGE_SCORE_Z1_M)),
            size=(
                BARGE_SCORE_HALF_X_M,
                0.5 * (BARGE_SCORE_BLUE_Y1_M - BARGE_SCORE_BLUE_Y0_M),
                0.5 * (BARGE_SCORE_Z1_M - BARGE_SCORE_Z0_M),
            ),
            cls="marker",
        ),
    ]
    items += blue_net + [_red(it) for it in blue_net]

    # 6 official hanging Cages (GE-25231), visual-only open frames + hanging straps.
    cx0, cx1 = bx - BARGE_CAGE_HALF_X_M, bx + BARGE_CAGE_HALF_X_M
    bt = BARGE_CAGE_BAR_THICK_M
    for idx, (cage_y, z0, z1) in enumerate(BARGE_BLUE_CAGES):
        cy0, cy1 = cage_y - BARGE_CAGE_HALF_Y_M, cage_y + BARGE_CAGE_HALF_Y_M
        strap_len = BARGE_CAGE_STRAP_TOP_Z_M - z1
        cage_parts = [
            box(f"blue_cage_{idx}_frame", cx0, cx1, cy0, cy1, z0, z0 + bt,
                cls="visual", rgba=COLOURS["blue"]),
            box(f"blue_cage_{idx}_top", cx0, cx1, cy0, cy1, z1 - bt, z1,
                cls="visual", rgba=COLOURS["blue"]),
            box(f"blue_cage_{idx}_side_l", cx0, cx1, cy0, cy0 + bt,
                z0 + bt, z1 - bt, cls="visual", rgba=COLOURS["blue"]),
            box(f"blue_cage_{idx}_side_r", cx0, cx1, cy1 - bt, cy1,
                z0 + bt, z1 - bt, cls="visual", rgba=COLOURS["blue"]),
            Item("geom", f"blue_cage_{idx}_strap", "cylinder",
                 (bx, cage_y, z1 + strap_len / 2.0),
                 size=(BARGE_CAGE_STRAP_RADIUS_M, strap_len / 2.0),
                 cls="visual", rgba=COLOURS["truss"]),
        ]
        items += cage_parts + [_red(part) for part in cage_parts]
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
        z_a = REEF_ALGAE_L3_Z_M if (f % 2 == 0) else REEF_ALGAE_L2_Z_M
        blue_reef_algae.append((
            BLUE_REEF_X_M + REEF_ALGAE_R_M * math.cos(rad),
            BLUE_REEF_Y_M + REEF_ALGAE_R_M * math.sin(rad),
            z_a,
        ))
    red_reef_algae = [rotate_point_180(p, CENTRE) for p in blue_reef_algae]
    # Mark Algae rests directly on top of each upright hollow Mark Coral.
    blue_marks = [(CORAL_MARK_X_M, y, ALGAE_MARK_Z_M) for y in CORAL_MARK_Y_M]
    red_marks = [rotate_point_180(p, CENTRE) for p in blue_marks]
    return blue_reef_algae + red_reef_algae + blue_marks + red_marks


def _write_hollow_coral_body(
    out: list[str], index: int, pos: tuple[float, float, float]
) -> None:
    """Emit one hollow PVC Coral body: 1 visual cylinder, 12 wall box staves
    and the solid the claw grips."""
    body_name = f"coral_{index:02d}"
    out.append(f"    <body {xml_attr('name', body_name)} {xml_attr('pos', fmt(pos))}>")
    out.append(f"      <freejoint {xml_attr('name', f'{body_name}_joint')}/>")
    visual = Item(
        "geom", f"{body_name}_geom", "cylinder", (0.0, 0.0, 0.0),
        size=(CORAL_OUTER_RADIUS_M, CORAL_HALF_LENGTH_M),
        cls=None, rgba=COLOURS["coral"],
        extra=(
            f'contype="0" conaffinity="0" mass="0" density="0" '
            f'group="{CORAL_VISUAL_GROUP}"'
        ),
    )
    out.append(format_item(visual, indent="      "))

    step_deg = 360.0 / CORAL_WALL_STAVE_COUNT
    wall_extra = (
        f'contype="{CORAL_WALL_CONTYPE}" conaffinity="{CORAL_WALL_CONAFFINITY}" '
        f'group="{CORAL_COLLISION_GROUP}" solimp="{CORAL_WALL_SOLIMP}" '
        f'margin="0" gap="0" {xml_attr("mass", fmt((CORAL_WALL_MASS_KG,)))}'
    )
    for k in range(CORAL_WALL_STAVE_COUNT):
        angle_deg = k * step_deg
        angle_rad = math.radians(angle_deg)
        stave = Item(
            "geom", f"{body_name}_wall_{k:02d}", "box",
            (CORAL_WALL_MID_RADIUS_M * math.cos(angle_rad),
             CORAL_WALL_MID_RADIUS_M * math.sin(angle_rad), 0.0),
            quat=qaxis((0.0, 0.0, 1.0), angle_deg),
            size=(
                CORAL_WALL_RADIAL_HALF_T_M,
                CORAL_WALL_TANG_HALF_W_M,
                CORAL_HALF_LENGTH_M,
            ),
            cls=None, rgba=COLOURS["coral"],
            friction=CORAL_WALL_SLIDING_FRICTION,
            torsional_friction_m=CORAL_WALL_TORSIONAL_FRICTION_M,
            rolling_friction_m=CORAL_WALL_ROLLING_FRICTION_M,
            condim=CORAL_WALL_CONDIM,
            solref=CORAL_WALL_SOLREF,
            timestep_s=TIMESTEP_S,
            extra=wall_extra,
        )
        out.append(format_item(stave, indent="      "))
    grip = _grip_item(
        f"{body_name}_grip", "cylinder",
        (CORAL_OUTER_RADIUS_M, CORAL_HALF_LENGTH_M),
        CORAL_GRIP_CONTYPE, COLOURS["coral"],
    )
    out.append(format_item(grip, indent="      "))
    out.append("    </body>")


def field(tags_path: str):
    """Build `(meshes, items)` for the 2025 REEFSCAPE field."""
    meshes = {
        "reef_core": _hex_prism_vertices(
            REEF_INNER_PLATFORM_APOTHEM_M, 0.0, REEF_INNER_PLATFORM_TOP_Z_M
        ),
    }
    carpet = {
        "pos": (CENTRE[0], CENTRE[1], 0.0),
        "size": (CENTRE[0], CENTRE[1], CARPET_PLANE_Z_M),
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
        box("blue_alliance_wall_lower", -ALLIANCE_WALL_THICK_M, 0.0,
            ALLIANCE_WALL_CORNER_Y_M, FIELD_WIDTH_M - ALLIANCE_WALL_CORNER_Y_M,
            0.0, ALLIANCE_WALL_LOWER_M, rgba=COLOURS["blue"]),
        box("blue_alliance_wall_upper", -ALLIANCE_WALL_THICK_M, 0.0,
            ALLIANCE_WALL_CORNER_Y_M, FIELD_WIDTH_M - ALLIANCE_WALL_CORNER_Y_M,
            ALLIANCE_WALL_LOWER_M, ALLIANCE_WALL_HEIGHT_M, rgba=COLOURS["poly"]),
        box("blue_guardrail_table_west", GUARDRAIL_CORNER_X_M, proc_left,
            -GUARDRAIL_THICK_M, 0.0, 0.0, GUARDRAIL_HEIGHT_M,
            rgba=COLOURS["guardrail"]),
        box("blue_guardrail_table_east", proc_right,
            FIELD_LENGTH_M - GUARDRAIL_CORNER_X_M,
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
    items.append(Item("site", "field_centre", "box",
                      (CENTRE[0], CENTRE[1], 0.0),
                      size=(CENTRE[0], CENTRE[1],
                            FIELD_CENTRE_SITE_HALF_HEIGHT_M),
                      cls="marker"))
    items += apriltag_items(
        tags_path, panel_size_m=TAG_PANEL_SIZE_M, code_size_m=TAG_CODE_SIZE_M
    )
    return meshes, [
        rotate_item_180(it, _FRAME_PIVOT, name=it.name) for it in items
    ]


def _grip_item(name: str, kind: str, size, contype: int, rgba: str) -> Item:
    return Item(
        "geom", name, kind, (0.0, 0.0, 0.0), size=size, cls=None, rgba=rgba,
        extra=(f'contype="{contype}" conaffinity="0" mass="0" '
               f'group="{CORAL_COLLISION_GROUP}"'),
    )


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
    corals = [_to_field_frame(p) for p in _coral_positions()]
    algae = [_to_field_frame(p) for p in _algae_positions()]
    out = [
        "<!-- Generated by generate_field.py (REQ-R2, REQ-DEV-38); do not edit. -->",
        '<mujoco model="reefscape_2025">',
        format_compiler(angle="degree", autolimits=True),
        (f'  <option timestep="{TIMESTEP_S!r}" integrator="implicitfast" '
         f'cone="elliptic" solver="Newton" iterations="{SOLVER_ITERATIONS}" '
         f'impratio="{IMPRATIO}" noslip_iterations="0">'),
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
        f'    <light name="sun" directional="true" pos="{fmt((0.0, 0.0, LIGHT_HEIGHT_M))}" dir="0 0 -1"/>',
    ]
    for item in items:
        write_item(out, item)
    for i, pos in enumerate(corals):
        _write_hollow_coral_body(out, i, pos)
    for i, pos in enumerate(algae):
        geom_item = game_piece_geom(
            f"algae_{i:02d}_geom", "sphere", (ALGAE_RADIUS_M,),
            mass_kg=ALGAE_MASS_KG, rgba=COLOURS["algae"], timestep_s=TIMESTEP_S,
        )
        out.append(f"    <body {xml_attr('name', f'algae_{i:02d}')} {xml_attr('pos', fmt(pos))}>")
        out.append(f"      <freejoint {xml_attr('name', f'algae_{i:02d}_joint')}/>")
        out.append(format_item(geom_item, indent="      "))
        out.append(format_item(
            _grip_item(f"algae_{i:02d}_grip", "sphere", (ALGAE_RADIUS_M,),
                       ALGAE_GRIP_CONTYPE, COLOURS["algae"]),
            indent="      "))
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
