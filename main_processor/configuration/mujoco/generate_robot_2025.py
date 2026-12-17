#!/usr/bin/env python3
"""Deterministic MJCF generator for the articulated 2025 REEFSCAPE robot.

Reads `robot_params.toml` and emits `robot.xml` with:
- 0.74 m x 0.74 m frame (0.89 m x 0.89 m bumpers), 56.0 kg mass, mu = 1.2
- 4 coupled swerve modules (wheel_radius_m = 0.0508, couple_ratio = 2.0, condim = 3)
- 2-stage continuous elevator (`elevator_carriage_slide` [0, 1.55] m +
  synchronized visual `elevator_stage1_slide` at 0.5x travel)
- Articulated arm/wrist pivot (`wrist_hinge`, axis +Y, [-0.35, 2.35] rad)
- Dual Coral & Algae roller end-effector (`coral_roller_hinge`, `algae_roller_hinge`,
  hold/capture/eject sites, `coral_beam` & `algae_beam` rangefinders)
- Over-bumper ground Coral intake (`intake_pivot_hinge` [0, 1.45] rad +
  `intake_roller_hinge`) + funnel handoff (`funnel_roller_hinge`, `funnel_beam`,
  `funnel_slot_0`, `funnel_handoff`)
- 4 Vision cameras (`front_left`, `front_right`, `rear_left`, `rear_right`)
- 16 `<custom><text name="viz_joint:..." .../>` bindings for articulated
  `@talos//frc/simulation:robot_glb` rendering in Studio.

Stdlib-only Python 3.11+.
"""

from __future__ import annotations

import argparse
import difflib
import math
from pathlib import Path
import sys
import tomllib
import xml.etree.ElementTree as ET

if __package__:
    from . import robot_mechanisms_2025 as _mechanisms
else:
    import robot_mechanisms_2025 as _mechanisms

_ROBOT_CONTYPE = "4"
_ROBOT_CONAFFINITY = "21"
_DEFAULT_FRICTION = "0.6 0.005 0.0001"
_BUMPER_FRICTION = "0.8 0.005 0.0001"
_ROLLER_CONTACT = {
    "friction": "1.2 0.005 0.0001",
    "condim": "3",
    "solref": "0.01 1",
    "solimp": "0.9 0.95 0.002",
    "priority": "2",
}
_VISUAL_ONLY = {"contype": "0", "conaffinity": "0"}
_ZERO_SNAP = 1e-12
_PLATE_M = 0.01
_MIN_FLOOR_CLEARANCE_M = 0.01
_HANDOFF_CAPTURE_HALF = (0.14, 0.22, 0.14)

# Distinct sRGB palette for the 2025 Team 2910-style robot's subsystems.
_RGBA_FRAME = "0.22 0.25 0.30 1"
_RGBA_BUMPER = "0.10 0.34 0.76 1"
_RGBA_BUMPER_STRIPE = "0.92 0.94 0.96 1"
_RGBA_SWERVE_POD = "0.18 0.20 0.24 1"
_RGBA_WHEEL = "0.11 0.12 0.14 1"
_RGBA_WHEEL_RIM = "0.72 0.75 0.80 1"
_RGBA_ELEVATOR_MAST = "0.28 0.32 0.38 1"
_RGBA_ELEVATOR_STAGE1 = "0.14 0.56 0.62 1"
_RGBA_ELEVATOR_CARRIAGE = "0.15 0.68 0.70 1"
_RGBA_WRIST = "0.18 0.48 0.72 1"
_RGBA_CORAL_ROLLER = "0.94 0.96 0.98 1"
_RGBA_ALGAE_ROLLER = "0.08 0.72 0.65 1"
_RGBA_INTAKE_ARM = "0.18 0.58 0.34 1"
_RGBA_INTAKE_ROLLER = "0.94 0.46 0.12 1"
_RGBA_FUNNEL_WALL = "0.72 0.78 0.84 0.40"
_RGBA_FUNNEL_FLOOR = "0.32 0.36 0.42 1"
_RGBA_FUNNEL_ROLLER = "0.92 0.58 0.12 1"
_RGBA_FLUTE = "0.14 0.16 0.18 1"
_RGBA_CAMERA_BODY = "0.12 0.14 0.17 1"
_RGBA_CAMERA_LENS = "0.15 0.92 0.25 1"

_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _rx(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _ry(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rz(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _matmul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _num(x: float) -> str:
    if not math.isfinite(x):
        raise ValueError(f"non-finite value: {x!r}")
    if abs(x) < _ZERO_SNAP:
        x = 0.0
    return f"{x:.6g}"


def _nums(*vals: float) -> str:
    return " ".join(_num(v) for v in vals)


def _xyaxes(rot) -> str:
    return _nums(
        rot[0][0], rot[1][0], rot[2][0],
        rot[0][1], rot[1][1], rot[2][1],
    )


def _armature(motor: dict) -> float:
    return float(motor["gear"]) ** 2 * float(motor["rotor_inertia_kg_m2"])


class _Solid:
    """Collision solid in chassis frame at rest, used for clearance checks."""

    def __init__(self, name: str, kind: str, centre, rot, size, body: str):
        self.name = name
        self.kind = kind
        self.centre = centre
        self.rot = rot
        self.size = size
        self.body = body

    def distance(self, point) -> float:
        d = [point[i] - self.centre[i] for i in range(3)]
        r = self.rot
        q = [sum(r[k][i] * d[k] for k in range(3)) for i in range(3)]
        if self.kind == "sphere":
            return math.hypot(*q) - self.size[0]
        if self.kind == "box":
            gaps = [abs(q[i]) - self.size[i] for i in range(3)]
        else:
            gaps = [
                math.hypot(q[0], q[1]) - self.size[0],
                abs(q[2]) - self.size[1],
            ]
        outside = math.sqrt(sum(max(g, 0.0) ** 2 for g in gaps))
        return outside + min(max(gaps), 0.0)


class _Robot2025Builder:
    def __init__(self, params: dict, source_name: str):
        self.p = params
        self.source_name = source_name
        self.coral_r = float(params["game_piece"]["coral_radius_m"])
        self.algae_r = float(params["game_piece"]["algae_radius_m"])
        self.solids: list[_Solid] = []
        self.bodies: dict[str, ET.Element] = {}
        self.moving_mass = 0.0

        self.root = ET.Element("mujoco", model=params["robot"]["name"])
        ET.SubElement(self.root, "compiler", angle="radian", autolimits="true")
        ET.SubElement(
            self.root,
            "option",
            timestep="0.0025",
            integrator="implicitfast",
            cone="elliptic",
            solver="Newton",
            iterations="40",
            noslip_iterations="0",
        )
        default = ET.SubElement(self.root, "default")
        ET.SubElement(
            default,
            "geom",
            contype=_ROBOT_CONTYPE,
            conaffinity=_ROBOT_CONAFFINITY,
            condim="3",
            friction=_DEFAULT_FRICTION,
            margin="0",
            gap="0",
        )
        self.world = ET.SubElement(self.root, "worldbody")
        self.contact = ET.SubElement(self.root, "contact")
        self.equality = ET.SubElement(self.root, "equality")
        self.tendons = ET.SubElement(self.root, "tendon")
        self.actuators = ET.SubElement(self.root, "actuator")
        self.sensors = ET.SubElement(self.root, "sensor")
        self.custom = ET.SubElement(self.root, "custom")

        self.plate_m = _PLATE_M
        self.roller_contact = _ROLLER_CONTACT
        self.visual_only = _VISUAL_ONLY
        self.num = _num
        self.nums = _nums
        self.rx = _rx
        self.ry = _ry
        self.armature = _armature
        self.rgba = {
            "elevator_mast": _RGBA_ELEVATOR_MAST,
            "elevator_stage1": _RGBA_ELEVATOR_STAGE1,
            "elevator_carriage": _RGBA_ELEVATOR_CARRIAGE,
            "wrist": _RGBA_WRIST,
            "coral_roller": _RGBA_CORAL_ROLLER,
            "algae_roller": _RGBA_ALGAE_ROLLER,
            "intake_arm": _RGBA_INTAKE_ARM,
            "intake_roller": _RGBA_INTAKE_ROLLER,
            "funnel_wall": _RGBA_FUNNEL_WALL,
            "funnel_floor": _RGBA_FUNNEL_FLOOR,
            "funnel_roller": _RGBA_FUNNEL_ROLLER,
        }

    def _exclude(self, body1: str, body2: str) -> None:
        ET.SubElement(self.contact, "exclude", body1=body1, body2=body2)

    def _add_geom(
        self,
        body: ET.Element,
        name: str,
        kind: str,
        pos: tuple[float, float, float],
        size: tuple[float, ...],
        *,
        rot=_IDENTITY,
        rgba: str,
        body_world_pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
        record_solid: bool = True,
        **extra: str,
    ) -> None:
        attrs = {"name": name, "type": kind}
        if any(abs(c) >= _ZERO_SNAP for c in pos):
            attrs["pos"] = _nums(*pos)
        attrs["size"] = _nums(*size)
        if rot != _IDENTITY:
            attrs["xyaxes"] = _xyaxes(rot)
        attrs["rgba"] = rgba
        attrs.update(extra)
        ET.SubElement(body, "geom", attrs)

        world_c = (
            body_world_pos[0] + pos[0],
            body_world_pos[1] + pos[1],
            body_world_pos[2] + pos[2],
        )
        if record_solid and extra.get("contype", _ROBOT_CONTYPE) != "0":
            self.solids.append(
                _Solid(name, kind, world_c, rot, size, body.get("name", ""))
            )

    def _add_plate(
        self,
        body: ET.Element,
        name: str,
        p0: tuple[float, float],
        p1: tuple[float, float],
        width: float,
        *,
        rgba: str,
        body_world_pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
        **extra: str,
    ) -> None:
        dx, dz = p1[0] - p0[0], p1[1] - p0[1]
        length = math.hypot(dx, dz)
        nx, nz = -dz / length, dx / length
        centre = (
            (p0[0] + p1[0]) / 2.0 - nx * _PLATE_M / 2.0,
            0.0,
            (p0[1] + p1[1]) / 2.0 - nz * _PLATE_M / 2.0,
        )
        self._add_geom(
            body,
            name,
            "box",
            centre,
            (length / 2.0, width / 2.0, _PLATE_M / 2.0),
            rot=_ry(-math.atan2(dz, dx)),
            rgba=rgba,
            body_world_pos=body_world_pos,
            **extra,
        )

    def _add_roller_flutes(
        self,
        body: ET.Element,
        prefix: str,
        radius: float,
        half_len: float,
        *,
        flute_count: int = 4,
        rgba: str = _RGBA_FLUTE,
    ) -> None:
        rib_r = radius + 0.002
        rib_thick = 0.003
        for idx in range(flute_count):
            ang = 2.0 * math.pi * idx / flute_count
            px = rib_r * math.cos(ang)
            pz = rib_r * math.sin(ang)
            self._add_geom(
                body,
                f"{prefix}_flute_{idx}",
                "box",
                (px, 0.0, pz),
                (rib_thick, half_len * 0.96, rib_thick),
                rot=_ry(-ang),
                rgba=rgba,
                record_solid=False,
                **_VISUAL_ONLY,
            )

    def _build_frame_and_bumpers(self, a: float, b: float) -> None:
        f = self.p["frame"]
        z0 = float(f["belly_clearance_m"])
        rh = float(f["rail_height_m"])
        rw = float(f["rail_width_m"])
        zc = z0 + rh / 2.0

        self._add_geom(
            self.chassis, "rail_front", "box", (a - rw / 2.0, 0.0, zc),
            (rw / 2.0, b, rh / 2.0), rgba=_RGBA_FRAME,
        )
        self._add_geom(
            self.chassis, "rail_back", "box", (-a + rw / 2.0, 0.0, zc),
            (rw / 2.0, b, rh / 2.0), rgba=_RGBA_FRAME,
        )
        self._add_geom(
            self.chassis, "rail_left", "box", (0.0, b - rw / 2.0, zc),
            (a, rw / 2.0, rh / 2.0), rgba=_RGBA_FRAME,
        )
        self._add_geom(
            self.chassis, "rail_right", "box", (0.0, -b + rw / 2.0, zc),
            (a, rw / 2.0, rh / 2.0), rgba=_RGBA_FRAME,
        )
        self._add_geom(
            self.chassis, "belly", "box", (0.0, 0.0, z0 + 0.003),
            (a, b, 0.003), rgba=_RGBA_FRAME,
        )

        bp = self.p["bumpers"]
        t = float(bp["thickness_m"])
        bh = float(bp["height_m"]) / 2.0
        bz = float(bp["bottom_m"]) + bh
        sides = (
            ("front", (a + t / 2.0, 0.0), (t / 2.0, b + t)),
            ("back", (-a - t / 2.0, 0.0), (t / 2.0, b + t)),
            ("left", (0.0, b + t / 2.0), (a, t / 2.0)),
            ("right", (0.0, -b - t / 2.0), (a, t / 2.0)),
        )
        for side, (cx, cy), (hx, hy) in sides:
            self._add_geom(
                self.chassis,
                f"bumper_{side}",
                "box",
                (cx, cy, bz),
                (hx, hy, bh),
                rgba=_RGBA_BUMPER,
                friction=_BUMPER_FRICTION,
            )
        for sy, side in ((1.0, "left"), (-1.0, "right")):
            self._add_geom(
                self.chassis,
                f"bumper_stripe_{side}",
                "box",
                (0.0, sy * (b + t + 0.001), bz),
                (a * 0.72, 0.0015, 0.012),
                rgba=_RGBA_BUMPER_STRIPE,
                record_solid=False,
                **_VISUAL_ONLY,
            )

    def _build_swerve(self) -> None:
        sw = self.p["swerve"]
        r = float(sw["wheel_radius_m"])
        couple = float(sw["couple_ratio"])
        friction = f"{_num(float(sw['friction']))} 0.005 0.0001"
        mod_mass = float(sw["module_mass_kg"])
        wheel_mass = float(sw["wheel_mass_kg"])

        for m in sw["modules"]:
            name = m["name"]
            mx, my = float(m["x_m"]), float(m["y_m"])
            pos = (mx, my, r)
            drive_m = m["drive_motor"]
            steer_m = m["steer_motor"]
            drive_arm = _armature(self.p["motors"][drive_m])
            steer_arm = _armature(self.p["motors"][steer_m])

            steer_body = ET.SubElement(
                self.chassis, "body", name=f"{name}_module", pos=_nums(*pos)
            )
            self._exclude("chassis", f"{name}_module")
            steer_joint = f"{steer_m}_joint"
            ET.SubElement(
                steer_body,
                "joint",
                name=steer_joint,
                type="hinge",
                axis="0 0 1",
                armature=_num(steer_arm),
            )
            ET.SubElement(
                steer_body,
                "inertial",
                pos="0 0 0.05",
                mass=_num(mod_mass),
                diaginertia="0.004 0.004 0.004",
            )
            self._add_geom(
                steer_body,
                f"{name}_pod_visual",
                "box",
                (0.0, 0.0, 0.055),
                (0.036, 0.036, 0.022),
                rgba=_RGBA_SWERVE_POD,
                body_world_pos=pos,
                record_solid=False,
                **_VISUAL_ONLY,
            )

            wheel_body = ET.SubElement(
                steer_body, "body", name=f"{name}_wheel", pos="0 0 0"
            )
            self._exclude("chassis", f"{name}_wheel")
            drive_joint = f"{drive_m}_joint"
            drive_attrs = {"name": drive_joint, "type": "hinge", "axis": "0 1 0"}
            if couple == 0.0:
                drive_attrs["armature"] = _num(drive_arm)
            ET.SubElement(wheel_body, "joint", drive_attrs)
            self._add_geom(
                wheel_body,
                f"{name}_wheel_geom",
                "sphere",
                (0.0, 0.0, 0.0),
                (r,),
                rgba=_RGBA_WHEEL,
                body_world_pos=pos,
                mass=_num(wheel_mass),
                friction=friction,
                condim="3",
                solref="0.02 1",
                solimp="0.9 0.95 0.001",
                priority="1",
            )
            self._add_geom(
                wheel_body,
                f"{name}_wheel_hub",
                "cylinder",
                (0.0, 0.0, 0.0),
                (r * 0.62, 0.024),
                rot=_rx(math.pi / 2.0),
                rgba=_RGBA_WHEEL_RIM,
                body_world_pos=pos,
                record_solid=False,
                **_VISUAL_ONLY,
            )

            self.moving_mass += mod_mass + wheel_mass

            if couple != 0.0:
                drive_gear = float(self.p["motors"][drive_m]["gear"])
                wheel_per_steer = couple / drive_gear
                tendon_name = f"{name}_drive_coupled"
                fixed = ET.SubElement(
                    self.tendons,
                    "fixed",
                    name=tendon_name,
                    armature=_num(drive_arm),
                )
                ET.SubElement(fixed, "joint", joint=drive_joint, coef="1")
                ET.SubElement(
                    fixed, "joint", joint=steer_joint, coef=_num(wheel_per_steer)
                )
                ET.SubElement(
                    self.actuators, "motor", name=drive_m, tendon=tendon_name
                )
            else:
                ET.SubElement(
                    self.actuators, "motor", name=drive_m, joint=drive_joint
                )
            ET.SubElement(
                self.actuators, "motor", name=steer_m, joint=steer_joint
            )

    def _build_cameras(self) -> None:
        for cam in self.p["cameras"]:
            cname = cam["name"]
            px, py, pz = (float(v) for v in cam["pos_m"])
            rot = _matmul(
                _rz(float(cam["yaw_rad"])), _ry(float(cam["pitch_rad"]))
            )
            # MuJoCo camera looks along -Z_cam, +X_cam right, +Y_cam up:
            # +X_cam = -left_nwu, +Y_cam = +up_nwu, -Z_cam = +fwd_nwu.
            cam_xyaxes = _nums(
                -rot[0][1], -rot[1][1], -rot[2][1],
                rot[0][2], rot[1][2], rot[2][2],
            )
            ET.SubElement(
                self.chassis,
                "camera",
                name=cname,
                pos=_nums(px, py, pz),
                xyaxes=cam_xyaxes,
                fovy="52",
            )
            self._add_geom(
                self.chassis,
                f"{cname}_camera_housing",
                "box",
                (px, py, pz),
                (0.022, 0.034, 0.018),
                rot=rot,
                rgba=_RGBA_CAMERA_BODY,
                record_solid=False,
                **_VISUAL_ONLY,
            )
            lens_pos = (
                px + rot[0][0] * 0.023,
                py + rot[1][0] * 0.023,
                pz + rot[2][0] * 0.023,
            )
            self._add_geom(
                self.chassis,
                f"{cname}_camera_lens",
                "cylinder",
                lens_pos,
                (0.011, 0.004),
                rot=_matmul(rot, _ry(math.pi / 2.0)),
                rgba=_RGBA_CAMERA_LENS,
                record_solid=False,
                **_VISUAL_ONLY,
            )

    def _build_beam_breaks(self) -> None:
        for b in self.p["beam_breaks"]:
            d = [float(v) for v in b["direction"]]
            norm = math.hypot(*d)
            body_name = b.get("body", "chassis")
            parent = self.bodies.get(body_name)
            if parent is None:
                raise ValueError(
                    f"beam_break '{b['name']}' references unknown body '{body_name}'"
                )
            ET.SubElement(
                parent,
                "site",
                name=b["name"],
                pos=_nums(*(float(v) for v in b["position_m"])),
                zaxis=_nums(*(v / norm for v in d)),
                size="0.01",
                rgba="1 0 0 1",
                group="4",
            )
            ET.SubElement(
                self.sensors,
                "rangefinder",
                name=b["name"],
                site=b["name"],
                cutoff=_num(float(b["cutoff_m"])),
            )

    def _build_preloads(self) -> None:
        positions = [
            tuple(float(v) for v in pt) for pt in self.p["preload"]["positions_m"]
        ]
        for i, pt in enumerate(positions):
            min_gap, nearest_name = min(
                (s.distance(pt), s.name) for s in self.solids
            )
            if min_gap < self.coral_r - 1e-6:
                raise ValueError(
                    f"preload_{i} at {pt} is {min_gap:.4f} m from geom "
                    f"'{nearest_name}' (needs >= {self.coral_r:.4f} m)"
                )
            ET.SubElement(
                self.chassis,
                "site",
                name=f"preload_{i}",
                type="sphere",
                pos=_nums(*pt),
                size=_num(self.coral_r),
                rgba="1 1 0 0.3",
                group="4",
            )

    def _verify_kinematic_poses(self) -> None:
        el = self.p["elevator"]
        wr = self.p["wrist"]
        ci = self.p["coral_intake"]
        car_x = float(el["carriage_x_m"])
        base_z = float(el["wrist_base_z_m"])
        l_coral = float(wr["coral_arm_length_m"])
        l_algae = float(wr["algae_arm_length_m"])
        algae_rad = math.radians(float(wr["algae_offset_deg"]))
        piv_x = float(ci["pivot_x_m"])
        piv_z = float(ci["pivot_z_m"])
        in_len = float(ci["arm_length_m"])
        stow_rad = math.radians(float(ci["stowed_angle_deg"]))
        handoff_pt = tuple(float(v) for v in ci["funnel_handoff_pos_m"])

        chassis_solids = [s for s in self.solids if s.body == "chassis"]

        for pose_name, pose in self.p["kinematics"]["poses"].items():
            elev = float(pose["elevator_m"])
            wrist_q = float(pose["wrist_rad"])
            intake_q = float(pose["intake_rad"])
            if not (0.0 <= elev <= float(el["stroke_m"])):
                raise ValueError(f"pose {pose_name} elevator_m={elev} out of range")
            if not (float(wr["min_angle_rad"]) <= wrist_q <= float(wr["max_angle_rad"])):
                raise ValueError(f"pose {pose_name} wrist_rad={wrist_q} out of range")
            if not (float(ci["min_angle_rad"]) <= intake_q <= float(ci["max_angle_rad"])):
                raise ValueError(f"pose {pose_name} intake_rad={intake_q} out of range")

            hinge_pos = (car_x, 0.0, base_z + elev)
            rw = _ry(wrist_q)

            def to_chassis(local_pt):
                return (
                    hinge_pos[0] + rw[0][0] * local_pt[0] + rw[0][2] * local_pt[2],
                    local_pt[1],
                    hinge_pos[2] + rw[2][0] * local_pt[0] + rw[2][2] * local_pt[2],
                )

            coral_hold_w = to_chassis((-l_coral, 0.0, 0.0))
            coral_cap_w = to_chassis((-l_coral - 0.03, 0.0, 0.0))
            algae_hold_w = to_chassis(
                (l_algae * math.cos(algae_rad), 0.0, l_algae * math.sin(algae_rad))
            )
            in_ang = stow_rad + intake_q
            intake_tip_z = piv_z + in_len * math.sin(in_ang)

            # Floor clearance across wrist tips and intake tip.
            for label, z_val in (
                ("coral_hold", coral_hold_w[2]),
                ("algae_hold", algae_hold_w[2]),
                ("intake_tip", intake_tip_z),
            ):
                if z_val <= _MIN_FLOOR_CLEARANCE_M:
                    raise ValueError(
                        f"pose {pose_name}: {label} z={z_val:.4f} m hits floor"
                    )

            # End-effector hold sites must clear chassis solids.
            coral_gap = min(s.distance(coral_hold_w) for s in chassis_solids)
            if coral_gap < self.coral_r - 1e-6:
                raise ValueError(
                    f"pose {pose_name}: coral_hold gap {coral_gap:.4f} m < {self.coral_r:.4f} m"
                )
            algae_gap = min(s.distance(algae_hold_w) for s in chassis_solids)
            if algae_gap < self.algae_r - 1e-6:
                raise ValueError(
                    f"pose {pose_name}: algae_hold gap {algae_gap:.4f} m < {self.algae_r:.4f} m"
                )
            if algae_hold_w[2] <= self.algae_r:
                raise ValueError(
                    f"pose {pose_name}: algae_hold z={algae_hold_w[2]:.4f} m overlaps floor"
                )

            if pose_name == "HANDOFF":
                delta = (
                    handoff_pt[0] - coral_cap_w[0],
                    handoff_pt[1] - coral_cap_w[1],
                    handoff_pt[2] - coral_cap_w[2],
                )
                local_d = (
                    rw[0][0] * delta[0] + rw[2][0] * delta[2],
                    delta[1],
                    rw[0][2] * delta[0] + rw[2][2] * delta[2],
                )
                for k in range(3):
                    if abs(local_d[k]) > _HANDOFF_CAPTURE_HALF[k]:
                        raise ValueError(
                            f"HANDOFF funnel_handoff {handoff_pt} lies outside "
                            f"coral_capture (local offset {local_d})"
                        )

    def _add_viz_joints(self) -> None:
        wheel_rad_per_m = 1.0 / float(self.p["swerve"]["wheel_radius_m"])
        viz_bindings = [
            ("elevator_carriage_slide", "elevator/state/height_m position_m 1.0"),
            ("elevator_stage1_slide", "elevator/state/height_m position_m 0.5"),
            ("wrist_hinge", "wrist/state/angle_rad position_rad 1.0"),
            ("coral_roller_hinge", "end_effector/state/coral_velocity_rps velocity_rps 1.0"),
            ("algae_roller_hinge", "end_effector/state/algae_velocity_rps velocity_rps 1.0"),
            ("intake_pivot_hinge", "coral_intake/state/angle_rad position_rad 1.0"),
            ("intake_roller_hinge", "coral_intake/state/roller_velocity_rps velocity_rps 1.0"),
            ("funnel_roller_hinge", "coral_intake/state/funnel_velocity_rps velocity_rps 1.0"),
        ]
        for idx, mod in enumerate(self.p["swerve"]["modules"]):
            steer_joint = f"{mod['steer_motor']}_joint"
            drive_joint = f"{mod['drive_motor']}_joint"
            viz_bindings.append(
                (steer_joint, f"drivetrain/state/module{idx}/angle_rad position_rad 1.0")
            )
            viz_bindings.append(
                (
                    drive_joint,
                    f"drivetrain/state/module{idx}/distance_m position_rad {_num(wheel_rad_per_m)}",
                )
            )
        for joint_name, data in viz_bindings:
            ET.SubElement(
                self.custom,
                "text",
                name=f"viz_joint:{joint_name}",
                data=data,
            )

    def _insert_chassis_inertial(self, a: float, b: float) -> None:
        total_mass = float(self.p["robot"]["mass_kg"])
        mass = total_mass - self.moving_mass
        if mass <= 0.0:
            raise ValueError(
                f"robot.mass_kg ({total_mass}) must exceed moving parts ({self.moving_mass})"
            )
        t = float(self.p["bumpers"]["thickness_m"])
        h0, h1 = float(self.p["frame"]["belly_clearance_m"]), 0.30
        lx, ly, lz = 2.0 * (a + t), 2.0 * (b + t), h1 - h0
        ix = mass * (ly ** 2 + lz ** 2) / 12.0
        iy = mass * (lx ** 2 + lz ** 2) / 12.0
        iz = mass * (lx ** 2 + ly ** 2) / 12.0
        inertial = ET.Element(
            "inertial",
            pos=_nums(0.0, 0.0, (h0 + h1) / 2.0),
            mass=_num(mass),
            diaginertia=_nums(ix, iy, iz),
        )
        pos_idx = 1 if self.p["robot"]["root"] == "free" else 0
        self.chassis.insert(pos_idx, inertial)

    def build(self) -> str:
        a = float(self.p["frame"]["length_m"]) / 2.0
        b = float(self.p["frame"]["width_m"]) / 2.0
        free = self.p["robot"]["root"] == "free"
        self.chassis = ET.SubElement(
            self.world,
            "body",
            name="chassis",
            pos=_nums(0.0, 0.0, 0.002 if free else 0.0),
        )
        self.bodies["chassis"] = self.chassis
        if free:
            ET.SubElement(
                self.chassis, "freejoint", name="chassis_joint", align="false"
            )

        self._build_frame_and_bumpers(a, b)
        self._build_swerve()
        _mechanisms.build_elevator_and_wrist(self)
        _mechanisms.build_coral_intake_and_funnel(self)
        self._build_cameras()
        self._build_beam_breaks()
        self._build_preloads()
        self._verify_kinematic_poses()
        self._add_viz_joints()
        self._insert_chassis_inertial(a, b)

        for section in (
            self.contact,
            self.equality,
            self.tendons,
            self.actuators,
            self.sensors,
            self.custom,
        ):
            if len(section) == 0:
                self.root.remove(section)

        ET.indent(self.root, space="  ")
        return (
            f"<!-- Generated by generate_robot_2025.py from {self.source_name}; "
            "do not edit. -->\n"
            + ET.tostring(self.root, encoding="unicode")
            + "\n"
        )


def generate_xml(params_path: Path) -> str:
    with params_path.open("rb") as f:
        params = tomllib.load(f)
    return _Robot2025Builder(params, params_path.name).build()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--parameters",
        required=True,
        type=Path,
        help="Path to robot_params.toml",
    )
    parser.add_argument(
        "--out",
        required=True,
        type=Path,
        help="Path to output robot.xml",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify --out matches generated XML instead of writing it.",
    )
    args = parser.parse_args(argv)
    generated = generate_xml(args.parameters)
    if args.check:
        if not args.out.exists():
            print(f"error: {args.out} does not exist", file=sys.stderr)
            return 1
        actual = args.out.read_text(encoding="utf-8")
        if actual != generated:
            diff = "".join(
                difflib.unified_diff(
                    actual.splitlines(keepends=True),
                    generated.splitlines(keepends=True),
                    fromfile=str(args.out),
                    tofile="<generated>",
                )
            )
            print(
                f"{args.out} is out of sync with {args.parameters}.\n"
                "Regenerate with:\n"
                "  python3 main_processor/configuration/mujoco/generate_robot_2025.py "
                "--parameters main_processor/configuration/mujoco/robot_params.toml "
                "--out main_processor/configuration/mujoco/robot.xml\n\n"
                + diff,
                file=sys.stderr,
            )
            return 1
        return 0
    args.out.write_text(generated, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
