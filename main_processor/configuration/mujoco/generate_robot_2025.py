#!/usr/bin/env python3
"""Deterministic MJCF generator for the Team 2910 Spectre 2025 REEFSCAPE robot.

Reads `robot_params.toml` and emits `robot.xml` with:
- 33.6" x 31.6" footprint over bumpers, 56.0 kg mass, mu = 1.2
- 4 coupled SDS MK5 swerve modules (wheel_radius_m = 0.04953, drive gear 7.03125,
  steer gear 33.444, couple_ratio = 4.5, condim = 3)
- 1-DOF arm shoulder pivot (`shoulder_hinge`, axis -Y, [-0.04, 2.05] rad) on
  twin angled aluminum A-frame towers at ORIGIN_PIVOT_OFFSET (-0.26035, 0, 0.33655)
- 2-stage cascade telescoping extension (`extension_carriage_slide` [0, 1.18] m
  + synchronized visual `extension_stage1_slide` at 0.5x travel along shoulder +X)
- Articulated wrist (`wrist_hinge`, axis -Y, [-1.85, 2.60] rad) 5.05" below the
  arm's line, carrying the contact-driven claw of `claw_2025.py` (`intake_top`,
  `intake_left`, `intake_right`) and its four CANrange rays
- 4 Limelight cameras (`front_left`, `front_right`, `rear_left`, `rear_right`)
- `<custom><text name="viz_joint:..." .../>` bindings for articulated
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
_VISUAL_ONLY = {"contype": "0", "conaffinity": "0", "mass": "0"}
_ZERO_SNAP = 1e-12
# Friction stiffer than normal force, so a gripped piece does not creep out.
_IMPRATIO = "10"
_MIN_FLOOR_CLEARANCE_M = 0.01
_MIN_WRIST_CHASSIS_CLEARANCE_M = 0.03
# An Algae is an inflated ball; one picked up off the carpet brushes the bumper.
_ALGAE_SQUEEZE_M = 0.02

# Team 2910 Spectre dark slate / electric teal / championship gold palette.
_RGBA_FRAME = "0.18 0.20 0.24 1"
_RGBA_BUMPER = "0.08 0.32 0.76 1"
_RGBA_BUMPER_STRIPE = "0.94 0.96 0.98 1"
_RGBA_SWERVE_POD = "0.15 0.17 0.20 1"
_RGBA_WHEEL = "0.10 0.11 0.13 1"
_RGBA_WHEEL_RIM = "0.74 0.77 0.82 1"
_RGBA_TOWER = "0.22 0.25 0.30 1"
_RGBA_SHOULDER = "0.16 0.20 0.26 1"
_RGBA_EXTENSION_STAGE1 = "0.08 0.58 0.66 1"
_RGBA_EXTENSION_CARRIAGE = "0.14 0.74 0.78 1"
_RGBA_WRIST = "0.18 0.22 0.28 1"
_RGBA_ACCENT_GOLD = "0.90 0.70 0.16 1"
_RGBA_CORAL_ROLLER = "0.94 0.96 0.98 1"
_RGBA_WHEEL_UPPER = "0.20 0.68 0.30 1"
_RGBA_WHEEL_LOWER = "0.16 0.42 0.86 1"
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
            impratio=_IMPRATIO,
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

        self.visual_only = _VISUAL_ONLY
        self.num = _num
        self.nums = _nums
        self.rx = _rx
        self.ry = _ry
        self.xyaxes = _xyaxes
        self.armature = _armature
        self.rgba = {
            "tower": _RGBA_TOWER,
            "shoulder": _RGBA_SHOULDER,
            "extension_stage1": _RGBA_EXTENSION_STAGE1,
            "extension_carriage": _RGBA_EXTENSION_CARRIAGE,
            "wrist": _RGBA_WRIST,
            "accent_gold": _RGBA_ACCENT_GOLD,
            "coral_roller": _RGBA_CORAL_ROLLER,
            "wheel_upper": _RGBA_WHEEL_UPPER,
            "wheel_lower": _RGBA_WHEEL_LOWER,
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
        height = float(bp["height_m"])
        bottom = float(bp["bottom_m"])
        bz = bottom + height / 2.0
        mid_hy = float(bp["front_middle_half_width_m"])
        mid_height = float(bp["front_middle_height_m"])
        inner_y = float(bp["front_side_inner_m"])
        front_x = a + t / 2.0
        end_hy = (b + t - inner_y) / 2.0
        end_y = inner_y + end_hy
        parts = (
            ("front", (front_x, 0.0), (t / 2.0, mid_hy), mid_height),
            ("front_left", (front_x, end_y), (t / 2.0, end_hy), height),
            ("front_right", (front_x, -end_y), (t / 2.0, end_hy), height),
            ("back", (-a - t / 2.0, 0.0), (t / 2.0, b + t), height),
            ("left", (0.0, b + t / 2.0), (a, t / 2.0), height),
            ("right", (0.0, -b - t / 2.0), (a, t / 2.0), height),
        )
        for side, (cx, cy), (hx, hy), part_height in parts:
            self._add_geom(
                self.chassis,
                f"bumper_{side}",
                "box",
                (cx, cy, bottom + part_height / 2.0),
                (hx, hy, part_height / 2.0),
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
                fovy="56.2",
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

    def _build_range_sensors(self) -> None:
        for b in self.p["range_sensors"]:
            d = [float(v) for v in b["direction"]]
            norm = math.hypot(*d)
            body_name = b.get("body", "chassis")
            parent = self.bodies.get(body_name)
            if parent is None:
                raise ValueError(
                    f"range_sensor '{b['name']}' references unknown body '{body_name}'"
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
        preload = self.p["preload"]
        body_name = preload.get("body", "chassis")
        parent = self.bodies.get(body_name)
        if parent is None:
            raise ValueError(f"preload references unknown body '{body_name}'")
        if body_name != "wrist":
            raise ValueError(f"unsupported preload body '{body_name}'")

        positions = [
            tuple(float(v) for v in pt) for pt in preload["positions_m"]
        ]
        for i, pt in enumerate(positions):
            world_pt = self._claw_to_chassis(0.0, 0.0, 0.0, pt)
            min_gap, nearest_name = min(
                (s.distance(world_pt), s.name) for s in self.solids
            )
            if min_gap < self.coral_r - 1e-6:
                raise ValueError(
                    f"preload_{i} at {world_pt} is {min_gap:.4f} m from geom "
                    f"'{nearest_name}' (needs >= {self.coral_r:.4f} m)"
                )
            ET.SubElement(
                parent,
                "site",
                name=f"preload_{i}",
                type="sphere",
                pos=_nums(*pt),
                zaxis=_nums(*(float(v) for v in preload["axis"])),
                size=_num(self.coral_r),
                rgba="1 1 0 0.3",
                group="4",
            )

    def _claw_to_chassis(self, shoulder_rad, extension_m, wrist_rad, point):
        """A point of the wrist's frame in the chassis frame, at joint readings."""
        sh, ext, wr = self.p["shoulder"], self.p["extension"], self.p["wrist"]
        arm = shoulder_rad + float(sh["zero_offset_rad"])
        claw = arm + wrist_rad + float(wr["zero_offset_rad"])

        def turned(angle, x, z):
            # Axis (0, -1, 0) turns +X toward +Z.
            c, s = math.cos(angle), math.sin(angle)
            return x * c - z * s, x * s + z * c

        wx, wz = turned(
            arm, float(ext["base_length_m"]) + extension_m, -float(wr["drop_m"])
        )
        px, pz = turned(claw, point[0], point[2])
        return (
            float(sh["pivot_x_m"]) + wx + px,
            point[1],
            float(sh["pivot_z_m"]) + wz + pz,
        )

    def _verify_kinematic_poses(self) -> None:
        sh = self.p["shoulder"]
        ext = self.p["extension"]
        wr = self.p["wrist"]

        sh_min = float(sh["min_angle_rad"])
        sh_max = float(sh["max_angle_rad"])
        stroke = float(ext["stroke_m"])
        wr_min = float(wr["min_angle_rad"])
        wr_max = float(wr["max_angle_rad"])
        ee = self.p["end_effector"]
        coral_local = tuple(float(v) for v in ee["coral_hold_m"])
        algae_local = tuple(float(v) for v in ee["algae_hold_m"])

        chassis_solids = [s for s in self.solids if s.body == "chassis"]

        for pose_name, pose in self.p["kinematics"]["poses"].items():
            sh_q = float(pose["shoulder_rad"])
            ext_m = float(pose["extension_m"])
            wr_q = float(pose["wrist_rad"])
            if not (sh_min <= sh_q <= sh_max):
                raise ValueError(
                    f"pose {pose_name} shoulder_rad={sh_q} out of range [{sh_min}, {sh_max}]"
                )
            if not (0.0 <= ext_m <= stroke):
                raise ValueError(
                    f"pose {pose_name} extension_m={ext_m} out of range [0, {stroke}]"
                )
            if not (wr_min <= wr_q <= wr_max):
                raise ValueError(
                    f"pose {pose_name} wrist_rad={wr_q} out of range [{wr_min}, {wr_max}]"
                )

            wrist_pos = self._claw_to_chassis(sh_q, ext_m, wr_q, (0.0, 0.0, 0.0))

            def to_chassis(local_pt, sh_q=sh_q, ext_m=ext_m, wr_q=wr_q):
                return self._claw_to_chassis(sh_q, ext_m, wr_q, local_pt)

            coral_w = to_chassis(coral_local)
            algae_w = to_chassis(algae_local)

            for label, z_val in (
                ("wrist_pivot", wrist_pos[2]),
                ("coral_hold", coral_w[2]),
            ):
                if z_val <= _MIN_FLOOR_CLEARANCE_M:
                    raise ValueError(
                        f"pose {pose_name}: {label} z={z_val:.4f} m hits floor"
                    )

            wrist_gap = min(s.distance(wrist_pos) for s in chassis_solids)
            if wrist_gap < _MIN_WRIST_CHASSIS_CLEARANCE_M:
                raise ValueError(
                    f"pose {pose_name}: wrist_pivot gap {wrist_gap:.4f} m "
                    f"< {_MIN_WRIST_CHASSIS_CLEARANCE_M:.4f} m"
                )

            if "ALGAE" not in pose_name:
                coral_gap = min(s.distance(coral_w) for s in chassis_solids)
                if coral_gap < self.coral_r - 1e-6:
                    raise ValueError(
                        f"pose {pose_name}: coral_hold gap {coral_gap:.4f} m "
                        f"< {self.coral_r:.4f} m"
                    )
            else:
                algae_gap = min(s.distance(algae_w) for s in chassis_solids)
                if algae_gap < self.algae_r - _ALGAE_SQUEEZE_M:
                    raise ValueError(
                        f"pose {pose_name}: algae_hold gap {algae_gap:.4f} m "
                        f"< {self.algae_r:.4f} m"
                    )

    def _add_viz_joints(self) -> None:
        wheel_rad_per_m = 1.0 / float(self.p["swerve"]["wheel_radius_m"])
        viz_bindings = [
            ("shoulder_hinge", "shoulder/state/angle_rad position_rad 1.0"),
            ("extension_carriage_slide", "extension/state/length_m position_m 1.0"),
            ("extension_stage1_slide", "extension/state/length_m position_m 0.5"),
            ("wrist_hinge", "wrist/state/angle_rad position_rad 1.0"),
            # Inverted motors: positive velocity turns the joint backwards.
            ("intake_top_hinge", "end_effector/state/top_velocity_rps velocity_rps -1.0"),
            ("intake_top_upper_hinge", "end_effector/state/top_velocity_rps velocity_rps -1.0"),
            ("intake_left_hinge", "end_effector/state/left_velocity_rps velocity_rps 1.0"),
            ("intake_right_hinge", "end_effector/state/right_velocity_rps velocity_rps -1.0"),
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
        _mechanisms.build_spectre_arm_and_claw(self)
        self._build_cameras()
        self._build_range_sensors()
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
        help="Exit non-zero if --out differs from generated XML.",
    )
    args = parser.parse_args(argv)
    expected = generate_xml(args.parameters)
    if args.check:
        actual = args.out.read_text(encoding="utf-8") if args.out.exists() else ""
        if actual != expected:
            diff = difflib.unified_diff(
                actual.splitlines(keepends=True),
                expected.splitlines(keepends=True),
                fromfile=str(args.out),
                tofile="generated",
            )
            sys.stderr.writelines(diff)
            return 1
        return 0
    args.out.write_text(expected, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
