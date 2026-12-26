#!/usr/bin/env python3
"""Dresses the simulated robot's joints in Team 2910's own CAD, for Studio.

Takes the joint tree of `robot.glb` (from `robot.xml`) and replaces its boxes and
cylinders with the parts of 2910's Onshape export, simplified, each on the joint
that moves it. It is for looking at only: the physics is `robot.xml`.

The export is some 400 MB and not kept here, so this is run by hand, outside Bazel:

    pip install numpy meshoptimizer
    M=main_processor/configuration/mujoco
    python3 $M/robot_cad_glb.py --cad 2025_2910_Singleton.glb \\
        --robot $M/robot.glb --parameters $M/robot_params.toml \\
        --out $M/robot_cad.glb

Run it again after `robot.glb`'s joints change; `robot_cad_glb_test` says when.
"""

from __future__ import annotations

import argparse
import collections
from collections.abc import Iterator
import dataclasses
import json
import math
import mmap
import pathlib
import re
import struct
import tomllib

import meshoptimizer
import numpy as np

_GLB_MAGIC = b"glTF"
_GLB_VERSION = 2
_CHUNK_JSON = b"JSON"
_CHUNK_BIN = b"BIN\0"
_TRIANGLES = 4
_ARRAY_BUFFER = 34962
_ELEMENT_ARRAY_BUFFER = 34963
_BYTE = 5120
_UNSIGNED_SHORT = 5123
_UNSIGNED_INT = 5125
_DTYPES = {5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
_WIDTHS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}
_UINT16_MAX = 65535
_INT8_MAX = 127
_DEFAULT_COLOUR = (1.0, 1.0, 1.0, 1.0)

# Parts too small to see at Studio's viewing distance, by their longest side, and
# those that are no part of the robot.
_MIN_PART_M = 0.012
_HARDWARE = re.compile(
    r"origin cube|screw|bolt|\bnut\b|washer|rivet|shim|\bpca\b|91251a|91255a|97763a|90377a|9(0|1|2|3|4|5|6|7|8)\d{3}a\d{3}",
    re.IGNORECASE,
)
# How far a simplified surface may stray from the CAD's. Wheels and gears are what one
# looks at, and their round outlines show it first.
_ROUND = re.compile(r"wheel|tread|gear|pulley|sprocket", re.IGNORECASE)
_ROUND_ERROR_M = 1e-4
_ERROR_M = 5e-4
# Motors and electronics carry engraving and insides that cost more than every wheel
# together: past this many triangles a part gives up accuracy, step by step.
_MAX_TRIANGLES = 4000
_COARSER = 2.0
_COARSEST_ERROR_M = 4e-3
# Points closer than this are one, which mends the export's split edges.
_WELD_M = 1e-5
# A corner takes the CAD's normal there that is nearest its new face's, if within
# 60 deg; else the face's own.
_MIN_NORMAL_COS = 0.5
_NORMAL_STEPS = 127
_MIN_SPAN_M = 1e-5

# The CAD's x is lateral, its -y forward and its z up.
_CAD_TO_ROBOT = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
_WRIST_SHAFT = "53-01-03"
_SHOULDER_AXLE = "61-01-32"
_WHEEL_TREAD = "Tread, Blue Nitrile"
_ROLLS = re.compile(r"^(Tread, |Wheel, SDS|Bevel Gear, 4515|Bearing, R8ZZ)")
_STEERS = re.compile(
    r"^(Wheel Mount|MK4 Wheel Spacer|Bearing, R6ZZ|MK3 Base Pulley|MK3 Center Column)"
)
_COMPLIANT_WHEEL = "4IN Compliant Wheel"
_ROLLER_PARTS_WITHIN_M = 0.004

_STAGES = {
    "Stage 0": ("shoulder_hinge", 0.0),
    "Stage 1": ("extension_stage1_slide", 0.5),
    "Stage 2": ("extension_carriage_slide", 1.0),
}


@dataclasses.dataclass(frozen=True)
class Part:
    name: str
    path: str
    mesh: int
    to_robot: np.ndarray  # 4x4, mesh to robot frame as drawn


class Glb:
    """A binary glTF file, its accessors read in place."""

    def __init__(self, path: pathlib.Path) -> None:
        with path.open("rb") as file:
            self._map = mmap.mmap(file.fileno(), 0, access=mmap.ACCESS_READ)
        if self._map[:4] != _GLB_MAGIC:
            raise ValueError(f"{path} is not a GLB")
        length = struct.unpack_from("<I", self._map, 12)[0]
        self.json = json.loads(self._map[20 : 20 + length])
        self._bin = 20 + length + 8

    def accessor(self, index: int) -> np.ndarray:
        spec = self.json["accessors"][index]
        view = self.json["bufferViews"][spec["bufferView"]]
        dtype = np.dtype(_DTYPES[spec["componentType"]])
        width = _WIDTHS[spec["type"]]
        if view.get("byteStride", dtype.itemsize * width) != dtype.itemsize * width:
            raise ValueError("interleaved vertex data is not supported")
        offset = self._bin + view.get("byteOffset", 0) + spec.get("byteOffset", 0)
        return np.frombuffer(
            self._map, dtype, spec["count"] * width, offset
        ).reshape(-1, width)

    def triangles(
        self, mesh: int
    ) -> list[tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, ...]]]:
        """A mesh's (vertices, normals, faces, colour), one of each colour.

        The export has every face of a solid as a primitive of its own.
        """
        groups: dict = {}
        for vertices, normals, faces, colour in self._primitives(mesh):
            points, facing, kept = groups.setdefault(colour, ([], [], []))
            kept.append(faces + sum(len(v) for v in points))
            points.append(vertices)
            facing.append(normals)
        return [
            (np.vstack(v), np.vstack(n), np.vstack(f), c)
            for c, (v, n, f) in groups.items()
        ]

    def _primitives(
        self, mesh: int
    ) -> Iterator[tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, ...]]]:
        for primitive in self.json["meshes"][mesh]["primitives"]:
            if primitive.get("mode", _TRIANGLES) != _TRIANGLES:
                continue
            vertices = self.accessor(primitive["attributes"]["POSITION"])
            faces = (
                self.accessor(primitive["indices"])
                if "indices" in primitive
                else np.arange(len(vertices))
            )
            material = primitive.get("material")
            colour = _DEFAULT_COLOUR
            if material is not None:
                pbr = self.json["materials"][material].get("pbrMetallicRoughness", {})
                colour = tuple(pbr.get("baseColorFactor", _DEFAULT_COLOUR))
            yield (
                vertices.astype(np.float64),
                self.accessor(primitive["attributes"]["NORMAL"]).astype(np.float64),
                faces.reshape(-1, 3).astype(np.int64),
                colour,
            )


def _node_matrix(node: dict) -> np.ndarray:
    if "matrix" in node:
        return np.array(node["matrix"], dtype=np.float64).reshape(4, 4).T
    matrix = np.eye(4)
    x, y, z, w = node.get("rotation", (0.0, 0.0, 0.0, 1.0))
    matrix[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    matrix[:3, :3] *= np.array(node.get("scale", (1.0, 1.0, 1.0)))
    matrix[:3, 3] = node.get("translation", (0.0, 0.0, 0.0))
    return matrix


def cad_parts(cad: Glb) -> list[Part]:
    """Every solid of the export, by assembly path, in the robot's frame."""
    nodes = cad.json["nodes"]
    children = {c for node in nodes for c in node.get("children", ())}
    scene = cad.json.get("scenes", [{}])[cad.json.get("scene", 0)]
    roots = scene.get("nodes", [i for i in range(len(nodes)) if i not in children])
    to_robot = np.eye(4)
    to_robot[:3, :3] = _CAD_TO_ROBOT
    parts = []
    stack = [(root, to_robot, "") for root in roots]
    while stack:
        index, parent, path = stack.pop()
        node = nodes[index]
        matrix = parent @ _node_matrix(node)
        name = node.get("name", "").strip()
        if "mesh" in node:
            parts.append(Part(name, path, node["mesh"], matrix))
        for child in node.get("children", ()):
            stack.append((child, matrix, f"{path}/{name}"))
    return parts


def _rotation(axis: int, angle_rad: float) -> np.ndarray:
    """Right-handed rotation about y (1) or z (2)."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    matrix = np.eye(4)
    if axis == 1:
        matrix[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    else:
        matrix[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    return matrix


def _shift(offset: np.ndarray) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, 3] = offset
    return matrix


class Dresser:
    """Decides which joint each part rides on, and where it sits on it."""

    def __init__(self, cad: Glb, robot: Glb, parameters: dict) -> None:
        self._cad = cad
        self.parts = cad_parts(cad)
        self.origins: dict[str, np.ndarray] = {}
        nodes = robot.json["nodes"]
        root = robot.json["scenes"][robot.json.get("scene", 0)]["nodes"][0]

        def walk(index: int, origin: np.ndarray) -> None:
            for child in nodes[index].get("children", ()):
                node = nodes[child]
                if "talos_joint" not in node.get("extras", {}):
                    continue
                # Joint frames are parallel to the robot's with every joint at zero.
                if not np.allclose(node.get("rotation", (0, 0, 0, 1)), (0, 0, 0, 1)):
                    raise ValueError(f"joint {node['name']} has a turned frame")
                here = origin + np.array(node.get("translation", (0, 0, 0)))
                self.origins[node["name"]] = here
                walk(child, here)

        walk(root, np.zeros(3))
        shoulder_zero_rad = parameters["shoulder"]["zero_offset_rad"]
        claw_zero_rad = shoulder_zero_rad + parameters["wrist"]["zero_offset_rad"]
        # Heads and spacers put the parts' own middles off the robot's.
        pivot = self._centre(self._one(_SHOULDER_AXLE)) * np.array([1.0, 0.0, 1.0])
        wrist = self._centre(self._one(_WRIST_SHAFT)) * np.array([1.0, 0.0, 1.0])

        # The arm is drawn level; its joints at zero leave it a little below that.
        self._arm = (
            _shift(self.origins["shoulder_hinge"])
            @ _rotation(1, -shoulder_zero_rad)
            @ _shift(-pivot)
        )
        along = np.array(
            [math.cos(shoulder_zero_rad), 0.0, math.sin(shoulder_zero_rad)]
        )
        drawn_wrist = (self._arm @ np.append(wrist, 1.0))[:3]
        self._extended = along * float(
            along @ (self.origins["wrist_hinge"] - drawn_wrist)
        )

        # The claw is drawn stowed, folded back over the arm with its roof to the
        # rear: its wheel shafts give its own up axis.
        wheel = next(p for p in self.parts if p.name.startswith(_COMPLIANT_WHEEL))
        up = self._thin_axis(wheel)
        up = up if up[0] < 0.0 else -up
        drawn_rad = math.atan2(up[0], up[2])
        self._claw = (
            _shift(self.origins["wrist_hinge"])
            @ _rotation(1, -claw_zero_rad - drawn_rad)
            @ _shift(-wrist)
        )
        self._modules = self._swerve_modules()

    def _one(self, name: str) -> Part:
        return next(p for p in self.parts if p.name == name)

    def _points(self, part: Part) -> np.ndarray:
        points = np.vstack([v for v, _, _, _ in self._cad.triangles(part.mesh)])
        return points @ part.to_robot[:3, :3].T + part.to_robot[:3, 3]

    def _centre(self, part: Part) -> np.ndarray:
        points = self._points(part)
        return 0.5 * (points.min(axis=0) + points.max(axis=0))

    def _thin_axis(self, part: Part) -> np.ndarray:
        """The axle direction of a wheel: the axis its points spread least along."""
        points = self._points(part)
        _, _, axes = np.linalg.svd(points - points.mean(axis=0), full_matrices=False)
        return axes[2]

    def _swerve_modules(self) -> list[tuple[str, np.ndarray, np.ndarray]]:
        modules = []
        for part in self.parts:
            if not part.name.startswith(_WHEEL_TREAD):
                continue
            centre = self._centre(part)
            axle = self._thin_axis(part)
            axle = axle if axle[1] > 0.0 else -axle
            corner = ("front" if centre[0] > 0.0 else "back") + (
                "_left" if centre[1] > 0.0 else "_right"
            )
            straight = (
                _shift(self.origins[f"{corner}_steer_joint"])
                @ _rotation(2, math.atan2(axle[0], axle[1]))
                @ _shift(-centre)
            )
            modules.append((corner, centre, straight))
        return modules

    def place(self, part: Part) -> tuple[str, np.ndarray]:
        """The joint a part rides on ("" for the chassis) and its rest placement."""
        if "Intake & Wrist" in part.path:
            centre = (self._claw @ np.append(self._centre(part), 1.0))[:3]
            for joint, axes in (
                ("intake_left_hinge", (0, 1)),
                ("intake_right_hinge", (0, 1)),
                ("intake_top_hinge", (0, 2)),
                ("intake_top_upper_hinge", (0, 2)),
            ):
                offset = (centre - self.origins[joint])[list(axes)]
                if axes == (0, 1):
                    # The shaft leans with the claw: follow it to this height.
                    lean = math.tan(self._claw_lean_rad)
                    offset[0] -= lean * (centre - self.origins[joint])[2]
                if np.hypot(*offset) < _ROLLER_PARTS_WITHIN_M:
                    return joint, self._claw
            return "wrist_hinge", self._claw
        for stage, (joint, share) in _STAGES.items():
            if stage in part.path:
                return joint, _shift(share * self._extended) @ self._arm
        if "Swerve Module" in part.path:
            rolls, steers = _ROLLS.match(part.name), _STEERS.match(part.name)
            if rolls or steers:
                centre = self._centre(part)
                corner, _, straight = min(
                    self._modules, key=lambda m: float(np.hypot(*(centre - m[1])[:2]))
                )
                kind = "drive" if rolls else "steer"
                return f"{corner}_{kind}_joint", straight
        return "", np.eye(4)

    @property
    def _claw_lean_rad(self) -> float:
        axis = self._claw[:3, :3] @ self._thin_axis(
            next(p for p in self.parts if p.name.startswith(_COMPLIANT_WHEEL))
        )
        return math.atan2(axis[0], axis[2]) if axis[2] > 0 else math.atan2(-axis[0], -axis[2])


def _rows(keys: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    unique, first, inverse = np.unique(
        keys, axis=0, return_index=True, return_inverse=True
    )
    return unique, first, inverse.reshape(-1)


def _face_normals(points: np.ndarray, faces: np.ndarray) -> np.ndarray:
    a, b, c = (points[faces[:, i]] for i in range(3))
    normals = np.cross(b - a, c - a)
    length = np.linalg.norm(normals, axis=1, keepdims=True)
    return normals / np.maximum(length, np.finfo(float).tiny)


def _corner_normals(
    points: np.ndarray, faces: np.ndarray, at: np.ndarray, normals: np.ndarray
) -> np.ndarray:
    """A normal for each corner of `faces`, from the CAD's `normals` at points `at`."""
    own = np.repeat(_face_normals(points, faces), 3, axis=0)
    order = np.argsort(at, kind="stable")
    at, normals = at[order], normals[order]
    corner = faces.reshape(-1)
    first = np.searchsorted(at, corner, side="left")
    count = np.searchsorted(at, corner, side="right") - first
    best, chosen = np.full(len(corner), _MIN_NORMAL_COS), own.copy()
    for i in range(int(count.max())):
        live = np.flatnonzero(count > i)
        candidate = normals[first[live] + i]
        # The export's faces are wound either way; its normals are not to be trusted
        # more than that.
        fit = np.einsum("ij,ij->i", candidate, own[live])
        better = np.abs(fit) > best[live]
        best[live[better]] = np.abs(fit)[better]
        chosen[live[better]] = candidate[better] * np.sign(fit[better])[:, None]
    return chosen


def _simplified(
    vertices: np.ndarray, normals: np.ndarray, faces: np.ndarray, error_m: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The same shape to within `error_m`, with the CAD's own normals."""
    keys, _, at = _rows(np.round(vertices / _WELD_M).astype(np.int64))
    points, kept = keys * _WELD_M, at[faces]
    kept = kept[
        (kept[:, 0] != kept[:, 1])
        & (kept[:, 1] != kept[:, 2])
        & (kept[:, 0] != kept[:, 2])
    ]
    if not len(kept):
        return points[:0], normals[:0], kept
    indices = np.zeros(kept.size, dtype=np.uint32)
    while True:
        count = meshoptimizer.simplify(
            indices,
            kept.astype(np.uint32).reshape(-1),
            points.astype(np.float32),
            target_index_count=0,
            target_error=error_m,
            options=meshoptimizer.SIMPLIFY_ERROR_ABSOLUTE
            | meshoptimizer.SIMPLIFY_PRUNE,
        )
        if count <= 3 * _MAX_TRIANGLES or error_m * _COARSER > _COARSEST_ERROR_M:
            break
        error_m *= _COARSER
    faces = indices[:count].reshape(-1, 3).astype(np.int64)
    if not len(faces):
        return points[:0], normals[:0], faces
    facing = _corner_normals(points, faces, at, normals)
    corner = faces.reshape(-1)
    steps = np.round(facing * _NORMAL_STEPS).astype(np.int64)
    _, first, inverse = _rows(np.column_stack([corner, steps]))
    return points[corner[first]], facing[first], inverse.reshape(-1, 3)


def _linear(colour: tuple[float, ...]) -> list[float]:
    """glTF wants linear light; Onshape writes the sRGB values one picks there."""
    rgb = np.array(colour[:3])
    linear = np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)
    return [*np.round(linear, 4).tolist(), colour[3]]


class Writer:
    """Accumulates buffers for the output GLB."""

    def __init__(self) -> None:
        self.blob = bytearray()
        self.views: list[dict] = []
        self.accessors: list[dict] = []

    def _add(self, data: np.ndarray, target: int, stride: int | None) -> int:
        self.blob.extend(b"\0" * (-len(self.blob) % 4))
        view = {
            "buffer": 0,
            "byteOffset": len(self.blob),
            "byteLength": data.nbytes,
            "target": target,
        }
        if stride:
            view["byteStride"] = stride
        self.blob.extend(data.tobytes())
        self.views.append(view)
        return len(self.views) - 1

    def positions(self, grid: np.ndarray) -> int:
        """Positions in 1/65535ths of the mesh's bounding box, padded to 8 bytes."""
        padded = np.zeros((len(grid), 4), dtype="<u2")
        padded[:, :3] = grid
        self.accessors.append(
            {
                "bufferView": self._add(padded, _ARRAY_BUFFER, padded.itemsize * 4),
                "componentType": _UNSIGNED_SHORT,
                "normalized": True,
                "count": len(grid),
                "type": "VEC3",
                "min": grid.min(axis=0).tolist(),
                "max": grid.max(axis=0).tolist(),
            }
        )
        return len(self.accessors) - 1

    def normals(self, normals: np.ndarray) -> int:
        """Unit normals in 1/127ths, padded to 4 bytes."""
        padded = np.zeros((len(normals), 4), dtype="i1")
        padded[:, :3] = np.round(normals * _INT8_MAX)
        self.accessors.append(
            {
                "bufferView": self._add(padded, _ARRAY_BUFFER, 4),
                "componentType": _BYTE,
                "normalized": True,
                "count": len(normals),
                "type": "VEC3",
            }
        )
        return len(self.accessors) - 1

    def indices(self, faces: np.ndarray, vertex_count: int) -> int:
        small = vertex_count < _UINT16_MAX
        flat = faces.reshape(-1).astype("<u2" if small else "<u4")
        self.accessors.append(
            {
                "bufferView": self._add(flat, _ELEMENT_ARRAY_BUFFER, None),
                "componentType": _UNSIGNED_SHORT if small else _UNSIGNED_INT,
                "count": len(flat),
                "type": "SCALAR",
            }
        )
        return len(self.accessors) - 1


def dress(cad: Glb, robot: Glb, parameters: dict) -> bytes:
    dresser = Dresser(cad, robot, parameters)
    # joint -> colour -> [(vertices, normals, faces)]
    bodies: dict = collections.defaultdict(lambda: collections.defaultdict(list))
    for part in dresser.parts:
        if _HARDWARE.search(part.name):
            continue
        extent = np.ptp(dresser._points(part), axis=0)
        if extent.max() < _MIN_PART_M:
            continue
        joint, placement = dresser.place(part)
        matrix = placement @ part.to_robot
        matrix = _shift(-dresser.origins.get(joint, np.zeros(3))) @ matrix
        scale = float(np.linalg.norm(part.to_robot[:3, 0]))
        error_m = _ROUND_ERROR_M if _ROUND.search(part.name) else _ERROR_M
        for vertices, normals, faces, colour in cad.triangles(part.mesh):
            points, facing, kept = _simplified(
                vertices, normals, faces, error_m / scale
            )
            if len(kept):
                points = points @ matrix[:3, :3].T + matrix[:3, 3]
                facing = facing @ matrix[:3, :3].T
                length = np.linalg.norm(facing, axis=1, keepdims=True)
                facing = facing / np.maximum(length, _MIN_SPAN_M)
                bodies[joint][colour].append((points, facing, kept))

    writer = Writer()
    materials: list[dict] = []
    material_of: dict[tuple[float, ...], int] = {}
    meshes: list[dict] = []
    # The joint tree, without the meshes it came with.
    source = robot.json["nodes"]
    nodes: list[dict] = []

    def body_node(joint: str) -> int | None:
        colours = bodies.pop(joint, None)
        if not colours:
            return None
        everything = np.vstack([v for group in colours.values() for v, _, _ in group])
        low = everything.min(axis=0)
        # The same along every axis, or it would turn the normals.
        span = max(float(np.ptp(everything, axis=0).max()), _MIN_SPAN_M)
        primitives = []
        for colour in sorted(colours):
            if colour not in material_of:
                material_of[colour] = len(materials)
                materials.append(
                    {
                        "doubleSided": True,
                        "pbrMetallicRoughness": {
                            "baseColorFactor": _linear(colour),
                            "metallicFactor": 0.0,
                            "roughnessFactor": 0.7,
                        },
                    }
                )
            points, facing, faces, base = [], [], [], 0
            for vertices, normals, kept in colours[colour]:
                points.append(vertices)
                facing.append(normals)
                faces.append(kept + base)
                base += len(vertices)
            grid = np.round((np.vstack(points) - low) / span * _UINT16_MAX)
            triangles = np.vstack(faces)
            primitives.append(
                {
                    "attributes": {
                        "POSITION": writer.positions(grid.astype("<u2")),
                        "NORMAL": writer.normals(np.vstack(facing)),
                    },
                    "indices": writer.indices(triangles, len(grid)),
                    "material": material_of[colour],
                }
            )
        name = f"cad_{joint or 'chassis'}"
        meshes.append({"name": name, "primitives": primitives})
        nodes.append(
            {
                "name": name,
                "mesh": len(meshes) - 1,
                "translation": low.tolist(),
                "scale": [span, span, span],
            }
        )
        return len(nodes) - 1

    def copy(index: int, joint: str) -> int:
        node = {
            k: v for k, v in source[index].items() if k not in ("mesh", "children")
        }
        nodes.append(node)
        here = len(nodes) - 1
        children = [body_node(joint)]
        for child in source[index].get("children", ()):
            if "talos_joint" in source[child].get("extras", {}):
                children.append(copy(child, source[child]["name"]))
        node["children"] = [c for c in children if c is not None]
        return here

    root = copy(robot.json["scenes"][robot.json.get("scene", 0)]["nodes"][0], "")
    if bodies:
        raise ValueError(f"no joint for {sorted(bodies)}")
    document = {
        "asset": {
            "version": "2.0",
            "generator": "robot_cad_glb.py",
            "copyright": "Robot CAD by FRC Team 2910, Jack in the Bot",
        },
        "extensionsUsed": ["KHR_mesh_quantization"],
        "extensionsRequired": ["KHR_mesh_quantization"],
        "scene": 0,
        "scenes": [{"nodes": [root]}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": writer.accessors,
        "bufferViews": writer.views,
        "buffers": [{"byteLength": len(writer.blob)}],
    }
    text = json.dumps(document, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    blob = bytes(writer.blob) + b"\0" * (-len(writer.blob) % 4)
    total = 12 + 8 + len(text) + 8 + len(blob)
    return b"".join(
        (
            _GLB_MAGIC,
            struct.pack("<II", _GLB_VERSION, total),
            struct.pack("<I", len(text)),
            _CHUNK_JSON,
            text,
            struct.pack("<I", len(blob)),
            _CHUNK_BIN,
            blob,
        )
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", maxsplit=1)[0])
    parser.add_argument("--cad", type=pathlib.Path, required=True)
    parser.add_argument("--robot", type=pathlib.Path, required=True)
    parser.add_argument("--parameters", type=pathlib.Path, required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    args = parser.parse_args()
    parameters = tomllib.loads(args.parameters.read_text(encoding="utf-8"))
    args.out.write_bytes(dress(Glb(args.cad), Glb(args.robot), parameters))


if __name__ == "__main__":
    main()
