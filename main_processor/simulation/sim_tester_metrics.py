"""Pure metric parsing and wire decoding for the live 2025 REEFSCAPE Sim Tester.

Standard library only; zero subprocesses, zero sockets, and zero wall-clock
dependencies so fast unit tests verify every parser and decoder hermetically.

REQ-R4, REQ-DEV-05, REQ-DEV-37, REQ-DEV-38, REQ-DEV-43, REQ-DEV-57, REQ-SAFE-33,
REQ-SAFE-49.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
import json
import math
import re
import struct
from typing import Any

# --- Protocol constants (RFC 6455, glTF 2.0, Studio PCS1 / PCS2) ------------

GLB_MAGIC_BYTES = b"glTF"
GLB_MIN_HEADER_BYTES = 12
WS_OPCODE_TEXT = 0x1
WS_OPCODE_BINARY = 0x2
WS_OPCODE_CLOSE = 0x8
WS_OPCODE_PING = 0x9
WS_OPCODE_PONG = 0xA
WS_FIN_BIT = 0x80
WS_MASK_BIT = 0x80
WS_OPCODE_MASK = 0x0F
WS_LEN_MASK = 0x7F
WS_LEN_16_MARKER = 126
WS_LEN_64_MARKER = 127
WS_MIN_HEADER_BYTES = 2
WS_EXT_LEN_16_BYTES = 2
WS_EXT_LEN_64_BYTES = 8

PCS1_MAGIC_BYTES = b"PCS1"
PCS2_MAGIC_BYTES = b"PCS2"
PCS_HEADER_BYTES = 24
PCS1_RECORD_BYTES = 16
PCS2_CLASS_BYTES = 16
PCS2_RECORD_BYTES = 24
PCS_KEYFRAME_FLAG = 0x01
PCS_IN_PLAY_FLAG = 0x01
PIECE_SHAPE_SPHERE = 0
PIECE_SHAPE_CYLINDER = 1
PIECE_SHAPE_TUBE = 2
CORAL_PIECE_SHAPES = frozenset({PIECE_SHAPE_CYLINDER, PIECE_SHAPE_TUBE})
QUAT_QUANT_SCALE = 32767.0

PIECE_MOVE_THRESHOLD_MM = 50
AUTO_ARM_LOOKBACK_MS = 50.0
AUTO_ARM_WINDOW_EPS_MS = 5.0
_P50_QUANTILE = 0.50
_P95_QUANTILE = 0.95
_MS_PER_S = 1000.0

_BARE_KEY_RE = re.compile(r"\b([A-Za-z_]\w*)\s*:")
_BARE_ENUM_RE = re.compile(
    r":\s*(?!(?:true|false|null)\b)([A-Za-z_]\w*)(?=\s*[,}\]])"
)
_CLOCK_SUMMARY_RE = re.compile(
    r"stepped_s=(?P<stepped>[0-9]+(?:\.[0-9]+)?)\s+"
    r"dropped_s=(?P<dropped>[0-9]+(?:\.[0-9]+)?)\s+"
    r"dropped_ticks=(?P<ticks>[0-9]+)"
)
_GATEWAY_FINISH_RE = re.compile(
    r"mujoco_gateway:\s+stepped_s=(?P<stepped>[0-9]+(?:\.[0-9]+)?)\s+"
    r"dropped_s=(?P<dropped>[0-9]+(?:\.[0-9]+)?)\s+"
    r"dropped_ticks=(?P<ticks>[0-9]+)\s+"
    r"overspeed_excursions=(?P<overspeed>[0-9]+)\s+"
    r"period=(?P<period>\S+)\s+"
    r"blue_points=(?P<blue>[0-9]+)\s+"
    r"red_points=(?P<red>[0-9]+)\s+"
    r"shots=(?P<shots>[0-9]+)"
)
_FATAL_MUJOCO_PATTERNS = (
    re.compile(r"\bmjWARN_CONTACTFULL\b"),
    re.compile(r"\bmjWARN_CNSTRFULL\b"),
    re.compile(r"\bmjWARN_BADQPOS\b"),
    re.compile(r"\bmjWARN_BADQVEL\b"),
    re.compile(r"\bmjWARN_BADQACC\b"),
    re.compile(r"\bmjWARN_BADCTRL\b"),
    re.compile(r"mujoco_gateway:\s+the world failed"),
    re.compile(r"mujoco plant:\s+MuJoCo error"),
)
_DILATION_LINE_MARKER = "time dilation"


@dataclass(frozen=True)
class SimGatewayLogMetrics:
    """Parsed real-time pacing, match counters, and warnings from gateway log."""

    has_clock_summary: bool
    stepped_s: float
    dropped_s: float
    dropped_ticks: int
    realtime_ratio: float
    dilation_report_count: int
    overspeed_excursions: int
    blue_points_count: int
    red_points_count: int
    shots_count: int
    fatal_warnings: tuple[str, ...]


@dataclass(frozen=True)
class HwStateCadenceMetrics:
    """Inter-message dt statistics for `/hw/state` samples in a window."""

    sample_count: int
    interval_count: int
    median_dt_ms: float
    p95_dt_ms: float
    max_dt_ms: float
    effective_hz: float
    monotonic: bool


@dataclass(frozen=True)
class ChassisMetrics:
    """6-DoF chassis motion and stability metrics extracted from `.tlog`."""

    sample_count: int
    all_finite: bool
    peak_linear_speed_mps: float
    peak_forward_speed_mps: float
    peak_strafe_speed_mps: float
    peak_yaw_rate_radps: float
    max_abs_roll_rad: float
    max_abs_pitch_rad: float
    settled_max_speed_mps: float
    settled_sample_count: int
    max_x_m: float
    min_x_m: float
    max_y_m: float
    min_y_m: float


@dataclass(frozen=True)
class PieceClassInfo:
    """Decoded Studio `PCS2` piece class descriptor."""

    shape: int
    radius_m: float
    half_length_m: float
    rgba_mask: int


@dataclass(frozen=True)
class PieceRecord:
    """One decoded `PCS1` or `PCS2` piece record."""

    index: int
    in_play: bool
    class_id: int
    x_mm: int
    y_mm: int
    z_mm: int
    quat_wxyz: tuple[float, float, float, float]


@dataclass(frozen=True)
class PiecesFrame:
    """Decoded Studio bridge `PCS1` or `PCS2` binary game-pieces message."""

    is_v2: bool
    is_keyframe: bool
    classes_count: int
    pieces_count: int
    radius_m: float
    sample_time_ns: int
    classes: tuple[PieceClassInfo, ...]
    records: tuple[PieceRecord, ...]


@dataclass
class PiecesTracker:
    """Tracks `PCS1`/`PCS2` classes, orientations, and peak piece motion."""

    pieces_count: int = 0
    radius_m: float = 0.0
    keyframes_seen: int = 0
    deltas_seen: int = 0
    v2_frames_seen: int = 0
    classes: tuple[PieceClassInfo, ...] = ()
    class_ids: dict[int, int] = field(default_factory=dict)
    quats_wxyz: dict[int, tuple[float, float, float, float]] = field(default_factory=dict)
    initial_mm: dict[int, tuple[int, int, int]] = field(default_factory=dict)
    latest_mm: dict[int, tuple[int, int, int]] = field(default_factory=dict)
    max_disp_mm: dict[int, float] = field(default_factory=dict)

    def ingest(self, frame: PiecesFrame) -> None:
        self.pieces_count = frame.pieces_count
        self.radius_m = frame.radius_m
        if frame.is_v2:
            self.v2_frames_seen += 1
        if frame.is_keyframe:
            self.keyframes_seen += 1
            if frame.classes:
                self.classes = frame.classes
        else:
            self.deltas_seen += 1
        for rec in frame.records:
            pos = (rec.x_mm, rec.y_mm, rec.z_mm)
            self.class_ids[rec.index] = rec.class_id
            self.quats_wxyz[rec.index] = rec.quat_wxyz
            if rec.index not in self.initial_mm:
                self.initial_mm[rec.index] = pos
                self.max_disp_mm[rec.index] = 0.0
            else:
                x0, y0, z0 = self.initial_mm[rec.index]
                disp = math.sqrt(
                    (rec.x_mm - x0) ** 2
                    + (rec.y_mm - y0) ** 2
                    + (rec.z_mm - z0) ** 2
                )
                if disp > self.max_disp_mm[rec.index]:
                    self.max_disp_mm[rec.index] = disp
            self.latest_mm[rec.index] = pos

    def has_dual_coral_and_algae_classes(self) -> bool:
        shapes = {cls.shape for cls in self.classes}
        return (
            self.v2_frames_seen > 0
            and PIECE_SHAPE_SPHERE in shapes
            and bool(shapes & CORAL_PIECE_SHAPES)
        )

    def moved_count(
        self,
        min_disp_mm: float = PIECE_MOVE_THRESHOLD_MM,
        *,
        shape: int | frozenset[int] | None = None,
    ) -> int:
        allowed_shapes = (
            shape
            if isinstance(shape, frozenset)
            else (frozenset({shape}) if shape is not None else None)
        )
        total = 0
        for idx, disp in self.max_disp_mm.items():
            if disp < min_disp_mm:
                continue
            if allowed_shapes is not None:
                cid = self.class_ids.get(idx, 0)
                if cid >= len(self.classes) or self.classes[cid].shape not in allowed_shapes:
                    continue
            total += 1
        return total

    def max_displacement_mm(self) -> float:
        return max(self.max_disp_mm.values(), default=0.0)


@dataclass(frozen=True)
class ProcessHealthSummary:
    """Aggregated launcher + manifest health invariants for a session."""

    launcher_rc: int
    node_count: int
    nonzero_exit_nodes: tuple[str, ...]
    recorder_failed_nodes: tuple[str, ...]
    restarted_nodes: tuple[str, ...]

    @property
    def healthy(self) -> bool:
        return (
            self.launcher_rc == 0
            and self.node_count > 0
            and not self.nonzero_exit_nodes
            and not self.recorder_failed_nodes
            and not self.restarted_nodes
        )


@dataclass(frozen=True)
class ReefscapeAutoRunMetrics:
    """Completion, pose displacement, and scoring metrics for one AUTO routine."""

    routine_name: str
    all_finite: bool
    completed_to_hold: bool
    completion_time_s: float
    aborted: bool
    final_phase: str
    routine_index_unchanged: bool
    observed_routine_indices: tuple[int, ...]
    blue_points_count: int
    max_displacement_m: float
    end_x_m: float
    end_y_m: float
    end_yaw_rad: float
    superstructure_goals_seen: tuple[str, ...]


def decode_flatbuffer_struct(text: str) -> Any:
    """Parse `log_dump`'s reflection-decoded struct text, including bare enums."""
    quoted_keys = _BARE_KEY_RE.sub(r'"\1":', text)
    quoted_enums = _BARE_ENUM_RE.sub(r': "\1"', quoted_keys)
    return json.loads(quoted_enums)


def percentile(values: Sequence[float], quantile: float) -> float:
    """Nearest-rank percentile over a non-empty finite sequence."""
    if not values:
        return math.nan
    ordered = sorted(values)
    if not all(math.isfinite(v) for v in ordered):
        return math.nan
    idx = min(len(ordered) - 1, max(0, math.ceil(quantile * len(ordered)) - 1))
    return ordered[idx]


def parse_sim_gateway_log(text: str) -> SimGatewayLogMetrics:
    """Parse clock summary, time-dilation reports, and MuJoCo fatal warnings."""
    has_summary = False
    stepped_s = 0.0
    dropped_s = 0.0
    dropped_ticks = 0
    overspeed_excursions = 0
    blue_points = 0
    red_points = 0
    shots = 0
    dilation_reports = 0
    fatal_warnings: list[str] = []

    for line in text.splitlines():
        if _DILATION_LINE_MARKER in line:
            dilation_reports += 1
        for pat in _FATAL_MUJOCO_PATTERNS:
            if pat.search(line):
                fatal_warnings.append(line.strip())
                break
        finish = _GATEWAY_FINISH_RE.search(line)
        if finish:
            has_summary = True
            stepped_s = float(finish.group("stepped"))
            dropped_s = float(finish.group("dropped"))
            dropped_ticks = int(finish.group("ticks"))
            overspeed_excursions = int(finish.group("overspeed"))
            blue_points = int(finish.group("blue"))
            red_points = int(finish.group("red"))
            shots = int(finish.group("shots"))
            continue
        clock = _CLOCK_SUMMARY_RE.search(line)
        if clock and _DILATION_LINE_MARKER not in line:
            has_summary = True
            stepped_s = float(clock.group("stepped"))
            dropped_s = float(clock.group("dropped"))
            dropped_ticks = int(clock.group("ticks"))

    total_s = stepped_s + dropped_s
    ratio = (
        stepped_s / total_s
        if (has_summary and total_s > 0.0 and math.isfinite(total_s))
        else 0.0
    )
    return SimGatewayLogMetrics(
        has_clock_summary=has_summary,
        stepped_s=stepped_s,
        dropped_s=dropped_s,
        dropped_ticks=dropped_ticks,
        realtime_ratio=ratio,
        dilation_report_count=dilation_reports,
        overspeed_excursions=overspeed_excursions,
        blue_points_count=blue_points,
        red_points_count=red_points,
        shots_count=shots,
        fatal_warnings=tuple(fatal_warnings),
    )


def compute_hw_state_cadence(
    timestamps_ms: Sequence[float],
    *,
    start_ms: float | None = None,
    end_ms: float | None = None,
) -> HwStateCadenceMetrics:
    """Compute `/hw/state` inter-message dt statistics inside `[start_ms, end_ms]`."""
    window = [
        float(t)
        for t in timestamps_ms
        if math.isfinite(t)
        and (start_ms is None or t >= start_ms)
        and (end_ms is None or t <= end_ms)
    ]
    if len(window) < 2:
        return HwStateCadenceMetrics(
            sample_count=len(window),
            interval_count=0,
            median_dt_ms=math.inf,
            p95_dt_ms=math.inf,
            max_dt_ms=math.inf,
            effective_hz=0.0,
            monotonic=True,
        )
    dts = [b - a for a, b in zip(window, window[1:])]
    monotonic = all(dt >= 0.0 for dt in dts)
    positive_dts = [dt for dt in dts if dt > 0.0]
    if not monotonic or not positive_dts:
        return HwStateCadenceMetrics(
            sample_count=len(window),
            interval_count=len(dts),
            median_dt_ms=math.inf,
            p95_dt_ms=math.inf,
            max_dt_ms=math.inf,
            effective_hz=0.0,
            monotonic=monotonic,
        )
    span_s = (window[-1] - window[0]) / _MS_PER_S
    effective_hz = (len(window) - 1) / span_s if span_s > 0.0 else 0.0
    return HwStateCadenceMetrics(
        sample_count=len(window),
        interval_count=len(dts),
        median_dt_ms=percentile(dts, _P50_QUANTILE),
        p95_dt_ms=percentile(dts, _P95_QUANTILE),
        max_dt_ms=max(dts),
        effective_hz=effective_hz,
        monotonic=True,
    )


def extract_chassis_metrics(
    samples: Sequence[tuple[float, Mapping[str, Any]]],
    *,
    active_start_ms: float | None = None,
    active_end_ms: float | None = None,
    settled_start_ms: float | None = None,
    settled_end_ms: float | None = None,
) -> ChassisMetrics:
    """Compute speed, rotation, tilt, finiteness, and settle metrics from chassis rows."""
    if not samples:
        return ChassisMetrics(
            sample_count=0,
            all_finite=False,
            peak_linear_speed_mps=0.0,
            peak_forward_speed_mps=0.0,
            peak_strafe_speed_mps=0.0,
            peak_yaw_rate_radps=0.0,
            max_abs_roll_rad=math.inf,
            max_abs_pitch_rad=math.inf,
            settled_max_speed_mps=math.inf,
            settled_sample_count=0,
            max_x_m=-math.inf,
            min_x_m=math.inf,
            max_y_m=-math.inf,
            min_y_m=math.inf,
        )
    numeric_fields = (
        "x_m", "y_m", "z_m",
        "roll_rad", "pitch_rad", "yaw_rad",
        "vx_mps", "vy_mps", "vz_mps",
        "wx_radps", "wy_radps", "wz_radps",
    )
    all_finite = True
    peak_speed = peak_vx = peak_vy = peak_wz = 0.0
    max_roll = max_pitch = 0.0
    settled_speed = 0.0
    settled_count = 0
    max_x = max_y = -math.inf
    min_x = min_y = math.inf

    for now_ms, state in samples:
        if not math.isfinite(now_ms):
            all_finite = False
            continue
        vals: dict[str, float] = {}
        row_finite = True
        for key in numeric_fields:
            raw = state.get(key)
            if isinstance(raw, bool) or not isinstance(raw, (int, float)):
                row_finite = False
                break
            fval = float(raw)
            if not math.isfinite(fval):
                row_finite = False
                break
            vals[key] = fval
        if not row_finite:
            all_finite = False
            continue

        speed = math.hypot(vals["vx_mps"], vals["vy_mps"])
        max_roll = max(max_roll, abs(vals["roll_rad"]))
        max_pitch = max(max_pitch, abs(vals["pitch_rad"]))
        max_x = max(max_x, vals["x_m"])
        min_x = min(min_x, vals["x_m"])
        max_y = max(max_y, vals["y_m"])
        min_y = min(min_y, vals["y_m"])

        in_active = (active_start_ms is None or now_ms >= active_start_ms) and (
            active_end_ms is None or now_ms <= active_end_ms
        )
        if in_active:
            peak_speed = max(peak_speed, speed)
            peak_vx = max(peak_vx, abs(vals["vx_mps"]))
            peak_vy = max(peak_vy, abs(vals["vy_mps"]))
            peak_wz = max(peak_wz, abs(vals["wz_radps"]))

        if (
            settled_start_ms is not None
            and settled_end_ms is not None
            and settled_start_ms <= now_ms <= settled_end_ms
        ):
            settled_count += 1
            settled_speed = max(settled_speed, speed)

    if settled_start_ms is not None and settled_count == 0:
        settled_speed = math.inf

    return ChassisMetrics(
        sample_count=len(samples),
        all_finite=all_finite,
        peak_linear_speed_mps=peak_speed,
        peak_forward_speed_mps=peak_vx,
        peak_strafe_speed_mps=peak_vy,
        peak_yaw_rate_radps=peak_wz,
        max_abs_roll_rad=max_roll,
        max_abs_pitch_rad=max_pitch,
        settled_max_speed_mps=settled_speed,
        settled_sample_count=settled_count,
        max_x_m=max_x,
        min_x_m=min_x,
        max_y_m=max_y,
        min_y_m=min_y,
    )


def parse_ws_frames(buffer: bytearray) -> list[tuple[int, bytes]]:
    """Drain complete unmasked server RFC 6455 frames from `buffer` in place."""
    frames: list[tuple[int, bytes]] = []
    pos = 0
    total = len(buffer)
    while total - pos >= WS_MIN_HEADER_BYTES:
        b0 = buffer[pos]
        b1 = buffer[pos + 1]
        if (b1 & WS_MASK_BIT) != 0:
            raise ValueError("server WebSocket frame unexpectedly masked")
        opcode = b0 & WS_OPCODE_MASK
        length = b1 & WS_LEN_MASK
        header_len = WS_MIN_HEADER_BYTES
        if length == WS_LEN_16_MARKER:
            if total - pos < header_len + WS_EXT_LEN_16_BYTES:
                break
            length = struct.unpack_from("!H", buffer, pos + header_len)[0]
            header_len += WS_EXT_LEN_16_BYTES
        elif length == WS_LEN_64_MARKER:
            if total - pos < header_len + WS_EXT_LEN_64_BYTES:
                break
            length = struct.unpack_from("!Q", buffer, pos + header_len)[0]
            header_len += WS_EXT_LEN_64_BYTES
        frame_end = pos + header_len + length
        if frame_end > total:
            break
        frames.append((opcode, bytes(buffer[pos + header_len : frame_end])))
        pos = frame_end
    if pos > 0:
        del buffer[:pos]
    return frames


def decode_pcs_frame(payload: bytes) -> PiecesFrame | None:
    """Decode a Studio bridge `PCS1` or `PCS2` binary game-pieces WebSocket frame."""
    if len(payload) < PCS_HEADER_BYTES:
        return None
    magic = payload[:4]
    if magic not in (PCS1_MAGIC_BYTES, PCS2_MAGIC_BYTES):
        return None
    is_v2 = magic == PCS2_MAGIC_BYTES
    flags, classes_count, rec_count, pieces_count, radius_m, sample_time_ns = (
        struct.unpack_from("<BBHIfQ", payload, 4)
    )
    if not math.isfinite(radius_m) or radius_m < 0.0:
        return None
    is_keyframe = (flags & PCS_KEYFRAME_FLAG) != 0
    offset = PCS_HEADER_BYTES
    classes: list[PieceClassInfo] = []
    if is_v2 and is_keyframe:
        if len(payload) < offset + classes_count * PCS2_CLASS_BYTES:
            return None
        for _ in range(classes_count):
            shape, _p0, _p1, _p2, cr, ch, rgba = struct.unpack_from(
                "<BBBBffI", payload, offset
            )
            if not (math.isfinite(cr) and cr >= 0.0 and math.isfinite(ch) and ch >= 0.0):
                return None
            classes.append(
                PieceClassInfo(
                    shape=shape,
                    radius_m=cr,
                    half_length_m=ch,
                    rgba_mask=rgba,
                )
            )
            offset += PCS2_CLASS_BYTES
    record_bytes = PCS2_RECORD_BYTES if is_v2 else PCS1_RECORD_BYTES
    if len(payload) != offset + rec_count * record_bytes:
        return None
    records: list[PieceRecord] = []
    for _ in range(rec_count):
        if is_v2:
            piece_idx, p_flags, class_id, x_mm, y_mm, z_mm, qw, qx, qy, qz = (
                struct.unpack_from("<HBBiii4h", payload, offset)
            )
            if qw == 0 and qx == 0 and qy == 0 and qz == 0:
                quat = (1.0, 0.0, 0.0, 0.0)
            else:
                q_raw = (
                    qw / QUAT_QUANT_SCALE,
                    qx / QUAT_QUANT_SCALE,
                    qy / QUAT_QUANT_SCALE,
                    qz / QUAT_QUANT_SCALE,
                )
                norm = math.sqrt(sum(c * c for c in q_raw))
                quat = (
                    tuple(c / norm for c in q_raw)  # type: ignore[assignment]
                    if norm > 1e-9
                    else (1.0, 0.0, 0.0, 0.0)
                )
        else:
            piece_idx, p_flags, _pad, x_mm, y_mm, z_mm = struct.unpack_from(
                "<HBBiii", payload, offset
            )
            class_id = 0
            quat = (1.0, 0.0, 0.0, 0.0)
        records.append(
            PieceRecord(
                index=piece_idx,
                in_play=(p_flags & PCS_IN_PLAY_FLAG) != 0,
                class_id=class_id,
                x_mm=x_mm,
                y_mm=y_mm,
                z_mm=z_mm,
                quat_wxyz=quat,
            )
        )
        offset += record_bytes
    return PiecesFrame(
        is_v2=is_v2,
        is_keyframe=is_keyframe,
        classes_count=classes_count,
        pieces_count=pieces_count,
        radius_m=radius_m,
        sample_time_ns=sample_time_ns,
        classes=tuple(classes),
        records=tuple(records),
    )


def summarize_process_health(
    launcher_rc: int, nodes: Mapping[str, Mapping[str, Any]]
) -> ProcessHealthSummary:
    """Inspect launcher exit code and per-node manifest health fields."""
    return ProcessHealthSummary(
        launcher_rc=launcher_rc,
        node_count=len(nodes),
        nonzero_exit_nodes=tuple(
            sorted(name for name, n in nodes.items() if n.get("exit_code") != 0)
        ),
        recorder_failed_nodes=tuple(
            sorted(name for name, n in nodes.items() if bool(n.get("recorder_failed")))
        ),
        restarted_nodes=tuple(
            sorted(
                name for name, n in nodes.items() if int(n.get("restart_count", 0)) != 0
            )
        ),
    )


def extract_reefscape_auto_metrics(
    *,
    routine_name: str,
    auto_state_rows: Sequence[tuple[float, Mapping[str, Any]]],
    match_rows: Sequence[tuple[float, Mapping[str, Any]]],
    chassis_rows: Sequence[tuple[float, Mapping[str, Any]]],
    superstructure_rows: Sequence[tuple[float, Mapping[str, Any]]],
    auto_start_ms: float,
    auto_end_ms: float,
    tail_end_ms: float,
    expected_routine_index: int,
    gateway_blue_points_count: int = 0,
) -> ReefscapeAutoRunMetrics:
    """Extract AUTO completion, displacement, goals, and Blue points for REEFSCAPE."""
    all_finite = (
        math.isfinite(auto_start_ms)
        and math.isfinite(auto_end_ms)
        and math.isfinite(tail_end_ms)
    )
    sorted_auto = sorted(auto_state_rows, key=lambda item: item[0])
    armed_ms = auto_start_ms
    for t_ms, st in sorted_auto:
        if t_ms >= auto_start_ms - AUTO_ARM_LOOKBACK_MS and str(st.get("phase")) not in (
            "IDLE",
            "INHIBITED",
        ):
            armed_ms = t_ms
            break

    hold_ms: float | None = None
    aborted = False
    final_phase = "NONE"
    observed_indices: set[int] = set()
    for t_ms, st in sorted_auto:
        if not math.isfinite(t_ms):
            all_finite = False
            continue
        if armed_ms - AUTO_ARM_WINDOW_EPS_MS <= t_ms <= auto_end_ms:
            phase = str(st.get("phase", "UNKNOWN"))
            final_phase = phase
            raw_idx = st.get("routine_index")
            if isinstance(raw_idx, int) and not isinstance(raw_idx, bool):
                observed_indices.add(raw_idx)
            if phase == "HOLD" and hold_ms is None:
                hold_ms = t_ms
            elif phase == "ABORTED":
                aborted = True

    completed_to_hold = hold_ms is not None and not aborted
    completion_time_s = (
        (hold_ms - armed_ms) / _MS_PER_S if hold_ms is not None else math.inf
    )
    routine_index_unchanged = observed_indices == {expected_routine_index}

    blue_points_count = max(0, int(gateway_blue_points_count))
    for t_ms, st in sorted(match_rows, key=lambda item: item[0]):
        if not math.isfinite(t_ms):
            all_finite = False
            continue
        if auto_start_ms <= t_ms <= tail_end_ms:
            blue_points_count = max(
                blue_points_count, int(st.get("blue_points_count", 0))
            )

    start_xy: tuple[float, float] | None = None
    max_disp_m = 0.0
    end_x = end_y = end_yaw = math.nan
    for t_ms, st in sorted(chassis_rows, key=lambda item: item[0]):
        if not math.isfinite(t_ms):
            all_finite = False
            continue
        if not (auto_start_ms - AUTO_ARM_LOOKBACK_MS <= t_ms <= tail_end_ms):
            continue
        vals: list[float] = []
        ok = True
        for key in ("x_m", "y_m", "yaw_rad"):
            raw = st.get(key)
            if isinstance(raw, bool) or not isinstance(raw, (int, float)):
                ok = False
                break
            f = float(raw)
            if not math.isfinite(f):
                ok = False
                break
            vals.append(f)
        if not ok:
            all_finite = False
            continue
        x_m, y_m, yaw_rad = vals
        if start_xy is None:
            start_xy = (x_m, y_m)
        disp = math.hypot(x_m - start_xy[0], y_m - start_xy[1])
        max_disp_m = max(max_disp_m, disp)
        end_x, end_y, end_yaw = x_m, y_m, yaw_rad

    goals_seen: list[str] = []
    seen_set: set[str] = set()
    for t_ms, st in sorted(superstructure_rows, key=lambda item: item[0]):
        if not math.isfinite(t_ms) or not (auto_start_ms <= t_ms <= auto_end_ms):
            continue
        goal = str(st.get("goal", ""))
        if goal and goal not in seen_set:
            seen_set.add(goal)
            goals_seen.append(goal)

    return ReefscapeAutoRunMetrics(
        routine_name=routine_name,
        all_finite=all_finite,
        completed_to_hold=completed_to_hold,
        completion_time_s=completion_time_s,
        aborted=aborted,
        final_phase=final_phase,
        routine_index_unchanged=routine_index_unchanged,
        observed_routine_indices=tuple(sorted(observed_indices)),
        blue_points_count=blue_points_count,
        max_displacement_m=max_disp_m,
        end_x_m=end_x,
        end_y_m=end_y,
        end_yaw_rad=end_yaw,
        superstructure_goals_seen=tuple(goals_seen),
    )


def extract_reefscape_auto_metrics_from_rows(
    rows: Sequence[Mapping[str, Any]],
    *,
    routine_name: str,
    auto_start_ms: float,
    auto_end_ms: float,
    tail_end_ms: float,
    expected_routine_index: int,
    gateway_blue_points_count: int = 0,
) -> ReefscapeAutoRunMetrics:
    """Decode raw `log_dump` JSONL rows into `ReefscapeAutoRunMetrics`."""
    auto_state_rows: list[tuple[float, Mapping[str, Any]]] = []
    match_rows: list[tuple[float, Mapping[str, Any]]] = []
    chassis_rows: list[tuple[float, Mapping[str, Any]]] = []
    super_rows: list[tuple[float, Mapping[str, Any]]] = []
    for row in rows:
        proc, topic, kind = row.get("process"), row.get("topic"), row.get("kind")
        decoded_str = row.get("decoded")
        if not isinstance(decoded_str, str):
            continue
        now_ms = float(row.get("now_ms", math.nan))
        if proc == "autonomous" and topic == "/autonomous/state" and kind == "SEND":
            auto_state_rows.append((now_ms, decode_flatbuffer_struct(decoded_str)))
        elif proc == "telemetry" and topic == "/sim/state/match" and kind == "MESSAGE":
            match_rows.append((now_ms, decode_flatbuffer_struct(decoded_str)))
        elif proc == "telemetry" and topic == "/sim/state/chassis" and kind == "MESSAGE":
            chassis_rows.append((now_ms, decode_flatbuffer_struct(decoded_str)))
        elif proc == "superstructure" and topic == "/superstructure/state" and kind == "SEND":
            super_rows.append((now_ms, decode_flatbuffer_struct(decoded_str)))
    return extract_reefscape_auto_metrics(
        routine_name=routine_name,
        auto_state_rows=auto_state_rows,
        match_rows=match_rows,
        chassis_rows=chassis_rows,
        superstructure_rows=super_rows,
        auto_start_ms=auto_start_ms,
        auto_end_ms=auto_end_ms,
        tail_end_ms=tail_end_ms,
        expected_routine_index=expected_routine_index,
        gateway_blue_points_count=gateway_blue_points_count,
    )
