"""Acceptance thresholds, check graders, and scorecard rendering for 2025 Sim Tester.

Pure Python stdlib; zero subprocesses, sockets, or wall-clock reads.

REQ-R4, REQ-DEV-05, REQ-DEV-37, REQ-DEV-38, REQ-DEV-43, REQ-DEV-62, REQ-SAFE-33,
REQ-SAFE-49.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
from typing import Any

from sim_tester_metrics import (
    CORAL_PIECE_SHAPES,
    ChassisMetrics,
    GLB_MIN_HEADER_BYTES,
    HwStateCadenceMetrics,
    PIECE_SHAPE_SPHERE,
    PieceClassInfo,
    ProcessHealthSummary,
    ReefscapeAutoRunMetrics,
    SimGatewayLogMetrics,
)

# --- Acceptance thresholds (explicit unit suffixes) -------------------------

# Check 1: Studio, 3D Assets, & PCS2 Dual Coral/Algae Telemetry
MIN_WS_TELEMETRY_FRAMES_COUNT = 2
MIN_SCENE_FIELD_EXTENT_M = 1.0
MIN_PCS2_PIECES_COUNT = 30
MIN_PCS2_CLASSES_COUNT = 2

# Check 2: Virtual DS Keyboard Drive & Stop Fidelity
MAX_SIM_DS_P95_LATENCY_MS = 50.0
MIN_DRIVE_LINEAR_SPEED_MPS = 2.0
MIN_DRIVE_STRAFE_SPEED_MPS = 1.0
MIN_DRIVE_YAW_RATE_RADPS = 1.2
MAX_DRIVE_TILT_RAD = 0.20
MAX_STOP_SETTLED_SPEED_MPS = 0.30
MIN_HW_STATE_SAMPLES_COUNT = 50

# Check 3: Real-Time Pacing, Sleep Recovery & Multi-Piece Interaction
MIN_REALTIME_RATIO = 0.85
MAX_RECOVERY_MEDIAN_DT_MS = 7.0
MAX_RECOVERY_P95_DT_MS = 20.0
MIN_RECOVERY_SAMPLES_COUNT = 80
MAX_INTERACTION_TILT_RAD = 0.35
MIN_MOVED_PIECES_COUNT = 2
MIN_MOVED_CORAL_COUNT = 1
MIN_MOVED_ALGAE_COUNT = 1

# Check 4: Virtual DS Teleop E2E Manipulation & Scoring
MIN_CORAL_L4_TELEOP_POINTS_COUNT = 5
MIN_ALGAE_PROCESSOR_POINTS_COUNT = 6

# Check 5: Studio Auto Selector & All 6 Autonomous Routines
AUTO_ALL_ROUTINES = (
    "none",
    "taxi",
    "preload_l4",
    "reef_coral_cycle",
    "coral_and_algae_cycle",
    "ground_coral_cycle",
)
AUTO_MAX_COMPLETION_TIME_S = 16.0
AUTO_TAXI_MIN_DISPLACEMENT_M = 1.0
AUTO_TAXI_TARGET_X_M = 2.9741  # autonomous.toml's taxi_target
AUTO_TAXI_MAX_GOAL_ERR_M = 0.25
AUTO_PRELOAD_L4_MIN_POINTS_COUNT = 7
AUTO_REEF_CORAL_CYCLE_MIN_POINTS_COUNT = 14
AUTO_CORAL_AND_ALGAE_MIN_POINTS_COUNT = 13
AUTO_GROUND_CORAL_CYCLE_MIN_POINTS_COUNT = 14

_SCORECARD_WIDTH_CHARS = 98


@dataclass(frozen=True)
class MetricResult:
    """One measured metric graded against an explicit acceptance threshold."""

    name: str
    measured: str
    threshold: str
    passed: bool
    raw_value: Any = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "measured": self.measured,
            "threshold": self.threshold,
            "passed": self.passed,
            "raw_value": self.raw_value,
        }


@dataclass(frozen=True)
class CheckResult:
    """One scored acceptance check composed of individual metrics."""

    check_id: str
    title: str
    passed: bool
    metrics: tuple[MetricResult, ...]
    notes: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "check_id": self.check_id,
            "title": self.title,
            "passed": self.passed,
            "metrics": [m.to_dict() for m in self.metrics],
            "notes": list(self.notes),
        }


@dataclass(frozen=True)
class SuiteReport:
    """Complete scorecard across all five live Sim Tester checks."""

    tier: str
    seed: int
    gateway_perturbation_args: tuple[str, ...]
    checks: tuple[CheckResult, ...]
    wall_duration_s: float

    @property
    def passed(self) -> bool:
        return bool(self.checks) and all(c.passed for c in self.checks)

    def to_dict(self) -> dict[str, Any]:
        return {
            "tier": self.tier,
            "seed": self.seed,
            "gateway_perturbation_args": list(self.gateway_perturbation_args),
            "passed": self.passed,
            "wall_duration_s": round(self.wall_duration_s, 3),
            "checks": [c.to_dict() for c in self.checks],
        }


def grade_studio_health(
    *,
    root_status: int,
    root_bytes: int,
    drive_status: int,
    drive_bytes: int,
    capabilities: Mapping[str, Any] | None,
    field_glb_status: int,
    field_glb_magic_ok: bool,
    field_glb_bytes: int,
    robot_glb_status: int,
    robot_glb_magic_ok: bool,
    robot_glb_bytes: int,
    scene_status: int,
    scene_doc: Mapping[str, Any] | None,
    ws_handshake_ok: bool,
    ws_frame_count: int,
    ws_pieces_count: int,
    ws_pcs2_frames_seen: int,
    ws_piece_classes: Sequence[PieceClassInfo],
) -> CheckResult:
    """Grade Check 1 — Studio HTTP endpoints, 3D GLBs, scene JSON, and PCS2 WS."""
    caps = capabilities or {}
    caps_ok = (
        caps.get("simulation") is True
        and caps.get("sim_ds_enabled") is True
        and caps.get("field_glb") == "/field.glb"
        and caps.get("robot_glb") == "/robot.glb"
    )
    field_obj = scene_doc.get("field") if isinstance(scene_doc, Mapping) else None
    geoms = field_obj.get("geoms") if isinstance(field_obj, Mapping) else None
    scene_ok = (
        scene_status == 200
        and isinstance(field_obj, Mapping)
        and isinstance(field_obj.get("length_m"), (int, float))
        and float(field_obj["length_m"]) >= MIN_SCENE_FIELD_EXTENT_M
        and isinstance(field_obj.get("width_m"), (int, float))
        and float(field_obj["width_m"]) >= MIN_SCENE_FIELD_EXTENT_M
        and isinstance(geoms, list)
        and len(geoms) > 0
        and isinstance(scene_doc.get("robot"), Mapping)
    )
    geom_count = len(geoms) if isinstance(geoms, list) else 0
    shapes = {c.shape for c in ws_piece_classes}
    pcs2_ok = (
        ws_handshake_ok
        and ws_frame_count >= MIN_WS_TELEMETRY_FRAMES_COUNT
        and ws_pcs2_frames_seen >= 1
        and ws_pieces_count >= MIN_PCS2_PIECES_COUNT
        and len(ws_piece_classes) >= MIN_PCS2_CLASSES_COUNT
        and PIECE_SHAPE_SPHERE in shapes
        and bool(shapes & CORAL_PIECE_SHAPES)
    )

    metrics = (
        MetricResult(
            "GET / & /drive",
            f"/{root_status} ({root_bytes} B), /drive {drive_status} ({drive_bytes} B)",
            "HTTP 200 & >0 B",
            root_status == 200
            and root_bytes > 0
            and drive_status == 200
            and drive_bytes > 0,
            {"root_status": root_status, "drive_status": drive_status},
        ),
        MetricResult(
            "GET /api/capabilities",
            f"sim={caps.get('simulation')} ds={caps.get('sim_ds_enabled')} "
            f"field={caps.get('field_glb')} robot={caps.get('robot_glb')}",
            "sim/ds=True, both GLBs",
            caps_ok,
            dict(caps),
        ),
        MetricResult(
            "GET /field.glb",
            f"HTTP {field_glb_status}, glTF={field_glb_magic_ok}, {field_glb_bytes} B",
            f"200, b'glTF', >={GLB_MIN_HEADER_BYTES} B",
            field_glb_status == 200
            and field_glb_magic_ok
            and field_glb_bytes >= GLB_MIN_HEADER_BYTES,
            field_glb_bytes,
        ),
        MetricResult(
            "GET /robot.glb",
            f"HTTP {robot_glb_status}, glTF={robot_glb_magic_ok}, {robot_glb_bytes} B",
            f"200, b'glTF', >={GLB_MIN_HEADER_BYTES} B",
            robot_glb_status == 200
            and robot_glb_magic_ok
            and robot_glb_bytes >= GLB_MIN_HEADER_BYTES,
            robot_glb_bytes,
        ),
        MetricResult(
            "GET /sim/scene.json",
            f"HTTP {scene_status}, geoms={geom_count}",
            "200, field + robot",
            scene_ok,
            geom_count,
        ),
        MetricResult(
            "WS /telemetry + PCS2",
            f"101={ws_handshake_ok}, f={ws_frame_count}, v2={ws_pcs2_frames_seen}, "
            f"pcs={ws_pieces_count}, cls={len(ws_piece_classes)}",
            f"101, PCS2, >=2 cls (sph+cyl), >={MIN_PCS2_PIECES_COUNT}p",
            pcs2_ok,
            {
                "frames": ws_frame_count,
                "v2": ws_pcs2_frames_seen,
                "pieces": ws_pieces_count,
                "classes": len(ws_piece_classes),
            },
        ),
    )
    return CheckResult(
        "C1",
        "Studio, 3D Assets & PCS2 Dual Pieces",
        all(m.passed for m in metrics),
        metrics,
    )


def grade_drive_fidelity(
    *,
    post_count: int,
    http_error_count: int,
    monotonic_sequence: bool,
    p95_latency_ms: float,
    chassis: ChassisMetrics,
    hw_state_samples: int,
    health: ProcessHealthSummary,
) -> CheckResult:
    """Grade Check 2 — Virtual DS keyboard drive, rotation, tilt, and stop."""
    max_tilt = max(chassis.max_abs_roll_rad, chassis.max_abs_pitch_rad)
    metrics = (
        MetricResult(
            "POST /api/sim/ds errors & seq",
            f"posts={post_count}, errors={http_error_count}, mono={monotonic_sequence}",
            "errors=0, mono=True",
            post_count > 0 and http_error_count == 0 and monotonic_sequence,
            {"posts": post_count, "errors": http_error_count},
        ),
        MetricResult(
            "POST /api/sim/ds latency p95",
            f"{p95_latency_ms:.2f} ms",
            f"< {MAX_SIM_DS_P95_LATENCY_MS:.1f} ms",
            math.isfinite(p95_latency_ms)
            and p95_latency_ms < MAX_SIM_DS_P95_LATENCY_MS,
            p95_latency_ms,
        ),
        MetricResult(
            "Peak linear speed",
            f"{chassis.peak_linear_speed_mps:.2f} m/s "
            f"(vx={chassis.peak_forward_speed_mps:.2f}, vy={chassis.peak_strafe_speed_mps:.2f})",
            f">{MIN_DRIVE_LINEAR_SPEED_MPS:.1f} (vy>{MIN_DRIVE_STRAFE_SPEED_MPS:.1f})",
            chassis.all_finite
            and chassis.peak_linear_speed_mps > MIN_DRIVE_LINEAR_SPEED_MPS
            and chassis.peak_strafe_speed_mps > MIN_DRIVE_STRAFE_SPEED_MPS,
            chassis.peak_linear_speed_mps,
        ),
        MetricResult(
            "Peak yaw rate |omega|",
            f"{chassis.peak_yaw_rate_radps:.2f} rad/s",
            f"> {MIN_DRIVE_YAW_RATE_RADPS:.1f} rad/s",
            chassis.all_finite
            and chassis.peak_yaw_rate_radps > MIN_DRIVE_YAW_RATE_RADPS,
            chassis.peak_yaw_rate_radps,
        ),
        MetricResult(
            "Upright tilt max(|roll|,|pitch|)",
            f"{max_tilt:.4f} rad (finite={chassis.all_finite})",
            f"< {MAX_DRIVE_TILT_RAD:.2f} rad, finite",
            chassis.all_finite and max_tilt < MAX_DRIVE_TILT_RAD,
            max_tilt,
        ),
        MetricResult(
            "Stop/disable settled speed",
            f"{chassis.settled_max_speed_mps:.3f} m/s ({chassis.settled_sample_count} samples)",
            f"< {MAX_STOP_SETTLED_SPEED_MPS:.2f} m/s",
            chassis.all_finite
            and chassis.settled_sample_count > 0
            and chassis.settled_max_speed_mps < MAX_STOP_SETTLED_SPEED_MPS,
            chassis.settled_max_speed_mps,
        ),
        MetricResult(
            "Session health & /hw/state",
            f"rc={health.launcher_rc}, nodes={health.node_count}, hw={hw_state_samples}",
            f"exit=0, >={MIN_HW_STATE_SAMPLES_COUNT} samples",
            health.healthy and hw_state_samples >= MIN_HW_STATE_SAMPLES_COUNT,
            hw_state_samples,
        ),
    )
    return CheckResult(
        "C2",
        "Virtual DS Drive & Stop Fidelity",
        all(m.passed for m in metrics),
        metrics,
    )


def grade_piece_interaction(
    *,
    gateway: SimGatewayLogMetrics,
    recovery_cadence: HwStateCadenceMetrics,
    chassis: ChassisMetrics,
    moved_coral_count: int,
    moved_algae_count: int,
    max_piece_disp_mm: float,
    health: ProcessHealthSummary,
) -> CheckResult:
    """Grade Check 3 — Real-time pacing, sleep recovery & multi-piece Coral+Algae motion."""
    max_tilt = max(chassis.max_abs_roll_rad, chassis.max_abs_pitch_rad)
    moved_total = moved_coral_count + moved_algae_count
    metrics = (
        MetricResult(
            "Real-time ratio",
            f"{gateway.realtime_ratio:.3f} "
            f"(step={gateway.stepped_s:.2f}s, drop={gateway.dropped_s:.2f}s)",
            f">= {MIN_REALTIME_RATIO:.2f}",
            gateway.has_clock_summary and gateway.realtime_ratio >= MIN_REALTIME_RATIO,
            gateway.realtime_ratio,
        ),
        MetricResult(
            "Post-park /hw/state median dt",
            f"{recovery_cadence.median_dt_ms:.2f} ms ({recovery_cadence.effective_hz:.1f} Hz)",
            f"<= {MAX_RECOVERY_MEDIAN_DT_MS:.1f} ms",
            recovery_cadence.monotonic
            and recovery_cadence.sample_count >= MIN_RECOVERY_SAMPLES_COUNT
            and recovery_cadence.median_dt_ms <= MAX_RECOVERY_MEDIAN_DT_MS,
            recovery_cadence.median_dt_ms,
        ),
        MetricResult(
            "Post-park /hw/state p95 dt",
            f"{recovery_cadence.p95_dt_ms:.2f} ms (max={recovery_cadence.max_dt_ms:.2f} ms)",
            f"<= {MAX_RECOVERY_P95_DT_MS:.1f} ms",
            recovery_cadence.monotonic
            and recovery_cadence.sample_count >= MIN_RECOVERY_SAMPLES_COUNT
            and recovery_cadence.p95_dt_ms <= MAX_RECOVERY_P95_DT_MS,
            recovery_cadence.p95_dt_ms,
        ),
        MetricResult(
            "Coral & Algae moved pieces",
            f"coral={moved_coral_count}, algae={moved_algae_count} (max={max_piece_disp_mm:.0f} mm)",
            f">={MIN_MOVED_CORAL_COUNT} coral, >={MIN_MOVED_ALGAE_COUNT} algae",
            moved_total >= MIN_MOVED_PIECES_COUNT
            and moved_coral_count >= MIN_MOVED_CORAL_COUNT
            and moved_algae_count >= MIN_MOVED_ALGAE_COUNT,
            {"coral": moved_coral_count, "algae": moved_algae_count},
        ),
        MetricResult(
            "Interaction chassis tilt",
            f"{max_tilt:.4f} rad (finite={chassis.all_finite})",
            f"< {MAX_INTERACTION_TILT_RAD:.2f} rad, finite",
            chassis.all_finite and max_tilt < MAX_INTERACTION_TILT_RAD,
            max_tilt,
        ),
        MetricResult(
            "MuJoCo warnings & node health",
            f"warn={len(gateway.fatal_warnings)}, rc={health.launcher_rc}, "
            f"rst={len(health.restarted_nodes)}, rec_fail={len(health.recorder_failed_nodes)}",
            "0 warn, all exit=0",
            len(gateway.fatal_warnings) == 0 and health.healthy,
            len(gateway.fatal_warnings),
        ),
    )
    return CheckResult(
        "C3",
        "Real-Time Pacing & Coral+Algae Interaction",
        all(m.passed for m in metrics),
        metrics,
        notes=gateway.fatal_warnings[:3],
    )


def grade_teleop_scoring(
    *,
    coral_l4_goal_seen: bool,
    coral_ejected: bool,
    coral_blue_points: int,
    coral_health: ProcessHealthSummary,
    algae_strip_seen: bool,
    algae_ejected: bool,
    algae_blue_points: int,
    algae_health: ProcessHealthSummary,
) -> CheckResult:
    """Grade Check 4 — Virtual DS teleop Coral L4 + Algae Reef strip/Processor scoring."""
    metrics = (
        MetricResult(
            "Teleop Coral L4 pose & eject",
            f"l4_at_goal={coral_l4_goal_seen}, ejected={coral_ejected}",
            "True, True",
            coral_l4_goal_seen and coral_ejected,
            {"l4_at_goal": coral_l4_goal_seen, "ejected": coral_ejected},
        ),
        MetricResult(
            "Teleop Coral L4 Blue points",
            f"{coral_blue_points} pts",
            f">= {MIN_CORAL_L4_TELEOP_POINTS_COUNT} pts",
            coral_blue_points >= MIN_CORAL_L4_TELEOP_POINTS_COUNT,
            coral_blue_points,
        ),
        MetricResult(
            "Teleop Algae strip & eject",
            f"stripped={algae_strip_seen}, ejected={algae_ejected}",
            "True, True",
            algae_strip_seen and algae_ejected,
            {"stripped": algae_strip_seen, "ejected": algae_ejected},
        ),
        MetricResult(
            "Teleop Algae Processor points",
            f"{algae_blue_points} pts",
            f">= {MIN_ALGAE_PROCESSOR_POINTS_COUNT} pts",
            algae_blue_points >= MIN_ALGAE_PROCESSOR_POINTS_COUNT,
            algae_blue_points,
        ),
        MetricResult(
            "Session process health",
            f"coral_rc={coral_health.launcher_rc} rst={len(coral_health.restarted_nodes)}, "
            f"algae_rc={algae_health.launcher_rc} rst={len(algae_health.restarted_nodes)}",
            "all exit=0, 0 rst",
            coral_health.healthy and algae_health.healthy,
        ),
    )
    return CheckResult(
        "C4",
        "Virtual DS Teleop Coral L4 & Algae Scoring",
        all(m.passed for m in metrics),
        metrics,
    )


def _valid_routine_index(value: Any) -> int | None:
    if isinstance(value, int) and not isinstance(value, bool) and value >= 0:
        return value
    return None


def _grade_routine_run(
    run: ReefscapeAutoRunMetrics,
    gateway: SimGatewayLogMetrics,
    health: ProcessHealthSummary,
) -> tuple[MetricResult, ...]:
    name = run.routine_name
    base_ok = (
        run.all_finite
        and run.completed_to_hold
        and not run.aborted
        and math.isfinite(run.completion_time_s)
        and run.completion_time_s <= AUTO_MAX_COMPLETION_TIME_S
        and run.routine_index_unchanged
        and gateway.has_clock_summary
        and gateway.realtime_ratio >= MIN_REALTIME_RATIO
        and len(gateway.fatal_warnings) == 0
        and health.healthy
    )
    if name == "none":
        ok = base_ok and run.blue_points_count == 0 and run.max_displacement_m < 0.10
        detail = f"hold={run.completed_to_hold}, disp={run.max_displacement_m:.3f}m, pts={run.blue_points_count}"
        thresh = "HOLD, disp<0.1m, 0 pts"
    elif name == "taxi":
        goal_err = abs(run.end_x_m - AUTO_TAXI_TARGET_X_M) if math.isfinite(run.end_x_m) else math.inf
        ok = (
            base_ok
            and run.max_displacement_m >= AUTO_TAXI_MIN_DISPLACEMENT_M
            and goal_err <= AUTO_TAXI_MAX_GOAL_ERR_M
        )
        detail = f"hold={run.completed_to_hold}, disp={run.max_displacement_m:.2f}m, x={run.end_x_m:.2f}m"
        thresh = f"HOLD, x~{AUTO_TAXI_TARGET_X_M:.2f}m"
    elif name == "preload_l4":
        ok = base_ok and run.blue_points_count >= AUTO_PRELOAD_L4_MIN_POINTS_COUNT
        detail = f"hold={run.completed_to_hold} ({run.completion_time_s:.1f}s), pts={run.blue_points_count}"
        thresh = f"HOLD, >={AUTO_PRELOAD_L4_MIN_POINTS_COUNT} pts"
    elif name == "reef_coral_cycle":
        ok = base_ok and run.blue_points_count >= AUTO_REEF_CORAL_CYCLE_MIN_POINTS_COUNT
        detail = f"hold={run.completed_to_hold} ({run.completion_time_s:.1f}s), pts={run.blue_points_count}"
        thresh = f"HOLD, >={AUTO_REEF_CORAL_CYCLE_MIN_POINTS_COUNT} pts"
    elif name == "coral_and_algae_cycle":
        ok = base_ok and run.blue_points_count >= AUTO_CORAL_AND_ALGAE_MIN_POINTS_COUNT
        detail = f"hold={run.completed_to_hold} ({run.completion_time_s:.1f}s), pts={run.blue_points_count}"
        thresh = f"HOLD, >={AUTO_CORAL_AND_ALGAE_MIN_POINTS_COUNT} pts"
    elif name == "ground_coral_cycle":
        ok = base_ok and run.blue_points_count >= AUTO_GROUND_CORAL_CYCLE_MIN_POINTS_COUNT
        detail = f"hold={run.completed_to_hold} ({run.completion_time_s:.1f}s), pts={run.blue_points_count}"
        thresh = f"HOLD, >={AUTO_GROUND_CORAL_CYCLE_MIN_POINTS_COUNT} pts"
    else:
        ok = False
        detail = f"unknown routine {name}"
        thresh = "known routine"

    return (
        MetricResult(
            f"Auto `{name}`",
            f"{detail}, RT={gateway.realtime_ratio:.2f}",
            thresh,
            ok,
            {
                "routine": name,
                "completed_to_hold": run.completed_to_hold,
                "completion_time_s": run.completion_time_s,
                "blue_points": run.blue_points_count,
                "realtime_ratio": gateway.realtime_ratio,
            },
        ),
    )


def grade_autonomous_and_selector(
    *,
    disabled_auto_status: int,
    disabled_auto_doc: Mapping[str, Any] | None,
    disabled_select_status: int,
    after_select_doc: Mapping[str, Any] | None,
    expected_selected_index: int,
    enabled_select_status: int,
    enabled_auto_doc: Mapping[str, Any] | None,
    routine_runs: Sequence[
        tuple[ReefscapeAutoRunMetrics, SimGatewayLogMetrics, ProcessHealthSummary]
    ],
) -> CheckResult:
    """Grade Check 5 — `/api/auto`, `/api/auto/select` 200/409, and all 6 routines."""
    d_doc = disabled_auto_doc or {}
    d_fresh = d_doc.get("active_fresh") is True
    d_idx = _valid_routine_index(d_doc.get("active_index"))
    d_phase = str(d_doc.get("phase", "UNKNOWN"))
    d_gate = d_doc.get("disabled_gate")
    d_routines = d_doc.get("routines")
    schema_ok = (
        disabled_auto_status == 200
        and isinstance(d_doc.get("writes_enabled"), bool)
        and isinstance(d_gate, Mapping)
        and d_gate.get("allowed") is True
        and isinstance(d_routines, list)
        and len(d_routines) == len(AUTO_ALL_ROUTINES)
        and d_fresh
        and d_idx is not None
        and d_phase == "IDLE"
    )

    a_doc = after_select_doc or {}
    a_fresh = a_doc.get("active_fresh") is True
    a_idx = _valid_routine_index(a_doc.get("active_index"))

    e_doc = enabled_auto_doc or {}
    e_idx = _valid_routine_index(e_doc.get("active_index"))
    first_run = routine_runs[0][0] if routine_runs else None
    locked_ok = (
        enabled_select_status == 409
        and e_idx == expected_selected_index
        and first_run is not None
        and first_run.routine_index_unchanged
    )

    metrics: list[MetricResult] = [
        MetricResult(
            "GET /api/auto (disabled IDLE)",
            f"HTTP {disabled_auto_status}, fresh={d_fresh}, idx={d_idx}, phase={d_phase}",
            f"200, {len(AUTO_ALL_ROUTINES)} routines, IDLE",
            schema_ok,
            {"status": disabled_auto_status, "fresh": d_fresh, "index": d_idx, "phase": d_phase},
        ),
        MetricResult(
            "POST /api/auto/select (disabled)",
            f"HTTP {disabled_select_status}, fresh={a_fresh}, idx={a_idx}",
            f"200, fresh, idx={expected_selected_index}",
            disabled_select_status == 200
            and a_fresh
            and a_idx == expected_selected_index,
            {"status": disabled_select_status, "index": a_idx},
        ),
        MetricResult(
            "POST /api/auto/select (enabled)",
            f"HTTP {enabled_select_status}, api_idx={e_idx}, locked={first_run.routine_index_unchanged if first_run else False}",
            f"409, idx={expected_selected_index}",
            locked_ok,
            {"status": enabled_select_status, "api_idx": e_idx},
        ),
    ]
    notes: list[str] = []
    for run, gw, health in routine_runs:
        metrics.extend(_grade_routine_run(run, gw, health))
        notes.extend(gw.fatal_warnings[:2])
    if len(routine_runs) != len(AUTO_ALL_ROUTINES):
        metrics.append(
            MetricResult(
                "All 6 routines covered",
                f"{len(routine_runs)} routines",
                f"{len(AUTO_ALL_ROUTINES)} routines",
                False,
            )
        )
    return CheckResult(
        "C5",
        "Studio /api/auto & All 6 Auto Routines",
        all(m.passed for m in metrics),
        tuple(metrics),
        notes=tuple(notes[:4]),
    )


def format_scorecard(report: SuiteReport) -> str:
    """Format an aligned PASS/FAIL scorecard table for terminal output."""
    overall = "PASS" if report.passed else "FAIL"
    pert = (
        " ".join(report.gateway_perturbation_args)
        if report.gateway_perturbation_args
        else "(nominal)"
    )
    bar = "=" * _SCORECARD_WIDTH_CHARS
    rule = "-" * _SCORECARD_WIDTH_CHARS
    lines = [
        bar,
        f"2025 REEFSCAPE LIVE SIM TESTER SCORECARD  [{overall}]  "
        f"tier={report.tier} seed={report.seed} wall={report.wall_duration_s:.1f}s",
        f"Perturbations: {pert}",
        bar,
        f"{'Check':<6} {'Metric':<34} {'Measured':<34} {'Threshold':<18} {'Status':<6}",
        rule,
    ]
    for check in report.checks:
        check_status = "PASS" if check.passed else "FAIL"
        lines.append(f"[{check.check_id}] {check.title} -> {check_status}")
        for metric in check.metrics:
            status = "PASS" if metric.passed else "FAIL"
            lines.append(
                f"  {'':<4} {metric.name:<34} {metric.measured:<34} "
                f"{metric.threshold:<18} {status:<6}"
            )
        for note in check.notes:
            lines.append(f"       note: {note}")
        lines.append(rule)
    lines.append(f"OVERALL VERDICT: {overall}")
    return "\n".join(lines)
