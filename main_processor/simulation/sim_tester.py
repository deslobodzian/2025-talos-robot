"""Automated end-to-end live Sim Tester for the 2025 REEFSCAPE robot stack.

Runs the full real-time 2025 robot stack (`launcher` + `hardware_node` + all
robot nodes + `reefscape_2025:sim_gateway` + `studio_bridge` with webroot and
field/robot GLBs) on strictly isolated ephemeral ports and SHM namespaces,
driving the robot exclusively through `studio_bridge`'s HTTP `POST /api/sim/ds`
Virtual Driver Station API across five scored acceptance checks:

  C1. Studio HTTP (`/` & `/drive`), `/api/capabilities`, GLBs, `/sim/scene.json`, WS `/telemetry` + PCS2
  C2. Virtual DS Keyboard Drive & Stop Fidelity (`POST /api/sim/ds`)
  C3. Real-Time Pacing, Sleep Recovery & Coral+Algae Multi-Piece Interaction
  C4. Virtual DS Teleop E2E Manipulation & Scoring (Coral L4 + Algae Reef L3 Strip/Processor)
  C5. Live Studio `/api/auto` & `/api/auto/select` (200/409) + All 6 Autonomous Routines

Supports deterministic domain randomization via `--tier T0|T1|T2` and
`--seed N` using `@talos//frc/simulation:gauntlet`.

REQ-R2, REQ-R3, REQ-R4, REQ-DEV-05, REQ-DEV-37, REQ-DEV-38, REQ-DEV-43,
REQ-DEV-62, REQ-SAFE-33, REQ-SAFE-49.
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping, Sequence
import json
from pathlib import Path
import sys
import time

from frc.simulation import gauntlet, sim_harness

from sim_tester_client import (
    SimDsStats,
    StudioClient,
    TelemetryWsClient,
    WS_WAIT_TIMEOUT_S,
    build_sim_ds_payload,
)
from sim_tester_grading import (
    CheckResult,
    MIN_PCS2_PIECES_COUNT,
    MIN_WS_TELEMETRY_FRAMES_COUNT,
    SuiteReport,
    format_scorecard,
    grade_drive_fidelity,
    grade_piece_interaction,
    grade_studio_health,
)
from sim_tester_metrics import (
    CORAL_PIECE_SHAPES,
    GLB_MAGIC_BYTES,
    PIECE_MOVE_THRESHOLD_MM,
    PIECE_SHAPE_SPHERE,
    compute_hw_state_cadence,
    extract_chassis_metrics,
    parse_sim_gateway_log,
)
from sim_tester_scenarios import (
    LOG_DUMP_TIMEOUT_S,
    SimAssets,
    build_perturbation_episode,
    decode_chassis_rows,
    drive_sim_ds_phase,
    finish_session,
    isolated_session,
    read_gateway_log,
    resolve_sim_assets,
    run_autonomous_selector_check,
    run_teleop_scoring_checks,
    to_tlog_ms,
    write_headless_sim_config,
)

# Check 2 (Drive & Stop Fidelity): open flat Blue-side zone clear of Reef & Barge.
DRIVE_START_POSE = "2.9741,1.6259,3.141593"
DRIVE_ARM_DURATION_S = 0.30
DRIVE_FORWARD_DURATION_S = 0.55
DRIVE_STRAFE_DURATION_S = 0.45
DRIVE_YAW_DURATION_S = 0.90
DRIVE_NEUTRAL_DURATION_S = 0.30
DRIVE_DISABLE_DURATION_S = 0.80
DRIVE_SETTLE_TAIL_MS = 300.0
DRIVE_FORWARD_AXIS_CMD = -0.85
DRIVE_STRAFE_AXIS_CMD = 0.85
DRIVE_YAW_AXIS_CMD = -0.80

# Check 3 (Coral + Algae field piece interaction & sleep recovery):
# Sweeps straight -X from the Blue wall through a mark's Coral (7.555, 1.829) and
# Algae (7.204, 1.829), in the field frame.
INTERACTION_START_POSE = "8.1241,1.8289,3.141593"
INTERACTION_ARM_DURATION_S = 0.25
INTERACTION_DRIVE_DURATION_S = 2.00
INTERACTION_BRAKE_DURATION_S = 0.35
INTERACTION_PARK_DURATION_S = 2.00
INTERACTION_RECOVERY_SKIP_MS = 500.0
INTERACTION_DRIVE_AXIS_CMD = -0.75

DEFAULT_TIER = gauntlet.PerturbationTier.T0
DEFAULT_SEED = 1

__all__ = [
    "SimAssets",
    "build_perturbation_episode",
    "main",
    "resolve_sim_assets",
    "run_acceptance_suite",
    "run_autonomous_selector_check",
    "run_piece_interaction_check",
    "run_studio_and_drive_checks",
    "run_teleop_scoring_checks",
    "write_headless_sim_config",
]


def run_studio_and_drive_checks(
    assets: SimAssets, perturbation_args: Sequence[str]
) -> tuple[CheckResult, CheckResult]:
    """Execute Check 1 (Studio & PCS2 Dual Pieces) and Check 2 (Drive Fidelity)."""
    with isolated_session(
        assets,
        start_pose=DRIVE_START_POSE,
        perturbation_args=perturbation_args,
        namespace_prefix="simtest-c12",
    ) as (session, port):
        with StudioClient(port) as client:
            root_status, _rh, root_body = client.request("GET", "/")
            drive_status, _dh, drive_body = client.request("GET", "/drive")
            _cap_status, caps = client.get_json("/api/capabilities")
            field_status, _fh, field_body = client.request("GET", "/field.glb")
            robot_status, _robh, robot_body = client.request("GET", "/robot.glb")
            scene_status, scene_doc = client.get_json("/sim/scene.json")

            with TelemetryWsClient(port, "/telemetry") as ws:
                if ws.handshake_ok:
                    ws.wait_for_telemetry(
                        min_frames=MIN_WS_TELEMETRY_FRAMES_COUNT,
                        min_pieces=MIN_PCS2_PIECES_COUNT,
                        require_v2=True,
                        timeout_s=WS_WAIT_TIMEOUT_S,
                    )
                check1 = grade_studio_health(
                    root_status=root_status,
                    root_bytes=len(root_body),
                    drive_status=drive_status,
                    drive_bytes=len(drive_body),
                    capabilities=caps if isinstance(caps, Mapping) else None,
                    field_glb_status=field_status,
                    field_glb_magic_ok=field_body.startswith(GLB_MAGIC_BYTES),
                    field_glb_bytes=len(field_body),
                    robot_glb_status=robot_status,
                    robot_glb_magic_ok=robot_body.startswith(GLB_MAGIC_BYTES),
                    robot_glb_bytes=len(robot_body),
                    scene_status=scene_status,
                    scene_doc=scene_doc if isinstance(scene_doc, Mapping) else None,
                    ws_handshake_ok=ws.handshake_ok,
                    ws_frame_count=ws.total_frame_count,
                    ws_pieces_count=ws.pieces.pieces_count,
                    ws_pcs2_frames_seen=ws.pieces.v2_frames_seen,
                    ws_piece_classes=ws.pieces.classes,
                )

            stats = SimDsStats()
            neutral_teleop = build_sim_ds_payload(mode="teleop", enabled=True)
            drive_sim_ds_phase(client, stats, neutral_teleop, DRIVE_ARM_DURATION_S)
            active_start_ns, _ = drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(0.0, DRIVE_FORWARD_AXIS_CMD, 0.0, 0.0, 0.0, 0.0),
                ),
                DRIVE_FORWARD_DURATION_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(DRIVE_STRAFE_AXIS_CMD, 0.0, 0.0, 0.0, 0.0, 0.0),
                ),
                DRIVE_STRAFE_DURATION_S,
            )
            _, active_end_ns = drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(0.0, 0.0, DRIVE_YAW_AXIS_CMD, 0.0, 0.0, 0.0),
                ),
                DRIVE_YAW_DURATION_S,
            )
            drive_sim_ds_phase(client, stats, neutral_teleop, DRIVE_NEUTRAL_DURATION_S)
            _, disable_end_ns = drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="disabled", enabled=False, override_joysticks=False
                ),
                DRIVE_DISABLE_DURATION_S,
            )
            status, body, latency_ms = client.post_sim_ds(
                build_sim_ds_payload(
                    mode="disabled", enabled=False, release=True, override_joysticks=False
                )
            )
            stats.record(status, body, latency_ms)

        health = finish_session(session)
        assert session.session_dir is not None
        baseline_ns = sim_harness.log_baseline_ns(session.session_dir)
        rows = session.dump_jsonl(
            nodes=("telemetry", "hardware_node"),
            topics=("/sim/state/chassis", "/hw/state"),
            timeout_s=LOG_DUMP_TIMEOUT_S,
        )
        hw_state_samples = sum(
            1
            for r in rows
            if r.get("process") == "hardware_node"
            and r.get("topic") == "/hw/state"
            and r.get("kind") == "SEND"
        )
        disable_end_ms = to_tlog_ms(disable_end_ns, baseline_ns)
        chassis = extract_chassis_metrics(
            decode_chassis_rows(rows),
            active_start_ms=to_tlog_ms(active_start_ns, baseline_ns),
            active_end_ms=to_tlog_ms(active_end_ns, baseline_ns),
            settled_start_ms=disable_end_ms - DRIVE_SETTLE_TAIL_MS,
            settled_end_ms=disable_end_ms,
        )
        check2 = grade_drive_fidelity(
            post_count=stats.post_count,
            http_error_count=stats.http_error_count,
            monotonic_sequence=stats.monotonic_sequence,
            p95_latency_ms=stats.p95_latency_ms(),
            chassis=chassis,
            hw_state_samples=hw_state_samples,
            health=health,
        )
        if check1.passed and check2.passed:
            session.mark_success()
        return check1, check2


def run_piece_interaction_check(
    assets: SimAssets, perturbation_args: Sequence[str]
) -> CheckResult:
    """Execute Check 3 — Coral+Algae field interaction, pacing & sleep recovery."""
    with isolated_session(
        assets,
        start_pose=INTERACTION_START_POSE,
        perturbation_args=perturbation_args,
        namespace_prefix="simtest-c3",
    ) as (session, port):
        with StudioClient(port) as client, TelemetryWsClient(port, "/telemetry") as ws:
            if ws.handshake_ok:
                ws.wait_for_telemetry(
                    min_frames=1,
                    min_pieces=MIN_PCS2_PIECES_COUNT,
                    require_v2=True,
                    timeout_s=WS_WAIT_TIMEOUT_S,
                )
            stats = SimDsStats()
            neutral_teleop = build_sim_ds_payload(mode="teleop", enabled=True)
            drive_sim_ds_phase(
                client, stats, neutral_teleop, INTERACTION_ARM_DURATION_S, ws_client=ws
            )
            drive_start_ns, _ = drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(0.0, INTERACTION_DRIVE_AXIS_CMD, 0.0, 0.0, 0.0, 0.0),
                ),
                INTERACTION_DRIVE_DURATION_S,
                ws_client=ws,
            )
            drive_sim_ds_phase(
                client, stats, neutral_teleop, INTERACTION_BRAKE_DURATION_S, ws_client=ws
            )
            park_start_ns, park_end_ns = drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="disabled", enabled=False, override_joysticks=False
                ),
                INTERACTION_PARK_DURATION_S,
                ws_client=ws,
            )
            ws.drain(timeout_s=0.05)
            moved_coral = ws.pieces.moved_count(
                PIECE_MOVE_THRESHOLD_MM, shape=CORAL_PIECE_SHAPES
            )
            moved_algae = ws.pieces.moved_count(
                PIECE_MOVE_THRESHOLD_MM, shape=PIECE_SHAPE_SPHERE
            )
            max_disp_mm = ws.pieces.max_displacement_mm()

        health = finish_session(session)
        gateway_metrics = parse_sim_gateway_log(read_gateway_log(session))
        assert session.session_dir is not None
        baseline_ns = sim_harness.log_baseline_ns(session.session_dir)
        rows = session.dump_jsonl(
            nodes=("telemetry", "hardware_node"),
            topics=("/sim/state/chassis", "/hw/state"),
            timeout_s=LOG_DUMP_TIMEOUT_S,
        )
        hw_timestamps_ms = [
            float(r["now_ms"])
            for r in rows
            if r.get("process") == "hardware_node"
            and r.get("topic") == "/hw/state"
            and r.get("kind") == "SEND"
        ]
        park_start_ms = to_tlog_ms(park_start_ns, baseline_ns)
        park_end_ms = to_tlog_ms(park_end_ns, baseline_ns)
        recovery_cadence = compute_hw_state_cadence(
            hw_timestamps_ms,
            start_ms=park_start_ms + INTERACTION_RECOVERY_SKIP_MS,
            end_ms=park_end_ms,
        )
        chassis = extract_chassis_metrics(
            decode_chassis_rows(rows),
            active_start_ms=to_tlog_ms(drive_start_ns, baseline_ns),
            active_end_ms=park_end_ms,
        )
        check3 = grade_piece_interaction(
            gateway=gateway_metrics,
            recovery_cadence=recovery_cadence,
            chassis=chassis,
            moved_coral_count=moved_coral,
            moved_algae_count=moved_algae,
            max_piece_disp_mm=max_disp_mm,
            health=health,
        )
        if check3.passed:
            session.mark_success()
        return check3


def run_acceptance_suite(
    *,
    tier: gauntlet.PerturbationTier = DEFAULT_TIER,
    seed: int = DEFAULT_SEED,
) -> SuiteReport:
    """Run all five live Sim Tester checks end-to-end and return a `SuiteReport`."""
    started_s = time.monotonic()
    assets = resolve_sim_assets()
    episode = build_perturbation_episode(
        tier, seed, (assets.config_path, assets.robot_xml_path)
    )
    pert_args = tuple(episode.perturbation.to_gateway_args())
    check1, check2 = run_studio_and_drive_checks(assets, pert_args)
    check3 = run_piece_interaction_check(assets, pert_args)
    check4 = run_teleop_scoring_checks(assets, pert_args)
    check5 = run_autonomous_selector_check(assets, pert_args)
    return SuiteReport(
        tier=tier.value,
        seed=seed,
        gateway_perturbation_args=pert_args,
        checks=(check1, check2, check3, check4, check5),
        wall_duration_s=time.monotonic() - started_s,
    )


def _parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="End-to-end live Sim Tester for the 2025 REEFSCAPE robot stack."
    )
    parser.add_argument(
        "--tier",
        choices=("T0", "T1", "T2"),
        default=DEFAULT_TIER.value,
        help="Gauntlet domain-randomization tier (default: T0).",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=DEFAULT_SEED,
        help="Deterministic perturbation seed (default: 1).",
    )
    parser.add_argument(
        "--json",
        dest="json_path",
        default=None,
        help="Optional path to write machine-readable JSON scorecard.",
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_args(argv)
    if args.seed < 0:
        print("sim_tester: --seed must be non-negative", file=sys.stderr)
        return 2
    tier = gauntlet.PerturbationTier[args.tier]
    report = run_acceptance_suite(tier=tier, seed=args.seed)
    print(format_scorecard(report), flush=True)
    if args.json_path:
        out_path = Path(args.json_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(report.to_dict(), indent=2) + "\n", encoding="utf-8")
    return 0 if report.passed else 1


if __name__ == "__main__":
    sys.exit(main())
