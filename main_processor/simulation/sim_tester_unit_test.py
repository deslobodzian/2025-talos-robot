"""Fast hermetic unit tests for 2025 REEFSCAPE Sim Tester decoders & graders."""

from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path
import struct
import tempfile
import unittest

from frc.simulation import gauntlet

import sim_tester
import sim_tester_client as client_mod
import sim_tester_grading as grading
import sim_tester_metrics as metrics


def _make_ws_frame(opcode: int, payload: bytes) -> bytes:
    header = bytearray([metrics.WS_FIN_BIT | opcode])
    n = len(payload)
    if n < 126:
        header.append(n)
    elif n < 65536:
        header.append(126)
        header.extend(struct.pack("!H", n))
    else:
        header.append(127)
        header.extend(struct.pack("!Q", n))
    return bytes(header) + payload


def _make_pcs1_frame(
    *,
    is_keyframe: bool,
    pieces_count: int,
    radius_m: float,
    sample_time_ns: int,
    records: list[tuple[int, bool, int, int, int]],
) -> bytes:
    flags = metrics.PCS_KEYFRAME_FLAG if is_keyframe else 0
    buf = bytearray()
    buf.extend(metrics.PCS1_MAGIC_BYTES)
    buf.extend(
        struct.pack(
            "<BBHIfQ",
            flags,
            0,
            len(records),
            pieces_count,
            radius_m,
            sample_time_ns,
        )
    )
    for idx, in_play, x_mm, y_mm, z_mm in records:
        p_flags = metrics.PCS_IN_PLAY_FLAG if in_play else 0
        buf.extend(struct.pack("<HBBiii", idx, p_flags, 0, x_mm, y_mm, z_mm))
    return bytes(buf)


def _make_pcs2_frame(
    *,
    is_keyframe: bool,
    pieces_count: int,
    radius_m: float,
    sample_time_ns: int,
    classes: list[tuple[int, float, float, int]],
    records: list[tuple[int, bool, int, int, int, int, tuple[int, int, int, int]]],
) -> bytes:
    flags = metrics.PCS_KEYFRAME_FLAG if is_keyframe else 0
    buf = bytearray()
    buf.extend(metrics.PCS2_MAGIC_BYTES)
    buf.extend(
        struct.pack(
            "<BBHIfQ",
            flags,
            len(classes) if is_keyframe else 0,
            len(records),
            pieces_count,
            radius_m,
            sample_time_ns,
        )
    )
    if is_keyframe:
        for shape, cr, ch, rgba in classes:
            buf.extend(struct.pack("<BBBBffI", shape, 0, 0, 0, cr, ch, rgba))
    for idx, in_play, cid, x_mm, y_mm, z_mm, (qw, qx, qy, qz) in records:
        p_flags = metrics.PCS_IN_PLAY_FLAG if in_play else 0
        buf.extend(
            struct.pack(
                "<HBBiii4h", idx, p_flags, cid, x_mm, y_mm, z_mm, qw, qx, qy, qz
            )
        )
    return bytes(buf)


def _healthy_process_summary() -> metrics.ProcessHealthSummary:
    return metrics.ProcessHealthSummary(
        launcher_rc=0,
        node_count=17,
        nonzero_exit_nodes=(),
        recorder_failed_nodes=(),
        restarted_nodes=(),
    )


def _make_passing_auto_runs() -> list[
    tuple[metrics.ReefscapeAutoRunMetrics, metrics.SimGatewayLogMetrics, metrics.ProcessHealthSummary]
]:
    gw = metrics.SimGatewayLogMetrics(
        has_clock_summary=True,
        stepped_s=10.0,
        dropped_s=0.1,
        dropped_ticks=2,
        realtime_ratio=0.99,
        dilation_report_count=0,
        overspeed_excursions=0,
        blue_points_count=0,
        red_points_count=0,
        shots_count=0,
        fatal_warnings=(),
    )
    hp = _healthy_process_summary()
    specs = (
        ("none", 0.05, 0, 0.01, 1.6241),
        ("taxi", 1.80, 0, 1.35, 2.9741),
        ("preload_l4", 3.50, 8, 1.40, 2.5741),
        ("reef_coral_cycle", 12.20, 16, 6.20, 2.5741),
        ("coral_and_algae_cycle", 13.40, 14, 5.50, 2.7866),
        ("ground_coral_cycle", 12.90, 14, 5.90, 5.2829),
    )
    runs = []
    for idx, (name, comp_s, pts, disp_m, end_x) in enumerate(specs):
        runs.append(
            (
                metrics.ReefscapeAutoRunMetrics(
                    routine_name=name,
                    all_finite=True,
                    completed_to_hold=True,
                    completion_time_s=comp_s,
                    aborted=False,
                    final_phase="HOLD",
                    routine_index_unchanged=True,
                    observed_routine_indices=(idx,),
                    blue_points_count=pts,
                    max_displacement_m=disp_m,
                    end_x_m=end_x,
                    end_y_m=0.0,
                    end_yaw_rad=0.0,
                    superstructure_goals_seen=("CORAL_L4",),
                ),
                replace(gw, blue_points_count=pts),
                hp,
            )
        )
    return runs


class SimTesterUnitTest(unittest.TestCase):
    """Hermetic unit tests for 2025 Sim Tester parsers, PCS2 decoders, and graders."""

    # REQ-DEV-05, REQ-DEV-37
    def test_parse_sim_gateway_log_healthy_and_fatal(self):
        log_text = "\n".join(
            [
                "sim_gateway: backend=mujoco sleeping=on",
                "mujoco_gateway: time dilation: stepped_s=1.800 dropped_s=0.200 dropped_ticks=4",
                "mujoco_gateway: stepped_s=5.700 dropped_s=0.300 dropped_ticks=6 "
                "overspeed_excursions=0 period=Teleop blue_points=11 red_points=0 shots=2",
            ]
        )
        parsed = metrics.parse_sim_gateway_log(log_text)
        self.assertTrue(parsed.has_clock_summary)
        self.assertAlmostEqual(parsed.stepped_s, 5.7, places=6)
        self.assertAlmostEqual(parsed.dropped_s, 0.3, places=6)
        self.assertEqual(parsed.dropped_ticks, 6)
        self.assertAlmostEqual(parsed.realtime_ratio, 0.95, places=6)
        self.assertEqual(parsed.dilation_report_count, 1)
        self.assertEqual(parsed.blue_points_count, 11)
        self.assertEqual(parsed.shots_count, 2)
        self.assertEqual(parsed.fatal_warnings, ())

        bad_parsed = metrics.parse_sim_gateway_log(
            "mujoco plant: MuJoCo error in mj_step\nmjWARN_CONTACTFULL overflow\n"
        )
        self.assertFalse(bad_parsed.has_clock_summary)
        self.assertEqual(bad_parsed.realtime_ratio, 0.0)
        self.assertEqual(len(bad_parsed.fatal_warnings), 2)

    # REQ-DEV-37, REQ-SAFE-33
    def test_compute_hw_state_cadence(self):
        ts = [float(i * 5) for i in range(120)]
        cadence = metrics.compute_hw_state_cadence(ts, start_ms=100.0, end_ms=595.0)
        self.assertTrue(cadence.monotonic)
        self.assertEqual(cadence.sample_count, 100)
        self.assertAlmostEqual(cadence.median_dt_ms, 5.0, places=6)
        self.assertAlmostEqual(cadence.p95_dt_ms, 5.0, places=6)
        self.assertAlmostEqual(cadence.effective_hz, 200.0, places=3)

        stalled = [0.0, 25.0, 60.0]
        bad_cad = metrics.compute_hw_state_cadence(stalled)
        self.assertGreater(bad_cad.median_dt_ms, 20.0)

    # REQ-DEV-38
    def test_decode_pcs1_and_pcs2_dual_coral_and_algae(self):
        pcs1_payload = _make_pcs1_frame(
            is_keyframe=True,
            pieces_count=2,
            radius_m=0.075,
            sample_time_ns=1_000_000,
            records=[(0, True, 1000, 2000, 100), (1, True, 1500, 2000, 100)],
        )
        pcs1 = metrics.decode_pcs_frame(pcs1_payload)
        self.assertIsNotNone(pcs1)
        assert pcs1 is not None
        self.assertFalse(pcs1.is_v2)
        self.assertTrue(pcs1.is_keyframe)
        self.assertEqual(pcs1.pieces_count, 2)

        classes = [
            (metrics.PIECE_SHAPE_CYLINDER, 0.05715, 0.151, 0xF0F5FAFF),
            (metrics.PIECE_SHAPE_SPHERE, 0.206375, 0.0, 0x14B8A6FF),
        ]
        pcs2_key = _make_pcs2_frame(
            is_keyframe=True,
            pieces_count=49,
            radius_m=0.05715,
            sample_time_ns=2_000_000,
            classes=classes,
            records=[
                (0, True, 0, 1219, 2197, 151, (32767, 0, 0, 0)),
                (31, True, 1, 1570, 2197, 206, (0, 32767, 0, 0)),
            ],
        )
        pcs2_delta = _make_pcs2_frame(
            is_keyframe=False,
            pieces_count=49,
            radius_m=0.05715,
            sample_time_ns=3_000_000,
            classes=[],
            records=[
                (0, True, 0, 1400, 2197, 151, (23170, 0, 23170, 0)),
                (31, True, 1, 1800, 2250, 206, (32767, 0, 0, 0)),
            ],
        )
        f1 = metrics.decode_pcs_frame(pcs2_key)
        f2 = metrics.decode_pcs_frame(pcs2_delta)
        self.assertIsNotNone(f1)
        self.assertIsNotNone(f2)
        assert f1 is not None and f2 is not None
        self.assertTrue(f1.is_v2)
        self.assertEqual(len(f1.classes), 2)
        self.assertAlmostEqual(f1.classes[0].half_length_m, 0.151, places=5)
        self.assertAlmostEqual(f1.classes[1].radius_m, 0.206375, places=5)

        tracker = metrics.PiecesTracker()
        tracker.ingest(f1)
        tracker.ingest(f2)
        self.assertTrue(tracker.has_dual_coral_and_algae_classes())
        self.assertEqual(tracker.moved_count(50.0, shape=metrics.PIECE_SHAPE_CYLINDER), 1)
        self.assertEqual(tracker.moved_count(50.0, shape=metrics.PIECE_SHAPE_SPHERE), 1)
        self.assertGreater(tracker.max_displacement_mm(), 200.0)
        self.assertIsNone(metrics.decode_pcs_frame(b"BAD!" + b"\x00" * 24))
        self.assertIsNone(metrics.decode_pcs_frame(pcs2_key[:-1]))

        ws_buf = bytearray(_make_ws_frame(metrics.WS_OPCODE_BINARY, pcs2_key))
        frames = metrics.parse_ws_frames(ws_buf)
        self.assertEqual(len(frames), 1)
        self.assertEqual(len(ws_buf), 0)

    # REQ-R4, REQ-DEV-43
    def test_extract_reefscape_auto_metrics_and_check_graders(self):
        rows = [
            {
                "process": "autonomous",
                "topic": "/autonomous/state",
                "kind": "SEND",
                "now_ms": 1000.0,
                "decoded": "{phase:DRIVING, routine_index:2}",
            },
            {
                "process": "autonomous",
                "topic": "/autonomous/state",
                "kind": "SEND",
                "now_ms": 4200.0,
                "decoded": "{phase:HOLD, routine_index:2}",
            },
            {
                "process": "superstructure",
                "topic": "/superstructure/state",
                "kind": "SEND",
                "now_ms": 2500.0,
                "decoded": "{goal:CORAL_L4, achieved_goal:CORAL_L4, at_goal:true}",
            },
            {
                "process": "telemetry",
                "topic": "/sim/state/chassis",
                "kind": "MESSAGE",
                "now_ms": 1000.0,
                "decoded": "{x_m:1.6241, y_m:0.0, yaw_rad:0.0}",
            },
            {
                "process": "telemetry",
                "topic": "/sim/state/chassis",
                "kind": "MESSAGE",
                "now_ms": 4200.0,
                "decoded": "{x_m:2.5741, y_m:0.1643, yaw_rad:0.0}",
            },
            {
                "process": "telemetry",
                "topic": "/sim/state/match",
                "kind": "MESSAGE",
                "now_ms": 4500.0,
                "decoded": "{blue_points_count:8}",
            },
        ]
        auto_m = metrics.extract_reefscape_auto_metrics_from_rows(
            rows,
            routine_name="preload_l4",
            auto_start_ms=1000.0,
            auto_end_ms=4300.0,
            tail_end_ms=5000.0,
            expected_routine_index=2,
        )
        self.assertTrue(auto_m.completed_to_hold)
        self.assertAlmostEqual(auto_m.completion_time_s, 3.2, places=3)
        self.assertTrue(auto_m.routine_index_unchanged)
        self.assertEqual(auto_m.blue_points_count, 8)
        self.assertIn("CORAL_L4", auto_m.superstructure_goals_seen)

        # C1 pass & fail (missing cylinder class)
        classes = (
            metrics.PieceClassInfo(metrics.PIECE_SHAPE_CYLINDER, 0.057, 0.151, 1),
            metrics.PieceClassInfo(metrics.PIECE_SHAPE_SPHERE, 0.206, 0.0, 2),
        )
        c1_ok = grading.grade_studio_health(
            root_status=200,
            root_bytes=512,
            drive_status=200,
            drive_bytes=512,
            capabilities={
                "simulation": True,
                "sim_ds_enabled": True,
                "field_glb": "/field.glb",
                "robot_glb": "/robot.glb",
            },
            field_glb_status=200,
            field_glb_magic_ok=True,
            field_glb_bytes=4096,
            robot_glb_status=200,
            robot_glb_magic_ok=True,
            robot_glb_bytes=4096,
            scene_status=200,
            scene_doc={"field": {"length_m": 17.548, "width_m": 8.052, "geoms": [{}]}, "robot": {}},
            ws_handshake_ok=True,
            ws_frame_count=5,
            ws_pieces_count=49,
            ws_pcs2_frames_seen=2,
            ws_piece_classes=classes,
        )
        self.assertTrue(c1_ok.passed)
        c1_bad = grading.grade_studio_health(
            root_status=200,
            root_bytes=512,
            drive_status=200,
            drive_bytes=512,
            capabilities={"simulation": True, "sim_ds_enabled": True},
            field_glb_status=200,
            field_glb_magic_ok=True,
            field_glb_bytes=4096,
            robot_glb_status=404,
            robot_glb_magic_ok=False,
            robot_glb_bytes=0,
            scene_status=200,
            scene_doc={"field": {"length_m": 17.548, "width_m": 8.052, "geoms": [{}]}, "robot": {}},
            ws_handshake_ok=True,
            ws_frame_count=5,
            ws_pieces_count=49,
            ws_pcs2_frames_seen=2,
            ws_piece_classes=classes[:1],
        )
        self.assertFalse(c1_bad.passed)

        # C4 pass & fail
        hp = _healthy_process_summary()
        c4_ok = grading.grade_teleop_scoring(
            coral_l4_goal_seen=True,
            coral_ejected=True,
            coral_blue_points=5,
            coral_health=hp,
            algae_strip_seen=True,
            algae_ejected=True,
            algae_blue_points=6,
            algae_health=hp,
        )
        self.assertTrue(c4_ok.passed)
        c4_bad = grading.grade_teleop_scoring(
            coral_l4_goal_seen=True,
            coral_ejected=True,
            coral_blue_points=0,
            coral_health=hp,
            algae_strip_seen=True,
            algae_ejected=True,
            algae_blue_points=6,
            algae_health=hp,
        )
        self.assertFalse(c4_bad.passed)

        # C5 pass & 409 fail across all 6 routines
        runs = _make_passing_auto_runs()
        auto_doc = {
            "writes_enabled": True,
            "active_fresh": True,
            "active_index": 2,
            "phase": "IDLE",
            "disabled_gate": {"allowed": True},
            "routines": [{"index": i, "name": n} for i, n in enumerate(grading.AUTO_ALL_ROUTINES)],
        }
        c5_ok = grading.grade_autonomous_and_selector(
            disabled_auto_status=200,
            disabled_auto_doc=auto_doc,
            disabled_select_status=200,
            after_select_doc=auto_doc,
            expected_selected_index=2,
            enabled_select_status=409,
            enabled_auto_doc=auto_doc,
            routine_runs=runs,
        )
        self.assertTrue(c5_ok.passed)
        c5_bad = grading.grade_autonomous_and_selector(
            disabled_auto_status=200,
            disabled_auto_doc=auto_doc,
            disabled_select_status=200,
            after_select_doc=auto_doc,
            expected_selected_index=2,
            enabled_select_status=200,
            enabled_auto_doc=auto_doc,
            routine_runs=runs[:-1],
        )
        self.assertFalse(c5_bad.passed)

        report = grading.SuiteReport(
            tier="T0",
            seed=1,
            gateway_perturbation_args=(),
            checks=(c1_ok, c4_ok, c5_ok),
            wall_duration_s=12.5,
        )
        card = grading.format_scorecard(report)
        self.assertIn("2025 REEFSCAPE LIVE SIM TESTER SCORECARD  [PASS]", card)

    # REQ-DEV-05, REQ-SAFE-49
    def test_sim_ds_stats_and_gauntlet_tiers(self):
        stats = client_mod.SimDsStats()
        stats.record(200, {"ok": True, "sequence": 1}, 2.0)
        stats.record(200, {"ok": True, "sequence": 2}, 4.0)
        self.assertTrue(stats.monotonic_sequence)
        self.assertEqual(stats.http_error_count, 0)
        payload = client_mod.build_sim_ds_payload(mode="teleop", enabled=True, buttons=5)
        self.assertTrue(payload["enabled"])
        self.assertEqual(payload["joysticks"][0]["buttons"], 5)

        with tempfile.TemporaryDirectory() as tmp:
            scene = Path(tmp) / "scene.xml"
            scene.write_text("<mujoco/>", encoding="utf-8")
            t0 = sim_tester.build_perturbation_episode(
                gauntlet.PerturbationTier.T0, 1, (scene,)
            )
            t1_a = sim_tester.build_perturbation_episode(
                gauntlet.PerturbationTier.T1, 7, (scene,)
            )
            t1_b = sim_tester.build_perturbation_episode(
                gauntlet.PerturbationTier.T1, 7, (scene,)
            )
            self.assertEqual(t0.perturbation.to_gateway_args(), [])
            self.assertEqual(
                t1_a.perturbation.to_gateway_args(),
                t1_b.perturbation.to_gateway_args(),
            )
            self.assertGreater(len(t1_a.perturbation.to_gateway_args()), 0)


if __name__ == "__main__":
    unittest.main()
