"""Bounded 2025-robot scripted match proving startup/shutdown and teleop eject/drive gating."""

import unittest

from frc.simulation import sim_harness


class FullStackSimulation(unittest.TestCase):
    # REQ-R3, REQ-DEV-05, REQ-SAFE-33
    def test_scripted_match_starts_cleanly_and_gates_coral_eject(self):
        root = sim_harness.workspace()
        config_dir = root / "main_processor/configuration"
        config = config_dir / "robot_physics_sim.toml"
        layout = sim_harness.device_layout(config_dir / "robot.toml")
        drive_ids = [
            i
            for i, sub, name, kind in layout
            if sub == "drivetrain"
            and kind == "motors"
            and name.endswith("_drive")
        ]
        coral_roller_id = next(
            i
            for i, sub, name, kind in layout
            if sub == "end_effector"
            and name == "coral_roller"
            and kind == "motors"
        )
        gateway_args = (
            "--physics",
            "--mode-schedule",
            "disabled:0.5,auto:0.5,teleop:4.0,disabled:0.5",
            "--joystick-schedule",
            "0:axes=0,0,0;buttons=0;pov=-1|"
            "1.2:axes=0,-0.6,0;buttons=16;pov=-1|"
            "2.8:axes=0,-0.6,0;buttons=4;pov=-1",
        )
        with sim_harness.SimSession(
            config,
            duration_s=6,
            gateway_args=gateway_args,
            namespace_prefix="full-stack-2025",
            tmp_prefix="talos-scripted-match-2025-",
        ) as session:
            session.wait_for_manifest(timeout_s=15)
            rc = session.wait(timeout_s=25)
            diagnostics = session.diagnostics
            self.assertEqual(rc, 0, diagnostics)
            manifests = list(session.output_dir.glob("*/manifest.json"))
            self.assertEqual(len(manifests), 1, diagnostics)
            manifest = session.read_manifest()
            sim_harness.assert_realtime(self, diagnostics, manifest)
            for name, node in session.read_nodes().items():
                self.assertEqual(node["exit_code"], 0, f"{name}: {diagnostics}")
                self.assertFalse(
                    node["recorder_failed"], f"{name}: {diagnostics}"
                )
                self.assertEqual(
                    node["restart_count"], 0, f"{name}: {diagnostics}"
                )
            rows = session.dump_jsonl(
                nodes=("drivetrain", "end_effector", "superstructure"),
                topics=(
                    "/hw/request/drivetrain",
                    "/hw/request/end_effector",
                    "/superstructure/state",
                    "/hw/state/driver_station",
                ),
                timeout_s=10,
                save_to=session.tmp_dir / "match.jsonl",
            )
            requests = [
                r
                for r in rows
                if r["process"] == "drivetrain"
                and r["topic"] == "/hw/request/drivetrain"
                and r["kind"] == "SEND"
            ]
            ds = [
                r
                for r in rows
                if r["process"] == "drivetrain"
                and r["topic"] == "/hw/state/driver_station"
                and r["kind"] == "MESSAGE"
            ]
            self.assertGreater(len(ds), 100)
            ee_requests = [
                r
                for r in rows
                if r["process"] == "end_effector"
                and r["topic"] == "/hw/request/end_effector"
                and r["kind"] == "SEND"
            ]
            l2_toggle_ms = next(
                r["now_ms"] for r in ds if sim_harness.ds_buttons(r) == 16
            )
            eject_ms = next(
                r["now_ms"] for r in ds if sim_harness.ds_buttons(r) == 4
            )
            # Before Button 3 (EJECT) is pressed, coral_roller must not command
            # eject velocity (< 0 rps).
            pre_eject = sim_harness.assert_window(
                self, ee_requests, l2_toggle_ms + 80, eject_ms - 20
            )
            self.assertTrue(
                all(
                    sim_harness.motor_requests(r)[coral_roller_id][0] != "velocity"
                    or sim_harness.motor_requests(r)[coral_roller_id][2] >= 0.0
                    for r in pre_eject
                ),
                "coral_roller commanded reverse eject before Button 3",
            )
            ejecting = sim_harness.assert_window(
                self, ee_requests, eject_ms + 80, eject_ms + 400
            )
            self.assertTrue(
                any(
                    sim_harness.motor_requests(r)[coral_roller_id][0] == "velocity"
                    and sim_harness.motor_requests(r)[coral_roller_id][2] <= -10.0
                    for r in ejecting
                ),
                "held Button 3 (EJECT) did not command coral_roller eject velocity",
            )
            sim_harness.assert_driving(
                self, requests, l2_toggle_ms + 100, l2_toggle_ms + 400, drive_ids
            )
            session.mark_success()


if __name__ == "__main__":
    unittest.main()
