"""Session orchestration and C4/C5 live scenario runners for 2025 Sim Tester.

Contains isolated `SimSession` launch/shutdown helpers, Virtual DS pacing,
Check 4 (Teleop Coral L4 & Algae Reef L3 Strip/Processor), and Check 5
(Studio `/api/auto` & `/api/auto/select` + all 5 autonomous routines).

REQ-R2, REQ-R3, REQ-R4, REQ-DEV-05, REQ-DEV-37, REQ-DEV-43, REQ-SAFE-33,
REQ-SAFE-49.
"""

from __future__ import annotations

from collections.abc import Iterator, Mapping, Sequence
import contextlib
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import shutil
import tempfile
import time
from typing import Any

from frc.simulation import gauntlet, sim_harness
from python.runfiles import runfiles

from sim_tester_client import (
    SimDsStats,
    StudioClient,
    TelemetryWsClient,
    build_sim_ds_payload,
)
from sim_tester_grading import (
    AUTO_ALL_ROUTINES,
    CheckResult,
    grade_autonomous_and_selector,
    grade_teleop_scoring,
)
from sim_tester_metrics import (
    ProcessHealthSummary,
    decode_flatbuffer_struct,
    extract_reefscape_auto_metrics_from_rows,
    parse_sim_gateway_log,
    summarize_process_health,
)

# --- Operational & scenario constants (explicit unit suffixes) --------------

STARTUP_MANIFEST_TIMEOUT_S = 25.0
BRIDGE_READY_TIMEOUT_S = 15.0
BRIDGE_POLL_INTERVAL_S = 0.05
SESSION_STOP_TIMEOUT_S = 20.0
SESSION_BACKSTOP_DURATION_S = 45.0
LOG_DUMP_TIMEOUT_S = 20.0
SIM_DS_DISABLED_SCHEDULE = "disabled:60"
SIM_DS_PERIOD_S = 0.020  # 50 Hz Virtual Driver Station heartbeat
NS_PER_MS = 1_000_000.0

# Poses are in the field frame: origin at the field centre, +X to the Blue wall.
# Check 4a (Virtual DS Teleop Coral L4 Score): the arm starts level, the claw
# 1.05 m ahead of the robot's centre, so start clear of the Reef's face at
# x = 3.4533 m, lift to CORAL_L4, then drive to autonomous.toml's x = 2.9072 m.
CORAL_START_POSE = "2.3000,0.1643,0.0"
CORAL_HANDOFF_WAIT_S = 0.35
CORAL_BUTTON_PULSE_S = 0.14
CORAL_LIFT_WAIT_S = 1.90
CORAL_APPROACH_AXIS_Y = -0.32
CORAL_APPROACH_DURATION_S = 1.22
CORAL_APPROACH_SETTLE_S = 0.30
CORAL_EJECT_DURATION_S = 0.65
CORAL_SETTLE_TAIL_S = 1.60
TELEOP_BUTTON_CORAL_L4_MASK = 1
TELEOP_BUTTON_EJECT_MASK = 4
EJECT_WHEEL_MIN_RPS = 10.0

# Check 4b (Virtual DS Teleop Algae Reef L2 Strip + Processor Score).
# Official FE-2025 Face 3 (Blue Tag 21) holds Reef Algae at L2 (z = 0.909 m).
ALGAE_START_POSE = "2.2500,0.0,0.0"
ALGAE_ARM_WAIT_S = 0.25
ALGAE_CLEAR_PRELOAD_S = 0.35
ALGAE_PREPARE_L2_S = 1.35
ALGAE_STRIP_APPROACH_S = 0.74
ALGAE_STRIP_SETTLE_S = 0.35
ALGAE_BACKOFF_S = 0.60
ALGAE_TRANSLATE_SOUTH_S = 1.65
ALGAE_TURN_SOUTH_S = 0.65
ALGAE_APPROACH_PROCESSOR_S = 0.72
ALGAE_EJECT_S = 0.80
ALGAE_SETTLE_TAIL_S = 1.40
TELEOP_BUTTON_ALGAE_REEF_L2_MASK = 64
TELEOP_BUTTON_ALGAE_PROCESSOR_MASK = 128

# Check 5 (Autonomous Selector + All 6 Routines): shared Blue start pose.
AUTO_START_POSE = "1.6241,0.0,0.0"
AUTO_DISABLED_IDLE_TIMEOUT_S = 8.0
AUTO_DISABLED_SETTLE_S = 0.80
AUTO_SELECT_SETTLE_S = 0.30
AUTO_ENABLED_PROBE_DELAY_S = 1.00
AUTO_MAX_RUN_WINDOW_S = 16.00
AUTO_HOLD_EXTRA_S = 0.40
AUTO_FLIGHT_TAIL_S = 1.50
AUTO_BACKSTOP_DURATION_S = 45.0
AUTO_SELECTOR_PROBE_ROUTINE = "preload_l4"
AUTO_SELECTOR_ALT_ROUTINE = "none"

GAUNTLET_TASK_ID = "sim_tester_2025"
CONFIG_REL_PATH = "main_processor/configuration/robot_physics_sim.toml"
BASE_CONFIG_REL_PATH = "main_processor/configuration/robot.toml"
ROBOT_XML_REL_PATH = "main_processor/configuration/mujoco/robot.xml"
FIELD_LAYOUT_REL_PATH = "main_processor/vision/data/2025-reefscape-welded-centre.json"

_LISTENING_PORT_RE = re.compile(r"^listening\s+([0-9]+)\s*$", re.MULTILINE)
_DISALLOWED_CHILD_ENV_VARS = ("THEIA_TALOS_KEEP_HTTP_PORT",)


@dataclass(frozen=True)
class SimAssets:
    """Resolved runfiles paths for launching the isolated 2025 simulation."""

    workspace_root: Path
    config_path: Path
    base_config_path: Path
    robot_xml_path: Path
    field_layout_path: Path
    launcher_binary: Path
    log_dump_binary: Path
    runfiles_env: Mapping[str, str]


def _resolve_tool(
    resolver: Any, env_var: str, fallback_rlocations: Sequence[str]
) -> Path:
    if env_var in os.environ:
        return sim_harness.talos_binary(env_var)
    if resolver is not None:
        for candidate in fallback_rlocations:
            found = resolver.Rlocation(candidate)
            if found:
                return Path(found)
    raise RuntimeError(f"unable to locate tool {env_var} in Bazel runfiles")


def resolve_sim_assets() -> SimAssets:
    """Resolve Bazel runfiles root, configs, and binaries under test or run."""
    resolver = runfiles.Create()
    runfiles_env: dict[str, str] = (
        dict(resolver.EnvVars()) if resolver is not None else {}
    )
    candidates: list[Path] = []
    test_srcdir = os.environ.get("TEST_SRCDIR")
    test_workspace = os.environ.get("TEST_WORKSPACE")
    if test_srcdir and test_workspace:
        candidates.append(Path(test_srcdir) / test_workspace)
    runfiles_dir = os.environ.get("RUNFILES_DIR") or runfiles_env.get("RUNFILES_DIR")
    if runfiles_dir:
        candidates.append(Path(runfiles_dir) / "_main")
    candidates.append(Path(__file__).parents[2])

    root: Path | None = None
    for candidate in candidates:
        if (candidate / CONFIG_REL_PATH).is_file() and (
            candidate / "studio_webroot"
        ).exists():
            root = candidate
            break
    if root is None:
        for candidate in candidates:
            if (candidate / CONFIG_REL_PATH).is_file():
                root = candidate
                break
    if root is None:
        root = sim_harness.workspace()

    config_path = root / CONFIG_REL_PATH
    if not config_path.is_file():
        raise FileNotFoundError(f"cannot locate {CONFIG_REL_PATH} under {root}")
    return SimAssets(
        workspace_root=root,
        config_path=config_path,
        base_config_path=root / BASE_CONFIG_REL_PATH,
        robot_xml_path=root / ROBOT_XML_REL_PATH,
        field_layout_path=root / FIELD_LAYOUT_REL_PATH,
        launcher_binary=_resolve_tool(
            resolver,
            "LAUNCHER",
            ("talos+/talOS/launcher/launcher", "talos/talOS/launcher/launcher"),
        ),
        log_dump_binary=_resolve_tool(
            resolver,
            "LOG_DUMP",
            ("talos+/talOS/launcher/log_dump", "talos/talOS/launcher/log_dump"),
        ),
        runfiles_env=runfiles_env,
    )


def build_perturbation_episode(
    tier: gauntlet.PerturbationTier,
    seed: int,
    scene_paths: Sequence[Path | str],
    *,
    task_id: str = GAUNTLET_TASK_ID,
    idx: int = 0,
) -> gauntlet.EpisodeSpec:
    """Generate a deterministic gauntlet episode & gateway perturbation flags."""
    scene_sha = gauntlet.compute_scene_sha256(scene_paths)
    return gauntlet.sample_episode(seed, task_id, tier, idx, scene_sha)


def write_headless_sim_config(assets: SimAssets, out_dir: Path) -> Path:
    """Create a temp overlay of `robot_physics_sim.toml` with `rasterize = false`.

    Keeps direct-projection vision active so software-rasterizing 4x 1280x800
    camera frames does not starve MuJoCo's 200 Hz physics loop on CI hosts.
    """
    mujoco_link = out_dir / "mujoco"
    if not mujoco_link.exists():
        mujoco_link.symlink_to(
            assets.config_path.parent / "mujoco", target_is_directory=True
        )
    text = assets.config_path.read_text(encoding="utf-8")
    include_old = 'include = "robot.toml"'
    if include_old not in text:
        raise ValueError(f"expected {include_old!r} in {assets.config_path}")
    text = text.replace(
        include_old, f"include = {json.dumps(str(assets.base_config_path))}", 1
    )
    # The overlay sits in another directory, and [studio] paths are relative.
    text = re.sub(
        r'^((?:field|robot)_glb) = "([^"]+)"$',
        lambda m: f"{m[1]} = "
        f"{json.dumps(str((assets.config_path.parent / m[2]).resolve()))}",
        text,
        flags=re.MULTILINE,
    )
    src_webroot = assets.workspace_root / "studio_webroot"
    if src_webroot.is_dir():
        dst_webroot = out_dir / "studio_webroot"
        if not dst_webroot.exists():
            shutil.copytree(src_webroot, dst_webroot, symlinks=False)
        webroot_line = f"webroot = {json.dumps(str(dst_webroot.resolve()))}"
        if "[studio]" in text:
            text = text.replace("[studio]", f"[studio]\n{webroot_line}", 1)
        else:
            text += f"\n[studio]\n{webroot_line}\n"
    if "[subsystems.vision]" in text:
        text = text.replace(
            "[subsystems.vision]", "[subsystems.vision]\nrasterize = false", 1
        )
    else:
        text += "\n[subsystems.vision]\nrasterize = false\n"
    out_path = out_dir / "sim_tester_physics.toml"
    out_path.write_text(text, encoding="utf-8")
    return out_path


def node_clock_ns() -> int:
    return time.clock_gettime_ns(sim_harness.NODE_CLOCK)


def _discover_bridge_port(session: sim_harness.SimSession) -> int:
    nodes = session.read_nodes()
    bridge = nodes.get("studio_bridge", {})
    raw_port = bridge.get("http_port")
    if isinstance(raw_port, int) and raw_port > 0:
        return raw_port
    if session.session_dir is not None:
        log_path = Path(
            bridge.get("log_path") or (session.session_dir / "studio_bridge.log")
        )
        if log_path.is_file():
            match = _LISTENING_PORT_RE.search(
                log_path.read_text(encoding="utf-8", errors="replace")
            )
            if match:
                return int(match.group(1))
    return 0


def _wait_for_studio_ready(
    session: sim_harness.SimSession, timeout_s: float = BRIDGE_READY_TIMEOUT_S
) -> int:
    deadline = time.monotonic() + timeout_s
    port = 0
    while time.monotonic() < deadline:
        if session.proc is not None and session.proc.poll() is not None:
            raise RuntimeError(
                f"launcher exited early ({session.proc.returncode}):\n"
                f"{session.read_launcher_log()}"
            )
        if port == 0:
            port = _discover_bridge_port(session)
        if port > 0:
            try:
                with StudioClient(port, timeout_s=1.0) as client:
                    ds_status, ds_doc = client.get_json("/api/sim/ds")
                    cap_status, cap_doc = client.get_json("/api/capabilities")
                    if (
                        ds_status == 200
                        and isinstance(ds_doc, Mapping)
                        and ds_doc.get("port_ready") is True
                        and cap_status == 200
                        and isinstance(cap_doc, Mapping)
                        and cap_doc.get("field_glb") == "/field.glb"
                        and cap_doc.get("robot_glb") == "/robot.glb"
                    ):
                        return port
            except OSError:
                pass
        time.sleep(BRIDGE_POLL_INTERVAL_S)
    raise RuntimeError(
        f"studio_bridge not ready within {timeout_s:g} s (port={port}):\n"
        f"{session.read_launcher_log()}"
    )


@contextlib.contextmanager
def isolated_session(
    assets: SimAssets,
    *,
    start_pose: str,
    perturbation_args: Sequence[str],
    namespace_prefix: str,
    duration_s: float = SESSION_BACKSTOP_DURATION_S,
) -> Iterator[tuple[sim_harness.SimSession, int]]:
    """Launch a strictly isolated 2025 robot sim session on ephemeral ports."""
    saved_env = {key: os.environ.get(key) for key in _DISALLOWED_CHILD_ENV_VARS}
    for key in _DISALLOWED_CHILD_ENV_VARS:
        os.environ.pop(key, None)
    try:
        with tempfile.TemporaryDirectory(prefix="talos-sim-tester-2025-") as iso_tmp:
            iso_dir = Path(iso_tmp)
            headless_cfg = write_headless_sim_config(assets, iso_dir)
            extra_env = dict(assets.runfiles_env)
            extra_env["TEST_TMPDIR"] = iso_tmp
            extra_env["BUILD_WORKSPACE_DIRECTORY"] = ""
            extra_env["TALOS_SIM_WORKSPACE_DIR"] = ""

            gateway_args = (
                "--physics",
                "--mode-schedule",
                SIM_DS_DISABLED_SCHEDULE,
                "--start-pose",
                start_pose,
                *perturbation_args,
            )
            launcher_args = ("--start-studio-bridge", "--studio-http-port", "0")
            with sim_harness.SimSession(
                headless_cfg,
                duration_s=duration_s,
                gateway_args=gateway_args,
                launcher_args=launcher_args,
                launcher_binary=assets.launcher_binary,
                log_dump_binary=assets.log_dump_binary,
                namespace_prefix=namespace_prefix,
                tmp_prefix=f"talos-{namespace_prefix}-",
                workspace_root=assets.workspace_root,
                extra_env=extra_env,
            ) as session:
                session.wait_for_manifest(
                    timeout_s=STARTUP_MANIFEST_TIMEOUT_S,
                    predicate=lambda _p, m: all(
                        any(
                            n.get("name") == target and n.get("pid", 0) > 0
                            for n in m.get("nodes", [])
                        )
                        for target in ("sim_gateway", "studio_bridge")
                    ),
                )
                port = _wait_for_studio_ready(session)
                yield session, port
    finally:
        for key, prev in saved_env.items():
            if prev is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = prev


def drive_sim_ds_phase(
    client: StudioClient,
    stats: SimDsStats,
    payload: Mapping[str, Any],
    duration_s: float,
    *,
    ws_client: TelemetryWsClient | None = None,
) -> tuple[int, int]:
    """Post `payload` to `/api/sim/ds` at 50 Hz for `duration_s`."""
    start_ns = node_clock_ns()
    deadline = time.monotonic() + duration_s
    while True:
        status, body, latency_ms = client.post_sim_ds(payload)
        stats.record(status, body, latency_ms)
        if ws_client is not None:
            ws_client.drain(timeout_s=0.0)
        now = time.monotonic()
        if now >= deadline:
            break
        sleep_s = min(SIM_DS_PERIOD_S, deadline - now)
        if sleep_s > 0.0:
            time.sleep(sleep_s)
    return start_ns, node_clock_ns()


def read_gateway_log(session: sim_harness.SimSession) -> str:
    nodes = session.read_nodes()
    gw = nodes.get("sim_gateway", {})
    candidates = []
    if gw.get("log_path"):
        candidates.append(Path(gw["log_path"]))
    if session.session_dir is not None:
        candidates.append(session.session_dir / "sim_gateway.log")
    for path in candidates:
        if path.is_file():
            return path.read_text(encoding="utf-8", errors="replace")
    return ""


def decode_chassis_rows(
    rows: Sequence[Mapping[str, Any]],
) -> list[tuple[float, dict[str, Any]]]:
    return [
        (float(row["now_ms"]), decode_flatbuffer_struct(row["decoded"]))
        for row in rows
        if row.get("topic") == "/sim/state/chassis"
        and row.get("kind") == "MESSAGE"
        and isinstance(row.get("decoded"), str)
    ]


def finish_session(session: sim_harness.SimSession) -> ProcessHealthSummary:
    rc = session.stop(timeout_s=SESSION_STOP_TIMEOUT_S)
    return summarize_process_health(rc, session.read_nodes())


def to_tlog_ms(ts_ns: int, baseline_ns: int) -> float:
    return (ts_ns - baseline_ns) / NS_PER_MS


def _run_teleop_coral_l4_probe(
    assets: SimAssets, perturbation_args: Sequence[str]
) -> tuple[bool, bool, int, ProcessHealthSummary]:
    """Run C4a: preload handoff -> CORAL_L4 (Button 1) -> eject (Button 3)."""
    with isolated_session(
        assets,
        start_pose=CORAL_START_POSE,
        perturbation_args=perturbation_args,
        namespace_prefix="simtest-c4-coral",
    ) as (session, port):
        with StudioClient(port) as client:
            stats = SimDsStats()
            neutral_teleop = build_sim_ds_payload(mode="teleop", enabled=True)
            drive_sim_ds_phase(client, stats, neutral_teleop, CORAL_HANDOFF_WAIT_S)
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop", enabled=True, buttons=TELEOP_BUTTON_CORAL_L4_MASK
                ),
                CORAL_BUTTON_PULSE_S,
            )
            drive_sim_ds_phase(client, stats, neutral_teleop, CORAL_LIFT_WAIT_S)
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(0.0, CORAL_APPROACH_AXIS_Y, 0.0, 0.0, 0.0, 0.0),
                ),
                CORAL_APPROACH_DURATION_S,
            )
            drive_sim_ds_phase(client, stats, neutral_teleop, CORAL_APPROACH_SETTLE_S)
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop", enabled=True, buttons=TELEOP_BUTTON_EJECT_MASK
                ),
                CORAL_EJECT_DURATION_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="disabled", enabled=False, override_joysticks=False
                ),
                CORAL_SETTLE_TAIL_S,
            )

        health = finish_session(session)
        gateway_metrics = parse_sim_gateway_log(read_gateway_log(session))
        rows = session.dump_jsonl(
            nodes=("superstructure", "end_effector", "telemetry"),
            topics=("/superstructure/state", "/end_effector/state", "/sim/state/match"),
            timeout_s=LOG_DUMP_TIMEOUT_S,
        )
        l4_goal_seen = False
        coral_ejected = False
        blue_points = gateway_metrics.blue_points_count
        for row in rows:
            proc, topic, kind = row.get("process"), row.get("topic"), row.get("kind")
            decoded = row.get("decoded")
            if not isinstance(decoded, str):
                continue
            st = decode_flatbuffer_struct(decoded)
            if proc == "superstructure" and topic == "/superstructure/state" and kind == "SEND":
                if str(st.get("achieved_goal")) == "CORAL_L4" and bool(st.get("at_goal")):
                    l4_goal_seen = True
            elif proc == "end_effector" and topic == "/end_effector/state" and kind == "SEND":
                # L4 takes the Coral out of the claw's rear, wheels drawing in.
                vel = float(st.get("left_velocity_rps", 0.0))
                if (
                    str(st.get("mode")) == "EJECT_CORAL_BACKWARD"
                    and math.isfinite(vel)
                    and vel >= EJECT_WHEEL_MIN_RPS
                ):
                    coral_ejected = True
            elif proc == "telemetry" and topic == "/sim/state/match" and kind == "MESSAGE":
                blue_points = max(blue_points, int(st.get("blue_points_count", 0)))

        if l4_goal_seen and coral_ejected and blue_points >= 5 and health.healthy:
            session.mark_success()
        return l4_goal_seen, coral_ejected, blue_points, health


def _run_teleop_algae_processor_probe(
    assets: SimAssets, perturbation_args: Sequence[str]
) -> tuple[bool, bool, int, ProcessHealthSummary]:
    """Run C4b: Reef L2 Algae strip (Button 7) -> drive to Processor -> eject."""
    with isolated_session(
        assets,
        start_pose=ALGAE_START_POSE,
        perturbation_args=perturbation_args,
        namespace_prefix="simtest-c4-algae",
    ) as (session, port):
        with StudioClient(port) as client:
            stats = SimDsStats()
            neutral_teleop = build_sim_ds_payload(mode="teleop", enabled=True)
            drive_sim_ds_phase(client, stats, neutral_teleop, ALGAE_ARM_WAIT_S)
            # Clear preloaded Coral from the claw before stripping Algae.
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop", enabled=True, buttons=TELEOP_BUTTON_EJECT_MASK
                ),
                ALGAE_CLEAR_PRELOAD_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    buttons=TELEOP_BUTTON_ALGAE_REEF_L2_MASK,
                ),
                ALGAE_PREPARE_L2_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(0.0, -0.45, 0.0, 0.0, 0.0, 0.0),
                    buttons=TELEOP_BUTTON_ALGAE_REEF_L2_MASK,
                ),
                ALGAE_STRIP_APPROACH_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    buttons=TELEOP_BUTTON_ALGAE_REEF_L2_MASK,
                ),
                ALGAE_STRIP_SETTLE_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(0.0, 0.55, 0.0, 0.0, 0.0, 0.0),
                    buttons=TELEOP_BUTTON_ALGAE_REEF_L2_MASK,
                ),
                ALGAE_BACKOFF_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(-0.60, -0.16, 0.0, 0.0, 0.0, 0.0),
                    buttons=TELEOP_BUTTON_ALGAE_PROCESSOR_MASK,
                ),
                CORAL_BUTTON_PULSE_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(-0.60, -0.16, 0.0, 0.0, 0.0, 0.0),
                ),
                ALGAE_TRANSLATE_SOUTH_S - CORAL_BUTTON_PULSE_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(0.0, 0.0, -0.50, 0.0, 0.0, 0.0),
                ),
                ALGAE_TURN_SOUTH_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop",
                    enabled=True,
                    axes=(-0.45, 0.0, 0.0, 0.0, 0.0, 0.0),
                ),
                ALGAE_APPROACH_PROCESSOR_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="teleop", enabled=True, buttons=TELEOP_BUTTON_EJECT_MASK
                ),
                ALGAE_EJECT_S,
            )
            drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="disabled", enabled=False, override_joysticks=False
                ),
                ALGAE_SETTLE_TAIL_S,
            )

        health = finish_session(session)
        gateway_metrics = parse_sim_gateway_log(read_gateway_log(session))
        rows = session.dump_jsonl(
            nodes=("superstructure", "end_effector", "telemetry"),
            topics=("/superstructure/state", "/end_effector/state", "/sim/state/match"),
            timeout_s=LOG_DUMP_TIMEOUT_S,
        )
        algae_stripped = False
        algae_ejected = False
        blue_points = gateway_metrics.blue_points_count
        for row in rows:
            proc, topic, kind = row.get("process"), row.get("topic"), row.get("kind")
            decoded = row.get("decoded")
            if not isinstance(decoded, str):
                continue
            st = decode_flatbuffer_struct(decoded)
            if proc == "superstructure" and topic == "/superstructure/state" and kind == "SEND":
                if bool(st.get("has_algae")):
                    algae_stripped = True
            elif proc == "end_effector" and topic == "/end_effector/state" and kind == "SEND":
                if bool(st.get("has_algae")):
                    algae_stripped = True
                if str(st.get("mode")) == "EJECT_ALGAE_PROCESSOR":
                    algae_ejected = True
            elif proc == "telemetry" and topic == "/sim/state/match" and kind == "MESSAGE":
                blue_points = max(blue_points, int(st.get("blue_points_count", 0)))

        if algae_stripped and algae_ejected and blue_points >= 6 and health.healthy:
            session.mark_success()
        return algae_stripped, algae_ejected, blue_points, health


def run_teleop_scoring_checks(
    assets: SimAssets, perturbation_args: Sequence[str]
) -> CheckResult:
    """Execute Check 4 — Virtual DS teleop Coral L4 and Algae Processor scoring."""
    coral_goal, coral_ej, coral_pts, coral_health = _run_teleop_coral_l4_probe(
        assets, perturbation_args
    )
    algae_strip, algae_ej, algae_pts, algae_health = _run_teleop_algae_processor_probe(
        assets, perturbation_args
    )
    return grade_teleop_scoring(
        coral_l4_goal_seen=coral_goal,
        coral_ejected=coral_ej,
        coral_blue_points=coral_pts,
        coral_health=coral_health,
        algae_strip_seen=algae_strip,
        algae_ejected=algae_ej,
        algae_blue_points=algae_pts,
        algae_health=algae_health,
    )


def _lookup_routine_index(
    auto_doc: Mapping[str, Any] | None, name: str, fallback: int
) -> int:
    routines = auto_doc.get("routines") if isinstance(auto_doc, Mapping) else None
    if isinstance(routines, list):
        for entry in routines:
            if isinstance(entry, Mapping) and entry.get("name") == name:
                idx = entry.get("index")
                if isinstance(idx, int) and not isinstance(idx, bool):
                    return idx
    return fallback


def _wait_auto_disabled_idle(
    client: StudioClient, stats: SimDsStats
) -> tuple[int, Mapping[str, Any] | None]:
    """Heartbeat disabled DS until `/api/auto` is fresh & IDLE with EKF settled."""
    deadline = time.monotonic() + AUTO_DISABLED_IDLE_TIMEOUT_S
    idle_since: float | None = None
    last_status = 0
    last_doc: Mapping[str, Any] | None = None
    disabled_payload = build_sim_ds_payload(
        mode="disabled", enabled=False, povs=(-1,), override_joysticks=True
    )
    while time.monotonic() < deadline:
        st, body, lat = client.post_sim_ds(disabled_payload)
        stats.record(st, body, lat)
        last_status, last_doc = client.get_auto()
        if (
            last_status == 200
            and isinstance(last_doc, Mapping)
            and last_doc.get("active_fresh") is True
            and last_doc.get("phase") == "IDLE"
        ):
            if idle_since is None:
                idle_since = time.monotonic()
            if time.monotonic() - idle_since >= AUTO_DISABLED_SETTLE_S:
                return last_status, last_doc
        time.sleep(SIM_DS_PERIOD_S)
    return last_status, last_doc


def _drive_auto_until_complete(
    client: StudioClient,
    stats: SimDsStats,
    payload: Mapping[str, Any],
    max_duration_s: float,
) -> None:
    """Heartbeat enabled AUTO DS until routine reaches HOLD/ABORTED or deadline."""
    deadline = time.monotonic() + max_duration_s
    hold_deadline: float | None = None
    while time.monotonic() < deadline:
        st, body, lat = client.post_sim_ds(payload)
        stats.record(st, body, lat)
        auto_st, auto_doc = client.get_auto()
        now = time.monotonic()
        if auto_st == 200 and isinstance(auto_doc, Mapping):
            phase = str(auto_doc.get("phase", ""))
            if phase in ("HOLD", "ABORTED") and hold_deadline is None:
                hold_deadline = now + AUTO_HOLD_EXTRA_S
        if hold_deadline is not None and now >= hold_deadline:
            break
        sleep_s = min(SIM_DS_PERIOD_S, deadline - now)
        if sleep_s > 0.0:
            time.sleep(sleep_s)


def _run_single_auto_routine(
    assets: SimAssets,
    perturbation_args: Sequence[str],
    *,
    routine_name: str,
    probe_selector: bool = False,
) -> tuple[tuple[Any, Any, ProcessHealthSummary], dict[str, Any]]:
    """Run one autonomous routine end-to-end inside an isolated simulation."""
    with isolated_session(
        assets,
        start_pose=AUTO_START_POSE,
        perturbation_args=perturbation_args,
        namespace_prefix=f"simtest-c5-{routine_name.replace('_', '-')}",
        duration_s=AUTO_BACKSTOP_DURATION_S,
    ) as (session, port):
        with StudioClient(port) as client:
            stats = SimDsStats()
            disabled_auto_status, disabled_auto_doc = _wait_auto_disabled_idle(
                client, stats
            )
            default_idx = AUTO_ALL_ROUTINES.index(routine_name)
            routine_idx = _lookup_routine_index(
                disabled_auto_doc, routine_name, default_idx
            )
            alt_idx = _lookup_routine_index(
                disabled_auto_doc, AUTO_SELECTOR_ALT_ROUTINE, 0
            )
            if alt_idx == routine_idx:
                alt_idx = (routine_idx + 1) % len(AUTO_ALL_ROUTINES)

            disabled_select_status, _ = client.post_auto_select(routine_idx)
            disabled_payload = build_sim_ds_payload(
                mode="disabled", enabled=False, povs=(-1,), override_joysticks=True
            )
            drive_sim_ds_phase(client, stats, disabled_payload, AUTO_SELECT_SETTLE_S)
            _, after_select_doc = client.get_auto()

            auto_payload = build_sim_ds_payload(
                mode="autonomous", enabled=True, povs=(-1,), override_joysticks=True
            )
            enabled_select_status = 0
            enabled_auto_doc: Mapping[str, Any] | None = None
            if probe_selector:
                auto_start_ns, _ = drive_sim_ds_phase(
                    client, stats, auto_payload, AUTO_ENABLED_PROBE_DELAY_S
                )
                enabled_select_status, _ = client.post_auto_select(alt_idx)
                _, enabled_auto_doc = client.get_auto()
                _drive_auto_until_complete(
                    client,
                    stats,
                    auto_payload,
                    AUTO_MAX_RUN_WINDOW_S - AUTO_ENABLED_PROBE_DELAY_S,
                )
                auto_end_ns = node_clock_ns()
            else:
                auto_start_ns = node_clock_ns()
                _drive_auto_until_complete(
                    client, stats, auto_payload, AUTO_MAX_RUN_WINDOW_S
                )
                auto_end_ns = node_clock_ns()

            _, tail_end_ns = drive_sim_ds_phase(
                client,
                stats,
                build_sim_ds_payload(
                    mode="disabled", enabled=False, override_joysticks=False
                ),
                AUTO_FLIGHT_TAIL_S,
            )
            st, body, lat = client.post_sim_ds(
                build_sim_ds_payload(
                    mode="disabled",
                    enabled=False,
                    release=True,
                    override_joysticks=False,
                )
            )
            stats.record(st, body, lat)

        health = finish_session(session)
        gateway_metrics = parse_sim_gateway_log(read_gateway_log(session))
        assert session.session_dir is not None
        baseline_ns = sim_harness.log_baseline_ns(session.session_dir)
        rows = session.dump_jsonl(
            nodes=("autonomous", "telemetry", "superstructure"),
            topics=(
                "/autonomous/state",
                "/sim/state/match",
                "/sim/state/chassis",
                "/superstructure/state",
            ),
            timeout_s=LOG_DUMP_TIMEOUT_S,
        )
        run_metrics = extract_reefscape_auto_metrics_from_rows(
            rows,
            routine_name=routine_name,
            auto_start_ms=to_tlog_ms(auto_start_ns, baseline_ns),
            auto_end_ms=to_tlog_ms(auto_end_ns, baseline_ns),
            tail_end_ms=to_tlog_ms(tail_end_ns, baseline_ns),
            expected_routine_index=routine_idx,
            gateway_blue_points_count=gateway_metrics.blue_points_count,
        )
        if (
            health.healthy
            and run_metrics.completed_to_hold
            and (
                routine_name in ("none", "taxi")
                or (routine_name == "preload_l4" and run_metrics.blue_points_count >= 7)
                or (
                    routine_name in ("reef_coral_cycle", "ground_coral_cycle")
                    and run_metrics.blue_points_count >= 14
                )
                or (
                    routine_name == "coral_and_algae_cycle"
                    and run_metrics.blue_points_count >= 13
                )
            )
        ):
            session.mark_success()

        selector_info = {
            "disabled_auto_status": disabled_auto_status,
            "disabled_auto_doc": disabled_auto_doc,
            "disabled_select_status": disabled_select_status,
            "after_select_doc": after_select_doc,
            "expected_selected_index": routine_idx,
            "enabled_select_status": enabled_select_status,
            "enabled_auto_doc": enabled_auto_doc,
        }
        return (run_metrics, gateway_metrics, health), selector_info


def run_autonomous_selector_check(
    assets: SimAssets, perturbation_args: Sequence[str]
) -> CheckResult:
    """Execute Check 5 — `/api/auto`, `/api/auto/select` 200/409, and all 6 routines."""
    ordered = (AUTO_SELECTOR_PROBE_ROUTINE,) + tuple(
        r for r in AUTO_ALL_ROUTINES if r != AUTO_SELECTOR_PROBE_ROUTINE
    )
    routine_runs: list[tuple[Any, Any, ProcessHealthSummary]] = []
    selector_info: dict[str, Any] = {}
    for idx, name in enumerate(ordered):
        run_tuple, info = _run_single_auto_routine(
            assets,
            perturbation_args,
            routine_name=name,
            probe_selector=(idx == 0),
        )
        routine_runs.append(run_tuple)
        if idx == 0:
            selector_info = info

    return grade_autonomous_and_selector(
        disabled_auto_status=selector_info["disabled_auto_status"],
        disabled_auto_doc=selector_info["disabled_auto_doc"],
        disabled_select_status=selector_info["disabled_select_status"],
        after_select_doc=selector_info["after_select_doc"],
        expected_selected_index=selector_info["expected_selected_index"],
        enabled_select_status=selector_info["enabled_select_status"],
        enabled_auto_doc=selector_info["enabled_auto_doc"],
        routine_runs=routine_runs,
    )
