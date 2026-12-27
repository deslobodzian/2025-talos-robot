# Requirements

The requirements this robot's own code must satisfy, one testable sentence
each. Framework requirements (actuation gating, targets, the bridge, the
launcher, Studio, real-time allocation, disabled-only Studio writes) live in
talOS's catalogue,
[talos/docs/REQUIREMENTS.md](../talos/docs/REQUIREMENTS.md), whose
introduction, columns and tiers apply here unchanged. IDs share talOS's
numbering, so an ID is never reused in either catalogue, and a test here
tags a row of either one (talOS's
[`talos/tools/trace.py`](../talos/tools/trace.py)).

Source abbreviations:

| Abbrev | File |
|---|---|
| R25 | [README.md](../README.md) (this repository's) |
| ARCH | [`talos/README.md`](../talos/README.md) |
| NDG | [`talos/talOS/node/node.h`](../talos/talOS/node/node.h) |
| DF | [`talos/tools/data_flow_sizes.cc`](../talos/tools/data_flow_sizes.cc) |
| HR | [`talos/talOS/hardware/config.h`](../talos/talOS/hardware/config.h) |

## Project Goals (`REQ-R1`..`REQ-R4`) & Framework Cross-References

High-level milestone deliverables (`REQ-R1`..`REQ-R4`) and cross-referenced
talOS framework rows (defined in [talos/docs/REQUIREMENTS.md](../talos/docs/REQUIREMENTS.md)):

| ID | Scope & Traceable Catalogue IDs |
|---|---|
| `REQ-R1` | Initialize `/home/deslo/Documents/2025-robot` on local `main`, pin `talos/` and `vision/` submodules, mirror Bazel/lint/pin harness (`REQ-DEV-30` in talOS). |
| `REQ-R2` | Author `reefscape_2025` official FE-2025 MuJoCo 3.17.0 field, GLB, 22 AprilTags, hollow 12-stave PVC Coral & Algae game pieces, and `Reefscape2025Rules` (`REQ-DEV-38`, `REQ-DEV-62`, `REQ-DEV-58`). |
| `REQ-R3` | Implement Team 2910 "Spectre" SDS MK5 swerve + 3-DOF pivoting 2-stage telescoping arm (`shoulder`, `extension`, `wrist`) + three-motor, four-CANrange Coral/Algae `end_effector`, moving pieces by simulated contact alone, + `superstructure` + `theia` AprilTag vision (`REQ-SAFE-34`, `REQ-SAFE-50`, `REQ-CONTRACT-27`, `REQ-CONTRACT-47`, `REQ-DEV-11`, `REQ-DEV-27`, `REQ-DEV-28`, and talOS `REQ-RT-06`). |
| `REQ-R4` | Full Studio bridge + `//studio:web_dist` (`PCS2` dual Coral/Algae, `field.glb`, `robot.glb`, `/api/auto`, `dashboard.toml`), autonomous routines, `sim_tester` / `sim_acceptance_test` C1–C5 across T0/T1, and `./robot sim` (`REQ-SAFE-33`, and talOS `REQ-DEV-43`, `REQ-SAFE-49`). |

## Catalogue

| ID | Requirement | P | Source | Observable | Cheapest tier |
|---|---|---|---|---|---|
| REQ-SAFE-33 | An autonomous routine fires each action at most once per match across DS outages, re-enables and restarts, resets only on a new match, holds on an unreadable record, and `/api/auto/select` fails closed with HTTP 409 while enabled. | P1 | R25 | `/autonomous/state` phase; `/api/auto/select`; lanes | component |
| REQ-SAFE-34 | Autonomous refuses to start a routine that configures a starting pose when no usable localized pose is within its start position and heading tolerances (holding `IDLE`, releasing all lanes, and raising `alert_warning_start_pose_mismatch` on `/autonomous/status`), and stops drive and collection on the tick the pose is invalid, unlocalized or stale. | P1 | R25 | `/autonomous/state`, `/autonomous/status`, auto lanes released | component |
| REQ-SAFE-50 | The `superstructure` coordinator prevents arm/frame collisions by retracting `extension` within safe slew limits and clamping `wrist` before large `shoulder` slews (> 40 deg), tells a Coral (the claw's CANranges) from an Algae (its rollers' stall) and debounces both, and releases all subsystem target lanes when any required state is invalid, stale, disconnected, or disabled. | P1 | R25 | `/superstructure/state`, `/shoulder/target`, `/extension/target`, `/wrist/target`, `/end_effector/target` | component |
| REQ-CONTRACT-27 | A camera observation is stamped at exposure minus a valid `latency_offset_us`, published invalid on underflow or a future stamp, status is published every node tick, and describing never opens a camera. | P1 | DF; R25 | `/<camera>/state`, `/<camera>/status` | component |
| REQ-CONTRACT-47 | A node that reads a CANrange or digital input never trusts its value when invalid, reports its validity (`ranges_valid`) on its state topic, holds the last valid reading (`false` before any) while invalid, and steers no motor by it. | P1 | R25 | `/end_effector/state` | component |
| REQ-DEV-11 | Under `--sim`, camera nodes render (`rasterize = true`) or project (`false`) observations from `/sim/state` truth and publish invalid observations without it. | P2 | R25; HR | `/<camera>/state` validity | component |
| REQ-DEV-27 | Driven against the drivetrain node by a pose following measured chassis motion, autonomous's drive action tracks its straight path within 0.10 m and settles within `position_tolerance_m` and `yaw_tolerance_rad` of its goal. | P1 | R25 | true pose against path and goal; `/autonomous/state` phase | component |
| REQ-DEV-28 | When an estimate differs from the previous one by more than its velocity explains plus `replan_step_m` or `replan_step_rad`, the drive action replans from it on that tick without releasing its lane. | P1 | R25 | `/drivetrain/target/auto` envelope and target | component |
| REQ-DEV-38 | The 2025 REEFSCAPE field model (`//main_processor/simulation/reefscape_2025:reefscape_2025_xml`) places the perimeter, Blue/Red Reefs (L1 trough, 12 open purple 1.66 in OD pipe trees/reef across L2–L4, 6 bare-pipe alternating L2/L3 Reef Algae), 4 Coral Stations, 2 Processors, center Barge + alliance-split Nets + 6 Cages, and 22 AprilTags at official FE-2025 dimensions with 180-degree Blue/Red symmetry, stages hollow 12-stave PVC Coral and Algae spheres at rest, and passes `model_audit` with zero warnings and `solver_threads=0`, `DEFAULT_WHEEL_CONDIM=3`. | P1 | R25 | compiled model geometry; Coral/Algae positions over time; `AuditCompiledModel` | component |
| REQ-DEV-62 | The 2025 REEFSCAPE game rules (`//main_processor/simulation/reefscape_2025:rules`) referee the 15 s Auto / 135 s Teleop match clock, latch Reef Coral L1–L4 scores while leaving scored Coral visible (`InPlay == true`), latch Processor and Barge Net Algae scores (`InPlay == false`), place preloads at `Attach`/`Reset`, release reserve Coral from stations, recover OOB pieces, maintain determinism, and allocate zero heap memory in `BeforeStep`/`AfterStep`/`ObserveMatch`/`Reset`. | P1 | R25 | `sim::MatchState`; `Reefscape2025MatchSnapshot`; piece positions | component |
| REQ-DEV-58 | The 2025 REEFSCAPE field generator (`//main_processor/simulation/reefscape_2025:reefscape_2025.glb`) writes every static element of the field model (except carpet planes and game pieces) as a deterministic self-contained glTF 2.0 binary matching the compiled MuJoCo model's geom poses, sizes, and colours. | P2 | R25 | MuJoCo geom vs glTF node parity; byte-identical repeated generations | component |

## Package scope

Each package here and the requirements its tagged tests serve: this
catalogue's rows, and the framework rows of talOS's catalogue that its node
tests are tagged with (rows stay in talOS's catalogue).

| Package | Rows of this catalogue | Rows of talOS's catalogue |
|---|---|---|
| `main_processor` (`bundle_test`) | none | REQ-OPS-34, REQ-OPS-47, REQ-OPS-48, REQ-OPS-50, REQ-DEV-30 |
| `main_processor/autonomous` | REQ-SAFE-33, REQ-SAFE-34, REQ-DEV-27, REQ-DEV-28 | REQ-CONTRACT-01, REQ-CONTRACT-18, REQ-RT-06 |
| `main_processor/configuration` | REQ-SAFE-34, REQ-DEV-27 | REQ-OPS-39, REQ-SAFE-49, REQ-DEV-51, REQ-DEV-57 |
| `main_processor/configuration/mujoco` | none | REQ-DEV-41, REQ-DEV-42, REQ-DEV-56 |
| `main_processor/driver` | none | REQ-SAFE-02, REQ-SAFE-13, REQ-SAFE-14, REQ-SAFE-31, REQ-CONTRACT-18, REQ-OPS-55, REQ-RT-06 |
| `main_processor/drivetrain` | none | REQ-SAFE-02, REQ-SAFE-04, REQ-SAFE-07, REQ-SAFE-09, REQ-SAFE-22, REQ-CONTRACT-18, REQ-CONTRACT-25, REQ-RT-06 |
| `main_processor/ego_pose3d` | none | REQ-CONTRACT-18, REQ-CONTRACT-25, REQ-RT-06 |
| `main_processor/end_effector` | REQ-CONTRACT-47 | REQ-SAFE-02, REQ-SAFE-04, REQ-SAFE-07, REQ-SAFE-09, REQ-CONTRACT-18, REQ-CONTRACT-25, REQ-RT-06 |
| `main_processor/extension` | none | REQ-SAFE-02, REQ-SAFE-04, REQ-SAFE-07, REQ-SAFE-09, REQ-CONTRACT-18, REQ-CONTRACT-25, REQ-RT-06 |
| `main_processor/pose_estimator` | none | REQ-CONTRACT-18, REQ-CONTRACT-26, REQ-RT-06 |
| `main_processor/shoulder` | none | REQ-SAFE-02, REQ-SAFE-04, REQ-SAFE-07, REQ-SAFE-09, REQ-CONTRACT-18, REQ-CONTRACT-25, REQ-RT-06 |
| `main_processor/simulation` | REQ-SAFE-33, REQ-DEV-38, REQ-DEV-62 | REQ-SAFE-31, REQ-SAFE-49, REQ-DEV-05, REQ-DEV-37 |
| `main_processor/simulation/reefscape_2025` | REQ-CONTRACT-47, REQ-DEV-38, REQ-DEV-62, REQ-DEV-58 | REQ-DEV-05, REQ-DEV-63, REQ-RT-06 |
| `main_processor/superstructure` | REQ-SAFE-50 | REQ-SAFE-02, REQ-SAFE-07, REQ-SAFE-09, REQ-CONTRACT-18, REQ-RT-06 |
| `main_processor/testing` | none | none (shared test support library) |
| `main_processor/vision` | REQ-CONTRACT-27, REQ-DEV-11 | none (instantiates `@talos_vision//:vision_node.bzl` `talos_vision_server`) |
| `main_processor/vision/data` | none | none (2025 REEFSCAPE AprilTag field layout JSON) |
| `main_processor/world` | none | REQ-CONTRACT-18, REQ-CONTRACT-25, REQ-RT-06 |
| `main_processor/wrist` | none | REQ-SAFE-02, REQ-SAFE-04, REQ-SAFE-07, REQ-SAFE-09, REQ-CONTRACT-18, REQ-CONTRACT-25, REQ-RT-06 |

## Checking the tags

```sh
bazel test //:trace_test
```

runs talOS's `tools/trace.py --check` on this repository with the pinned
talOS's catalogue as a second one (`--talos-catalogue`).
