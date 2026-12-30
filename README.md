# 2025-robot

The 2025 FRC REEFSCAPE robot: its talOS nodes, configs, and MuJoCo 3.17.0
simulation under `main_processor/`, built with Bazel. talOS is a git submodule
at `talos/`, and the vision stack is a git submodule at `vision/` (with its
nested `third_party/gpu-apriltags` submodule), pinned at one commit each and
used as the Bazel modules `@talos`, `@vision`, and `@gpu_apriltags`
(`MODULE.bazel`: `bazel_dep` plus `local_path_override`). Hardware I/O is talOS's
SystemCore node, [`talOS/systemcore/`](talos/talOS/systemcore/).

## Setup

Run talOS's unified cross-platform setup script ([talos/tools/setup.py](talos/tools/setup.py))
once to verify/install prerequisites and install the zero-dependency `robot` CLI
(`robot`, `talos-workspace-status`, `talos-ssh-askpass`) onto `PATH`:

```sh
# macOS / Linux
python3 talos/tools/setup.py
```

```powershell
# Windows 11 (native, no WSL; run from an elevated prompt on first setup to
# enable Developer Mode for Bazel runfiles symlinks and Win32 Long Paths)
python talos\tools\setup.py
```

`setup.py` (also available as `robot setup` once installed) supports `--check`
(verify environment without installing), `--yes` (non-interactive), and
`--no-studio` (skip Node/pnpm checks). Reboot once on Windows if Developer Mode
was newly enabled.

### Fast Student Builds (Prebuilt Web UI & Theia Binary)

No manual Node/pnpm build or local Theia C++ compilation is required:

- **Shared Bazel disk cache**: `.bazelrc` enables `~/.cache/talos-bazel-disk` (40 GB) across robot repos, branches, and worktrees.
- **Prebuilt Studio & Theia web UIs**: `robot sim` and `robot deploy` automatically fetch SHA-256-verified web bundles from GitHub Releases into `~/.cache/talos-web/` (falling back to local builds only if offline or editing web sources).
- **Prebuilt `-O3` Theia binary**: `//main_processor/vision:vision` downloads the SHA-256-verified `deslobodzian/theia` release binary (`theia-talos-<commit>`) by default, skipping ~208 `@vision`/`@gpu_apriltags`/Metal targets during local dev and simulation.
- **Optimization tiers**: `robot sim` and `bazel test --config=fast //...` compile C++ at `-O1` (MuJoCo C at `-O2`) for quick iteration (`robot sim --opt` for `-O3` sim). `robot deploy` always compiles full **`-O3`** (`--config=release`).

## Build, test, and deploy

```sh
bazel test --config=fast //...                          # pin, trace, unit, and component tests (macOS, Linux, Windows)
bazel test //...                                        # every test including full-graph simulation
bazel build --config=release --config=systemcore //main_processor:robot_bundle  # cross-compile stamped Linux aarch64 bundle for SystemCore
robot lint                                              # no-Bazel lints (layers, links, test-time, file sizes, node-matrix, trace, commissioning)
robot prepush --install                                 # install git pre-push commissioning guard hook
```

Deploy to SystemCore (builds the Linux aarch64 bundle natively on macOS, Linux,
or Windows and deploys over SSH):

```sh
robot deploy --dry-run    # drop --dry-run to deploy
```

Tests tag the requirement they guard: this robot's rows are in
[docs/REQUIREMENTS.md](docs/REQUIREMENTS.md), which also says how to check
the tags.

## Simulate

```sh
robot sim                                     # physics sim + Studio at http://localhost:5800/drive
robot sim --headless --duration-s 10          # headless run without Studio
robot auto                                    # Studio Auto path/routine builder
```

Coral and Algae move by contact alone. Three motors turn the claw's six rollers, and
four CANranges, modelled as rangefinders, steer them as Team 2910's Spectre did
([`intake_controller.h`](main_processor/end_effector/control/intake_controller.h),
[`claw_2025.py`](main_processor/configuration/mujoco/claw_2025.py)). The control law has
no device in it, so a training harness can run the same one as the robot;
[`full_game_test.cc`](main_processor/simulation/reefscape_2025/full_game_test.cc) shows
how to step it against the plant. Masses, stiffnesses and friction in
[`robot_params.toml`](main_processor/configuration/mujoco/robot_params.toml) marked as
estimates are not measurements.

`ground_coral_cycle` scores the preload, knocks over the Coral on a mark, takes it off
the floor and scores it at L4. Studio shows the robot in Team 2910's own CAD
([`robot_cad_glb.py`](main_processor/configuration/mujoco/robot_cad_glb.py)); the
physics is `robot.xml`, whose geometry was measured from it. The CAD is 2910's work.

### Faster than real time

`stepped_sim` runs the same node code and physics in one program on a
simulated clock, about ten times faster than real time. The same flags give
the same run, to the last digit:

```sh
bazel build //main_processor/simulation/reefscape_2025:stepped_sim
sim() {
  bazel-bin/main_processor/simulation/reefscape_2025/stepped_sim \
    --config main_processor/configuration/robot_physics_sim.toml "$@"
}
sim --auto ground_coral_cycle              # prints the score and the time it took
sim --auto ground_coral_cycle --seed 2     # other random effects
sim --auto ground_coral_cycle --set autonomous.xy_feedback_per_m_mps=4.0
sim --auto ground_coral_cycle --trace-out /tmp/run.csv   # pose and score, every 5 ms
```

Use it to try many versions of a routine or a gain. On Windows you can invoke
it directly with `bazel run //main_processor/simulation/reefscape_2025:stepped_sim -- --auto ground_coral_cycle`
or `bazel-bin\main_processor\simulation\reefscape_2025\stepped_sim.exe --config main_processor\configuration\robot_physics_sim.toml --auto ground_coral_cycle`.
It has no Studio view, and it does not check processes, network or timing, so
finish with `robot sim`.

## Developing `talOS` or `theia` Locally

You can point `2025-talos-robot` at a local `talOS` or `theia` checkout without editing `MODULE.bazel`:

- **Local `talOS` checkout**:
  ```sh
  bazel test --override_module=talos=/path/to/talOS //...
  bazel run  --override_module=talos=/path/to/talOS //:sim -- --start-studio-bridge
  ```
  For local Studio web edits inside `talos/`, run `(cd talos && bazel build //studio:web_dist)` — `studio_web` prefers a matching local build over the prebuilt cache (or set `TALOS_NO_PREBUILT_WEB=1`).

- **Local `theia` C++ / web changes**:
  Pass `--//main_processor/vision:from_source` to compile Theia from the `vision/` submodule instead of using the prebuilt binary, or combine with `--override_module` to point at a standalone `theia` checkout:
  ```sh
  # Build from the 2025-talos-robot/vision submodule:
  bazel run --//main_processor/vision:from_source //:sim -- --start-studio-bridge

  # Or point at a standalone local theia repo:
  bazel run \
    --//main_processor/vision:from_source \
    --override_module=vision=/path/to/theia \
    --override_module=talos_vision=/path/to/theia/adapters/talos \
    --override_module=gpu_apriltags=/path/to/theia/third_party/gpu-apriltags \
    //:sim -- --start-studio-bridge
  ```
  Edits under `vision/web/` automatically miss the published web stamp and fall back to `pnpm build` (or run `(cd vision/web && pnpm build)` / set `TALOS_NO_PREBUILT_WEB=1`).

## Moving the `talOS` / `theia` Pin

Commit and push changes in [`deslobodzian/talOS`](https://github.com/deslobodzian/talOS) or [`deslobodzian/theia`](https://github.com/deslobodzian/theia) `main` first (so GitHub Actions publishes the matching `studio-web`, `theia-web`, and `theia-talos-<commit>` release assets), update the `talos/` or `vision/` submodule commit here (plus `theia_prebuilt(...)` in `MODULE.bazel` for new Theia C++ releases), and run `bazel test --config=fast //:talos_pin_test //:robot_pin_test`.
