# 2025-robot

The 2025 FRC REEFSCAPE robot: its talOS nodes, configs, and MuJoCo 3.17.0
simulation under `main_processor/`, built with Bazel. talOS is a git submodule
at `talos/`, and the vision stack is a git submodule at `vision/` (with its
nested `third_party/gpu-apriltags` submodule), pinned at one commit each and
used as the Bazel modules `@talos`, `@vision`, and `@gpu_apriltags`
(`MODULE.bazel`: `bazel_dep` plus `local_path_override`). Hardware I/O is talOS's
SystemCore node, [`talOS/systemcore/`](talos/talOS/systemcore/).

## Setup

### macOS and Linux

The development environment is talOS's: [talos/tools/setup.sh](talos/tools/setup.sh).

Build Studio's static web bundle inside the `talos/` submodule so
`//:studio_webroot` carries `/` and `/drive`:

```sh
(cd talos && bazel build //studio:web_dist)
```

### Windows 11 (native, no WSL)

Run talOS's Windows setup script once from an elevated PowerShell prompt to
install and configure Git for Windows, Python 3.11, Bazelisk, Visual Studio
2022 Build Tools (LLVM `clang-cl` + Windows 11 SDK), `BAZEL_LLVM` / `BAZEL_SH`,
Windows Developer Mode (needed for Bazel runfiles symlinks), and Win32 Long
Paths:

```powershell
powershell -ExecutionPolicy Bypass -File talos\tools\setup.ps1
```

`setup.ps1` also supports `-Check` (verify environment without installing),
`-Yes` (non-interactive), and `-NoStudio` (skip building Studio's web bundle).
Reboot once if Developer Mode was newly enabled. If you passed `-NoStudio`,
build Studio's static web bundle inside `talos\` before launching Studio:

```powershell
Push-Location talos; bazel build //studio:web_dist; Pop-Location
```

## Build, test, and deploy

```sh
bazel test --config=fast //...                          # pin, trace, unit, and component tests (macOS, Linux, Windows)
bazel test //...                                        # every test including full-graph simulation
bazel build --config=systemcore //main_processor:robot_bundle  # cross-compile Linux aarch64 bundle for SystemCore
bash tools/source_lints.sh                              # no-Bazel lints (layers, links, test-time, file sizes, node-matrix, trace, commissioning)
bash prepush.sh --install                               # install git pre-push commissioning guard hook
```

Deploy to SystemCore (builds the Linux aarch64 bundle natively on macOS, Linux,
or Windows and deploys over SSH):

```sh
./robot deploy --dry-run    # macOS / Linux (drop --dry-run to deploy)
```

```powershell
.\robot.ps1 deploy --dry-run   # Windows PowerShell (or `robot.cmd deploy --dry-run` in cmd.exe)
```

Tests tag the requirement they guard: this robot's rows are in
[docs/REQUIREMENTS.md](docs/REQUIREMENTS.md), which also says how to check
the tags.

## Simulate

```sh
# macOS / Linux
./robot sim                                   # physics sim + Studio at http://localhost:5800/drive
./robot sim --headless --duration-s 10        # headless run without Studio
bash tools/studio_auto.sh                     # Studio Auto path/routine builder
```

```powershell
# Windows (PowerShell or Command Prompt; .\robot.ps1 also works in PowerShell)
.\robot.cmd sim                               # physics sim + Studio at http://localhost:5800/drive
.\robot.cmd sim --headless --duration-s 10    # headless run without Studio
.\robot.cmd auto                              # Studio Auto path/routine builder (or .\tools\studio_auto.ps1)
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
finish with `./robot sim` (`.\robot.ps1 sim` on Windows).

## Moving the talOS pin

Commit and push general `talos` changes in the
[talOS repository](https://github.com/deslobodzian/talOS) first,
then update the `talos/` submodule commit here, rebuild
`(cd talos && bazel build //studio:web_dist)`, and run `bazel test --config=fast //:talos_pin_test //:robot_pin_test`.
