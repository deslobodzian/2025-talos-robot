# 2025-robot

The 2025 FRC REEFSCAPE robot: its talOS nodes, configs, and MuJoCo 3.17.0
simulation under `main_processor/`, built with Bazel. talOS is a git submodule
at `talos/`, and the vision stack is a git submodule at `vision/` (with its
nested `third_party/gpu-apriltags` submodule), pinned at one commit each and
used as the Bazel modules `@talos`, `@vision`, and `@gpu_apriltags`
(`MODULE.bazel`: `bazel_dep` plus `local_path_override`). Hardware I/O is talOS's
SystemCore node, [`talOS/systemcore/`](talos/talOS/systemcore/).

## Setup

The development environment is talOS's: [talos/tools/setup.sh](talos/tools/setup.sh).

Build Studio's static web bundle inside the `talos/` submodule so
`//:studio_webroot` carries `/` and `/drive`:

```sh
(cd talos && bazel build //studio:web_dist)
```

## Build and test

```sh
bazel test --config=fast //...    # pin, trace, unit, and component tests
bazel test //...                  # every test including full-graph simulation
bash tools/source_lints.sh        # no-Bazel lints (layers, links, test-time, file sizes, node-matrix, trace, commissioning)
bash prepush.sh --install         # install git pre-push commissioning guard hook
```

Tests tag the requirement they guard: this robot's rows are in
[docs/REQUIREMENTS.md](docs/REQUIREMENTS.md), which also says how to check
the tags.

## Simulate

```sh
./robot sim                                   # physics sim + Studio at http://localhost:5800/drive
./robot sim --headless --duration-s 10        # headless run without Studio
bash tools/studio_auto.sh                     # Studio Auto path/routine builder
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

## Moving the talOS pin

Commit and push general `talos` changes in the
[talOS repository](https://github.com/deslobodzian/talOS) first,
then update the `talos/` submodule commit here, rebuild
`(cd talos && bazel build //studio:web_dist)`, and run `bazel test --config=fast //:talos_pin_test //:robot_pin_test`.
