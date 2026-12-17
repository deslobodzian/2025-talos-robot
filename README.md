# 2025-robot

The 2025 FRC REEFSCAPE robot: its talOS nodes, configs, and MuJoCo 3.17.0
simulation under `main_processor/`, built with Bazel. talOS is a git submodule
at `talos/`, and the vision stack is a git submodule at `vision/` (with its
nested `third_party/gpu-apriltags` submodule), pinned at one commit each and
used as the Bazel modules `@talos`, `@vision`, and `@gpu_apriltags`
(`MODULE.bazel`: `bazel_dep` plus `local_path_override`). The RoboRIO
hardware I/O layer is talOS's
[`controller_processor/rio/`](talos/controller_processor/rio/).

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

Once `main_processor/` is added:

```sh
./robot sim                                   # physics sim + Studio at http://localhost:5800/drive
./robot sim --headless --duration-s 10        # headless run without Studio
bash tools/studio_auto.sh                     # Studio Auto path/routine builder
```

## Moving the talOS pin

Commit general `talos` changes in `/home/deslo/Documents/talos` `main` first,
then update the `talos/` submodule commit here, rebuild
`(cd talos && bazel build //studio:web_dist)`, and run `bazel test --config=fast //:talos_pin_test //:robot_pin_test`.
