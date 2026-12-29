# 2025-robot agent guide

This repository is a 2025 FRC REEFSCAPE robot built on talOS. talOS's rules,
process and docs apply here unchanged:

@talos/AGENTS.md

talOS's guide is written for talOS's own tree, so read these of its
commands and paths as follows here:

- `bazel run //talOS/launcher -- --config ... --describe-only` (the graph lint)
  runs via `bazel test //main_processor/configuration:all` (`graph_test`,
  `field_graph_test`, `physics_sim_graph_test`) once `main_processor/` exists.
- talOS's commands name its own robots (`bench/main_processor/...`,
  `examples/...`); this robot's packages live under `main_processor/...`.
  talOS keeps no copy of this robot.
- Simulation is `robot sim` / `bazel run //:sim -- ...` and Studio Auto is
  `robot auto`. Developer setup is `robot setup` (`python3 talos/tools/setup.py`
  before the CLI is installed). Local lint and pre-push checks run via
  `robot lint` and `robot prepush` (`robot prepush --install`); talOS's tools
  are `talos/tools/...` or `bazel run @talos//tools:<name>`;
  `bazel run @talos//tools:new_subsystem -- <name> --lang cpp|py` adds a
  subsystem here.
- The build flags and lane configs (`fast`, `dev`, `heavy`, `integration`,
  `e2e`, `perf`, `ci`, `ci_macos`, `no_e2e`, `asan`, `tsan`, `release`) are
  talOS's `talos/talos.bazelrc`, which `.bazelrc` imports. The local no-Bazel
  source and commissioning lints wrapped in `robot lint` run:
  - `talos/tools/check_layers.py --source-only --root .`
  - `talos/tools/check_links.py --root .`
  - `talos/tools/lint_test_time.py --root . --allowlist tools/lint_test_time_allowlist.txt`
  - `talos/tools/check_file_sizes.py --root . --baseline tools/check_file_sizes_baseline.txt`
  - `talos/tools/check_node_matrix.py`
  - `talos/tools/trace.py --check --talos-catalogue`
  - `talos/tools/check_commissioning.py --base <rev>` (fails when a commit
    since the merge base sets `commissioned = true` or edits CAN IDs/buses
    without `Commissioned-By: <name>`).

Two more facts are local to this repository:

- Labels: this repository's packages are `//main_processor/...`; talOS's
  libraries and framework nodes are `@talos//...` in every BUILD file and
  config (`hardware_node`, `sim_gateway`, the Studio bridge, `teleop`,
  `telemetry`). A `//talOS/...` label here names nothing.
- `talos/` and `vision/` are git submodules and are read-only here: a change
  to either is made and committed in its own repository, then this repository
  moves its pin. Never edit or commit files inside `talos/` or `vision/`.

Open work for this repository is in [TODO.md](TODO.md), in talOS's entry form.
