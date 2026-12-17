#!/usr/bin/env bash
#
# Launch Studio Auto (auto_builder) against this robot repository.
# Runs from `talos/` because `//studio:auto_web_dist` depends on talOS's
# dev-only Bzlmod JS/Node toolchain, which this repository does not load.
#
#   bash tools/studio_auto.sh [auto_builder flags...]
set -euo pipefail

ROOT="$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
(cd "$ROOT/talos" && exec bazel run //studio/auto:auto_builder -- --robot-dir "$ROOT" "$@")
