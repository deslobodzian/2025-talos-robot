#!/usr/bin/env bash
#
# Local no-Bazel source and commissioning lints for 2025-robot (delegates to
# talos/tools/robot_source_lints.sh).
#
#   bash tools/source_lints.sh [--base <rev>]
set -euo pipefail

ROOT="$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)" || exit 2
extra_args=()
if [ ! -d "$ROOT/main_processor" ]; then
  extra_args+=(--node-matrix-path "$ROOT/tools")
fi
exec bash "$ROOT/talos/tools/robot_source_lints.sh" --repo-root "$ROOT" ${extra_args[@]+"${extra_args[@]}"} "$@"
