#!/usr/bin/env bash
#
# Pre-push check for 2025-robot:
#   bash prepush.sh                     run source lints + commissioning check
#   bash prepush.sh --install           install git's pre-push hook
#   bash prepush.sh --hook [REM [URL]]  git pre-push hook entry point
set -euo pipefail

ROOT="$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)" || exit 2
if [ "$#" -eq 0 ]; then
  bash "$ROOT/tools/source_lints.sh"
fi
exec bash "$ROOT/talos/tools/robot_prepush.sh" --repo-root "$ROOT" "$@"
