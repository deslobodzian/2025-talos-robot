#!/usr/bin/env bash
# Thin front door to talOS's robot provisioning, deployment, and pit-triage CLI.
# Usage: ./robot <provision|deploy|status|check|rollback|logs|fetch|diagnose|clean|sim|review|controls> ...
set -euo pipefail
repo_root="$(CDPATH='' cd -- "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
case "$PWD/" in
  "$repo_root/"*) ;;
  *) cd "$repo_root" ;;
esac
exec python3 "$repo_root/talos/tools/robot.py" "$@"
