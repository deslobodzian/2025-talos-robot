#!/usr/bin/env pwsh
#
# Launch Studio Auto (auto_builder) against this robot repository on Windows.
# Runs from `talos\` because `//studio:auto_web_dist` depends on talOS's
# dev-only Bzlmod JS/Node toolchain, which this repository does not load.
#
#   .\tools\studio_auto.ps1 [auto_builder flags...]
$ErrorActionPreference = 'Stop'

$Root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$TalosDir = Join-Path $Root 'talos'

Push-Location -LiteralPath $TalosDir
try {
    & bazel run //studio/auto:auto_builder -- --robot-dir $Root @args
    exit $LASTEXITCODE
} finally {
    Pop-Location
}
