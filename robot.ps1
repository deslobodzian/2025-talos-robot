#!/usr/bin/env pwsh
# Thin front door to talOS's robot provisioning, deployment, and pit-triage CLI.
# Usage: .\robot.ps1 <provision|deploy|status|check|rollback|logs|fetch|diagnose|clean|sim|review|controls> ...
$ErrorActionPreference = 'Stop'

$RepoRoot = (Resolve-Path -LiteralPath $PSScriptRoot).Path
$CurrentDir = (Get-Location).Path
$Prefix = $RepoRoot.TrimEnd('\', '/') + [System.IO.Path]::DirectorySeparatorChar
$InRepo = $CurrentDir.Equals($RepoRoot, [System.StringComparison]::OrdinalIgnoreCase) -or
          $CurrentDir.StartsWith($Prefix, [System.StringComparison]::OrdinalIgnoreCase)

$ScriptPath = Join-Path $RepoRoot 'talos\tools\robot.py'

$PythonExe = $null
$PythonPrefix = @()
foreach ($Candidate in @(
    @{ Exe = 'python'; Prefix = @() },
    @{ Exe = 'py'; Prefix = @('-3') },
    @{ Exe = 'python3'; Prefix = @() }
)) {
    if (Get-Command $Candidate.Exe -ErrorAction SilentlyContinue) {
        & $Candidate.Exe @($Candidate.Prefix + '--version') *> $null
        if ($LASTEXITCODE -eq 0) {
            $PythonExe = $Candidate.Exe
            $PythonPrefix = $Candidate.Prefix
            break
        }
    }
}
if (-not $PythonExe) {
    [Console]::Error.WriteLine('robot.ps1: Python 3 not found on PATH. Run: powershell -ExecutionPolicy Bypass -File talos\tools\setup.ps1')
    exit 1
}

$Pushed = $false
if (-not $InRepo) {
    Push-Location -LiteralPath $RepoRoot
    $Pushed = $true
}
try {
    & $PythonExe @($PythonPrefix + @($ScriptPath) + $args)
    exit $LASTEXITCODE
} finally {
    if ($Pushed) {
        Pop-Location
    }
}
