@echo off
rem Thin front door to talOS's robot provisioning, deployment, and pit-triage CLI.
rem Usage: robot <provision|deploy|status|check|rollback|logs|fetch|diagnose|clean|sim|review|controls> ...
setlocal EnableExtensions

for %%I in ("%~dp0.") do set "REPO_ROOT=%%~fI"
set "CUR_DIR=%CD%"

set "IN_REPO="
if /I "%CUR_DIR%"=="%REPO_ROOT%" set "IN_REPO=1"
if not defined IN_REPO (
  setlocal EnableDelayedExpansion
  set "PREFIX=!REPO_ROOT!\"
  set "CHECK=!CUR_DIR!\"
  call set "REST=%%CHECK:!PREFIX!=%%"
  if /I not "!REST!"=="!CHECK!" (
    endlocal & set "IN_REPO=1"
  ) else (
    endlocal
  )
)
if not defined IN_REPO cd /d "%REPO_ROOT%"

set "PY_EXE="
set "PY_ARG="
python --version >nul 2>&1
if not errorlevel 1 (
  set "PY_EXE=python"
  goto :run_robot
)
py -3 --version >nul 2>&1
if not errorlevel 1 (
  set "PY_EXE=py"
  set "PY_ARG=-3"
  goto :run_robot
)
python3 --version >nul 2>&1
if not errorlevel 1 (
  set "PY_EXE=python3"
  goto :run_robot
)
echo robot.cmd: Python 3 not found on PATH. Run: powershell -ExecutionPolicy Bypass -File talos\tools\setup.ps1 1>&2
exit /b 1

:run_robot
if defined PY_ARG (
  %PY_EXE% %PY_ARG% "%REPO_ROOT%\talos\tools\robot.py" %*
) else (
  %PY_EXE% "%REPO_ROOT%\talos\tools\robot.py" %*
)
exit /b %ERRORLEVEL%
