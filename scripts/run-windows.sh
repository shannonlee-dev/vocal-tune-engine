#!/usr/bin/env bash
# Run a built Windows tool natively (real WASAPI, not WSL audio):
#   scripts/run-windows.sh trap_passthrough list
set -euo pipefail
cd "$(dirname "$0")/.."
exe="$1"; shift
win_local=$(cmd.exe /c "echo %LOCALAPPDATA%" 2>/dev/null | tr -d '\r')
exe_unix="$(wslpath "$win_local")/VocalTuneEngine/src/build/windows/$exe.exe"
[ -f "$exe_unix" ] || { echo "not built: run scripts/build-windows.sh" >&2; exit 1; }
cd "$(dirname "$exe_unix")" && "./$exe.exe" "$@"
