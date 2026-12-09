#!/usr/bin/env bash
# From WSL: mirror the source to a Windows-local folder (MSVC/Ninja are slow and
# unreliable on \\wsl.localhost paths), build there with MSVC, copy PE .exe files back.
set -euo pipefail
cd "$(dirname "$0")/.."
win_local=$(cmd.exe /c "echo %LOCALAPPDATA%" 2>/dev/null | tr -d '\r')
mirror_unix="$(wslpath "$win_local")/VocalTuneEngine/src"
mkdir -p "$mirror_unix"
rsync -a --delete --exclude build --exclude dist --exclude .git ./ "$mirror_unix/" 2>/dev/null \
  || { rm -rf "${mirror_unix:?}"/*; cp -r CMakeLists.txt src tests benchmarks scripts "$mirror_unix/"; }
mirror_win="$(wslpath -w "$mirror_unix")"
(cd /mnt/c && powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$mirror_win\\scripts\\build-windows.ps1" -Source "$mirror_win")
mkdir -p dist
cp "$mirror_unix"/build/windows/*.exe "$mirror_unix"/build/windows/*.dll dist/
for exe in dist/*.exe dist/*.dll; do
  # Guard against ever shipping a Linux ELF by mistake.
  head -c 2 "$exe" | grep -q MZ || { echo "ERROR: $exe is not a Windows PE executable" >&2; exit 1; }
done
echo "Windows binaries: $(wslpath -w "$PWD/dist")"
