# Build native Windows x64 binaries with MSVC + the CMake/Ninja bundled in Visual Studio.
# Run from a Windows-local copy of the source (scripts/build-windows.sh does the sync).
param([string]$Source = (Split-Path $PSScriptRoot -Parent), [string]$Config = 'Release')
$ErrorActionPreference = 'Stop'
$env:VSLANG = '1033'  # English compiler messages
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'Visual Studio with the C++ x64 tools was not found.' }
Import-Module (Join-Path $vs 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64' | Out-Null
$build = Join-Path $Source 'build\windows'
cmake -S $Source -B $build -G Ninja "-DCMAKE_BUILD_TYPE=$Config"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
cmake --build $build
if ($LASTEXITCODE) { exit $LASTEXITCODE }
ctest --test-dir $build --output-on-failure
exit $LASTEXITCODE
