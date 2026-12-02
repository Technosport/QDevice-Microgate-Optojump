$ErrorActionPreference = "Stop"

$RootDir = Split-Path -Parent $MyInvocation.MyCommand.Path

Write-Host "[1/3] Configuring CMake for Windows (MSVC x64 + FTDI D2XX)..."
cmake -S $RootDir -B (Join-Path $RootDir "build") -A x64

Write-Host "[2/3] Building qdevice_optojump.dll, optojump_diag.exe, and unit tests..."
cmake --build (Join-Path $RootDir "build") --config Release

Write-Host "[3/3] Running unit tests..."
ctest --test-dir (Join-Path $RootDir "build") -C Release --output-on-failure

$DllPath = Join-Path $RootDir "build\Release\qdevice_optojump.dll"
$DiagPath = Join-Path $RootDir "build\Release\optojump_diag.exe"
Write-Host ""
Write-Host "Build complete:"
Write-Host "  Plugin : $DllPath"
Write-Host "  Diag   : $DiagPath"
Write-Host ""
Write-Host "Live hardware test:"
Write-Host "  `"$DiagPath`" --duration 10 --speed 10.0 --slope 15.0"
