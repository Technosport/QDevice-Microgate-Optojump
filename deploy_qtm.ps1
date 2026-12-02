$ErrorActionPreference = "Stop"

$RootDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$QtmInputDevices = "C:\Program Files\Qualisys\Qualisys Track Manager\Input_Devices"
$DllPath = Join-Path $RootDir "build\Release\qdevice_optojump.dll"
$PngPath = Join-Path $RootDir "build\Release\qdevice_optojump.png"

if (-not (Test-Path $DllPath)) {
    throw "File not found: $DllPath. Run build_windows.ps1 first."
}

$IsAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator
)

if (-not $IsAdmin) {
    Write-Host "Requesting Administrator privileges to copy qdevice_optojump.dll to $QtmInputDevices..."
    $ArgList = "-NoProfile -ExecutionPolicy Bypass -File `"$PSCommandPath`""
    $proc = Start-Process powershell.exe -Verb RunAs -ArgumentList $ArgList -Wait -PassThru
    exit $proc.ExitCode
}

if (-not (Test-Path $QtmInputDevices)) {
    throw "QTM Input_Devices directory not found: $QtmInputDevices"
}

$dest = Join-Path $QtmInputDevices "qdevice_optojump.dll"
Copy-Item -Path $DllPath -Destination $dest -Force
Write-Host "Copied: $dest"
if (Test-Path $PngPath) {
    $destPng = Join-Path $QtmInputDevices "qdevice_optojump.png"
    Copy-Item -Path $PngPath -Destination $destPng -Force
    Write-Host "Copied: $destPng"
}
Write-Host ""
Write-Host "Deployment complete. Restart QTM and open:"
Write-Host "  Project Options > Input Devices"
