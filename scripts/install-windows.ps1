$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$BuildDir = Join-Path $RepoRoot "build-win64"
$DriverDir = Join-Path $BuildDir "framehands_driver"
$OverlayExe = Join-Path $BuildDir "framehands-overlay.exe"
$OverlayManifest = Join-Path $BuildDir "framehands-overlay.vrmanifest"

if (-not (Test-Path (Join-Path $DriverDir "bin\win64\driver_framehands.dll"))) {
    throw "driver_framehands.dll not found at $DriverDir\bin\win64\. Build first with CMake."
}

$OpenVrPathsFile = Join-Path $env:LOCALAPPDATA "openvr\openvrpaths.vrpath"
if (-not (Test-Path $OpenVrPathsFile)) {
    throw "SteamVR openvrpaths.vrpath not found at $OpenVrPathsFile"
}
$VrPaths = Get-Content $OpenVrPathsFile -Raw | ConvertFrom-Json
$SteamVrRuntime = $VrPaths.runtime[0]
$SteamConfigDir = $VrPaths.config[0]
$VrPathReg = Join-Path $SteamVrRuntime "bin\win64\vrpathreg.exe"

Write-Host "1. Registering FrameHands OpenVR virtual controller driver: $DriverDir"
& $VrPathReg adddriver $DriverDir

Write-Host "2. Generating FrameHands Overlay manifest..."
& $OverlayExe --register

# 3. Register overlay manifest in Steam\config\appconfig.json so it works even before SteamVR starts
$AppConfigPath = Join-Path $SteamConfigDir "appconfig.json"
if (Test-Path $AppConfigPath) {
    $AppCfg = Get-Content $AppConfigPath -Raw | ConvertFrom-Json
    if (-not $AppCfg.manifest_paths) {
        $AppCfg | Add-Member -NotePropertyName "manifest_paths" -NotePropertyValue @()
    }
    if ($AppCfg.manifest_paths -notcontains $OverlayManifest) {
        $AppCfg.manifest_paths += $OverlayManifest
        $AppCfg | ConvertTo-Json -Depth 10 | Set-Content $AppConfigPath -Encoding UTF8
        Write-Host "   Added $OverlayManifest to appconfig.json"
    }
}

# 4. Ensure activateMultipleDrivers, driver_framehands, and overlay autolaunch are enabled in steamvr.vrsettings
$VrSettingsPath = Join-Path $SteamConfigDir "steamvr.vrsettings"
if (Test-Path $VrSettingsPath) {
    python -c @"
import json, pathlib
p = pathlib.Path(r'$VrSettingsPath')
data = json.loads(p.read_text(encoding='utf-8'))
data.setdefault('steamvr', {})['activateMultipleDrivers'] = True
drv = data.setdefault('driver_framehands', {})
drv['enable'] = True
drv['blocked_by_safe_mode'] = False
apps = data.setdefault('applications', {})
apps.setdefault('framehands.controller.overlay', {})['autolaunch'] = True
p.write_text(json.dumps(data, indent=3) + '\n', encoding='utf-8')
print('   Updated steamvr.vrsettings (activateMultipleDrivers=true, driver_framehands=enabled, autolaunch=true)')
"@
}

Write-Host "Installation complete!"
