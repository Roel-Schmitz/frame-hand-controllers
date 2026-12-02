$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$BuildDir = Join-Path $RepoRoot "build-win64"
$DriverDir = Join-Path $BuildDir "framehands_driver"
$OverlayManifest = Join-Path $BuildDir "framehands-overlay.vrmanifest"

$OpenVrPathsFile = Join-Path $env:LOCALAPPDATA "openvr\openvrpaths.vrpath"
if (Test-Path $OpenVrPathsFile) {
    $VrPaths = Get-Content $OpenVrPathsFile -Raw | ConvertFrom-Json
    $SteamConfigDir = $VrPaths.config[0]
    $VrPathReg = Join-Path $VrPaths.runtime[0] "bin\win64\vrpathreg.exe"
    if (Test-Path $VrPathReg) {
        & $VrPathReg removedriver $DriverDir
        Write-Host "Unregistered FrameHands driver from SteamVR."
    }
    $AppConfigPath = Join-Path $SteamConfigDir "appconfig.json"
    if (Test-Path $AppConfigPath) {
        $AppCfg = Get-Content $AppConfigPath -Raw | ConvertFrom-Json
        if ($AppCfg.manifest_paths) {
            $AppCfg.manifest_paths = @($AppCfg.manifest_paths | Where-Object { $_ -ne $OverlayManifest })
            $AppCfg | ConvertTo-Json -Depth 10 | Set-Content $AppConfigPath -Encoding UTF8
        }
    }
}
