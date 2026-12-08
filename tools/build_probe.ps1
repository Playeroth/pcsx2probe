<#
.SYNOPSIS
    Builds pcsx2-qt (Release) from build-msvc and deploys the executable into the active runtime directory.
.EXAMPLE
    .\tools\build_probe.ps1
.EXAMPLE
    .\tools\build_probe.ps1 -Fast
.EXAMPLE
    .\tools\build_probe.ps1 -Config Debug -DeployDir "build\probe-runtime-pad-override"
#>
[CmdletBinding()]
param(
    [string]$BuildDir = "build-msvc",
    [string]$Config = "Release",
    [string]$DeployDir = "build\probe-runtime-pad-override",
    [string]$DeployName = "pcsx2-qtx64.exe",
    [switch]$Fast
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$BuildPath = if ([System.IO.Path]::IsPathRooted($BuildDir)) { $BuildDir } else { Join-Path $RepoRoot $BuildDir }
$ExeOut = Join-Path $BuildPath "pcsx2-qt\$Config\pcsx2-qt.exe"
$DeployPath = if ([System.IO.Path]::IsPathRooted($DeployDir)) { $DeployDir } else { Join-Path $RepoRoot $DeployDir }
$DestExe = Join-Path $DeployPath $DeployName

if (-not (Test-Path -LiteralPath (Join-Path $BuildPath "CMakeCache.txt"))) {
    throw "CMake build directory not configured: $BuildPath"
}

if ($Fast -and (Test-Path -LiteralPath (Join-Path $BuildPath "pcsx2\pcsx2.vcxproj")) -and (Test-Path -LiteralPath (Join-Path $BuildPath "pcsx2-qt\pcsx2-qt.vcxproj"))) {
    & cmake --build $BuildPath --config $Config --target pcsx2 pcsx2-qt -- /m /p:BuildProjectReferences=false
} else {
    & cmake --build $BuildPath --config $Config --target pcsx2-qt -- /m
}
if ($LASTEXITCODE -ne 0) {
    throw "cmake --build failed with exit code $LASTEXITCODE"
}

if (-not (Test-Path -LiteralPath $ExeOut)) {
    throw "Expected output executable not found: $ExeOut"
}

if (Test-Path -LiteralPath $DeployPath) {
    Copy-Item -LiteralPath $ExeOut -Destination $DestExe -Force
    Write-Host ("Deployed {0} -> {1}" -f $ExeOut, $DestExe) -ForegroundColor Green
} else {
    Write-Warning "Deploy directory not found ($DeployPath); built binary is at $ExeOut"
}
