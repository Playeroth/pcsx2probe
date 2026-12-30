<#
.SYNOPSIS
    Compiles pcsx2-qt and C++ test targets, validates C++ (CTest) and Python probe tests,
    and optionally deploys the validated executable to an explicit destination.
.EXAMPLE
    .\tools\build_probe.ps1
.EXAMPLE
    .\tools\build_probe.ps1 -Fast
.EXAMPLE
    .\tools\build_probe.ps1 -Deploy -DeployDir "build\probe-runtime-pad-override"
.EXAMPLE
    .\tools\build_probe.ps1 -SkipBuild -Deploy -DeployDir "C:\temp\isolated-deploy"
#>
[CmdletBinding()]
param(
    [string]$BuildDir = "build-msvc",
    [string]$Config = "Release",
    [string]$DeployDir = "build\probe-runtime-pad-override",
    [string]$DeployName = "pcsx2-qtx64.exe",
    [switch]$Fast,
    [switch]$SkipBuild,
    [switch]$SkipValidate,
    [switch]$Deploy
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

function Invoke-NativeCaptured {
    param(
        [Parameter(Mandatory = $true)][string]$FilePath,
        [Parameter(Mandatory = $true)][string[]]$Arguments
    )
    $prevEap = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    try {
        $lines = & $FilePath @Arguments 2>&1
        $rc = $LASTEXITCODE
    } finally {
        $ErrorActionPreference = $prevEap
    }
    $text = ($lines | ForEach-Object { "$_" }) -join [Environment]::NewLine
    return [pscustomobject]@{
        ExitCode = $rc
        Output   = $text
    }
}

if ($Deploy -and $SkipValidate) {
    throw "Refusing to deploy when validation is skipped (-Deploy cannot be combined with -SkipValidate)."
}

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$BuildPath = if ([System.IO.Path]::IsPathRooted($BuildDir)) { $BuildDir } else { Join-Path $RepoRoot $BuildDir }
$CacheFile = Join-Path $BuildPath "CMakeCache.txt"
$ExeOut = Join-Path $BuildPath "pcsx2-qt\$Config\pcsx2-qt.exe"
$DeployPath = if ([System.IO.Path]::IsPathRooted($DeployDir)) { $DeployDir } else { Join-Path $RepoRoot $DeployDir }
$DestExe = Join-Path $DeployPath $DeployName

if (-not (Test-Path -LiteralPath $CacheFile)) {
    throw "CMake build directory not configured: $BuildPath"
}

$CacheText = Get-Content -LiteralPath $CacheFile -Raw
if ($CacheText -notmatch "(?m)^ENABLE_TESTS:BOOL=ON\s*$") {
    throw "ENABLE_TESTS is not ON in $CacheFile. Reconfigure with: cmake -B `"$BuildPath`" -DENABLE_TESTS=ON"
}

# Phase 1: Compilation
if (-not $SkipBuild) {
    Write-Host "[Phase 1/3] Compiling pcsx2-qt ($Config) and C++ test targets..." -ForegroundColor Cyan
    if ($Fast -and (Test-Path -LiteralPath (Join-Path $BuildPath "common\common.vcxproj")) -and (Test-Path -LiteralPath (Join-Path $BuildPath "pcsx2\pcsx2.vcxproj")) -and (Test-Path -LiteralPath (Join-Path $BuildPath "pcsx2-qt\pcsx2-qt.vcxproj"))) {
        & cmake --build $BuildPath --config $Config --target common pcsx2 pcsx2-qt -- /m /p:BuildProjectReferences=false
        if ($LASTEXITCODE -ne 0) {
            throw "cmake --build (pcsx2-qt fast) failed with exit code $LASTEXITCODE"
        }
        & cmake --build $BuildPath --config $Config --target common_test core_test -- /m /p:BuildProjectReferences=false
    } else {
        & cmake --build $BuildPath --config $Config --target pcsx2-qt common_test core_test -- /m
    }
    if ($LASTEXITCODE -ne 0) {
        throw "cmake --build failed with exit code $LASTEXITCODE"
    }
}

if (-not (Test-Path -LiteralPath $ExeOut)) {
    throw "Expected output executable not found: $ExeOut"
}

# Phase 2: Validation
$ValidationPassed = $false
if (-not $SkipValidate) {
    Write-Host "[Phase 2/3] Validating C++ (CTest) and Python probe test suites..." -ForegroundColor Cyan

    foreach ($BlockedEnv in @("GTEST_FILTER", "GTEST_TOTAL_SHARDS", "GTEST_SHARD_INDEX", "GTEST_REPEAT")) {
        $EnvVal = [Environment]::GetEnvironmentVariable($BlockedEnv)
        if (-not [string]::IsNullOrEmpty($EnvVal)) {
            throw "Refusing filtered/sharded/repeated validation: environment variable $BlockedEnv is set ('$EnvVal')."
        }
    }

    $SubCTestDir = Join-Path $BuildPath "tests\ctest"
    $CTestDir = if (Test-Path -LiteralPath (Join-Path $SubCTestDir "CTestTestfile.cmake")) {
        $SubCTestDir
    } elseif (Test-Path -LiteralPath (Join-Path $BuildPath "CTestTestfile.cmake")) {
        $BuildPath
    } else {
        throw "No CTestTestfile.cmake found in $SubCTestDir or $BuildPath"
    }

    $CTestRun = Invoke-NativeCaptured -FilePath "ctest" -Arguments @(
        "--test-dir", $CTestDir,
        "-C", $Config,
        "--output-on-failure",
        "--no-tests=error",
        "-V"
    )
    $CTestOutput = $CTestRun.Output
    $CTestRc = $CTestRun.ExitCode
    if ($CTestRc -ne 0) {
        Write-Host $CTestOutput
        throw "CTest validation failed with exit code $CTestRc"
    }

    if ($CTestOutput -match "Note:\s+Google Test filter\s*=" -or $CTestOutput -match "Note:\s+This is test shard" -or $CTestOutput -match "Repeating all tests") {
        Write-Host $CTestOutput
        throw "CTest GoogleTest output indicates filtered, sharded, or repeated test execution."
    }

    if ($CTestOutput -match "\[\s+FAILED\s+\]" -or $CTestOutput -match "\[\s+SKIPPED\s+\]" -or $CTestOutput -match "YOU HAVE \d+ DISABLED TEST") {
        Write-Host $CTestOutput
        throw "CTest GoogleTest output reported failed, skipped, or disabled tests."
    }

    $TargetCounts = @{}
    $TargetTexts = @{}
    $CxxPassedCount = 0
    foreach ($TargetName in @("common_test", "core_test")) {
        $TargetMatch = [regex]::Match($CTestOutput, "Test #(\d+):\s+" + [regex]::Escape($TargetName) + "\s+\.+\s+Passed")
        if (-not $TargetMatch.Success) {
            Write-Host $CTestOutput
            throw "CTest validation did not confirm passing execution of required target: $TargetName"
        }
        $TargetIdx = $TargetMatch.Groups[1].Value
        $PrefixPattern = "(?m)^" + [regex]::Escape($TargetIdx) + ":\s?(.*)$"
        $TargetLines = foreach ($lm in [regex]::Matches($CTestOutput, $PrefixPattern)) { $lm.Groups[1].Value }
        $TargetText = ($TargetLines -join [Environment]::NewLine)
        $TargetTexts[$TargetName] = $TargetText

        $RunMatch = [regex]::Match($TargetText, "\[=+\]\s+Running\s+(\d+)\s+tests?\s+from\s+\d+\s+test\s+suites?\.")
        $RanMatch = [regex]::Match($TargetText, "\[=+\]\s+(\d+)\s+tests?\s+from\s+\d+\s+test\s+suites?\s+ran\.")
        $PassMatch = [regex]::Match($TargetText, "\[\s+PASSED\s+\]\s+(\d+)\s+tests?\.")
        if (-not $RunMatch.Success -or -not $RanMatch.Success -or -not $PassMatch.Success) {
            Write-Host $CTestOutput
            throw "CTest target '$TargetName' did not emit complete GoogleTest execution summary."
        }
        $RunN = [int]$RunMatch.Groups[1].Value
        $RanN = [int]$RanMatch.Groups[1].Value
        $PassN = [int]$PassMatch.Groups[1].Value
        if ($RunN -le 0 -or $RanN -ne $RunN -or $PassN -ne $RunN) {
            Write-Host $CTestOutput
            throw "CTest target '$TargetName' had invalid execution counts (running=$RunN, ran=$RanN, passed=$PassN)."
        }
        $TargetCounts[$TargetName] = $PassN
        $CxxPassedCount += $PassN
    }

    $RequiredCoreSuites = @(
        "Patch.",
        "ProbeSPU2.",
        "ProbePad.",
        "ProbeGS.",
        "ProbePINE.",
        "ProbeEETrace."
    )
    foreach ($SuitePrefix in $RequiredCoreSuites) {
        if ($TargetTexts["core_test"] -notmatch ("\[\s+OK\s+\]\s+" + [regex]::Escape($SuitePrefix))) {
            Write-Host $CTestOutput
            throw "core_test validation did not execute required test suite: $SuitePrefix"
        }
    }

    $PyTestDir = Join-Path $RepoRoot "tools\pine_probe"
    $PyRun = Invoke-NativeCaptured -FilePath "python" -Arguments @(
        "-B", "-I", "-m", "unittest", "discover", "-v", "-b",
        "-s", $PyTestDir, "-t", $PyTestDir, "-p", "test_*.py"
    )
    $PyOutput = $PyRun.Output
    $PyRc = $PyRun.ExitCode
    if ($PyRc -ne 0) {
        Write-Host $PyOutput
        throw "Python probe unit tests failed with exit code $PyRc"
    }

    $PyRanMatch = [regex]::Match($PyOutput, "(?m)^Ran\s+(\d+)\s+tests?\s+in\s+")
    if (-not $PyRanMatch.Success -or [int]$PyRanMatch.Groups[1].Value -le 0) {
        Write-Host $PyOutput
        throw "Python probe validation did not observe nonzero executed tests."
    }
    $PyTestCount = [int]$PyRanMatch.Groups[1].Value
    if ($PyOutput -notmatch "(?m)^OK\s*$") {
        Write-Host $PyOutput
        throw "Python probe validation did not finish with clean OK (skips or failures are not allowed)."
    }

    foreach ($PyClass in @("RecordTests", "InputGateTests", "ProbeStatusAndCompatibilityTests")) {
        if ($PyOutput -notmatch ([regex]::Escape($PyClass) + "\.\w+\)\s+\.\.\.\s+ok")) {
            Write-Host $PyOutput
            throw "Python probe validation did not execute required test class: $PyClass"
        }
    }

    $ValidationPassed = $true
    Write-Host ("Validation PASSED: {0} C++ GoogleTests (common_test={1}, core_test={2}), {3} Python probe tests." -f $CxxPassedCount, $TargetCounts["common_test"], $TargetCounts["core_test"], $PyTestCount) -ForegroundColor Green
}

# Phase 3: Deployment (explicit opt-in only, strictly gated on passing validation)
if ($Deploy) {
    if (-not $ValidationPassed) {
        throw "Internal safety guard: refusing to deploy without completed passing validation."
    }
    if (-not (Test-Path -LiteralPath $DeployPath)) {
        throw "Deploy directory does not exist: $DeployPath"
    }
    Copy-Item -LiteralPath $ExeOut -Destination $DestExe -Force
    $SrcHash = (Get-FileHash -LiteralPath $ExeOut -Algorithm SHA256).Hash
    $DstHash = (Get-FileHash -LiteralPath $DestExe -Algorithm SHA256).Hash
    if ($SrcHash -ne $DstHash) {
        throw "Deployment integrity mismatch: source SHA256 $SrcHash != destination SHA256 $DstHash"
    }
    Write-Host ("Deployed {0} -> {1} (SHA256 {2})" -f $ExeOut, $DestExe, $DstHash.Substring(0, 12)) -ForegroundColor Green
} else {
    Write-Host ("Built binary ready (not deployed; pass -Deploy to deploy): {0}" -f $ExeOut) -ForegroundColor Yellow
}
