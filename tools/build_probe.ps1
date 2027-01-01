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

    foreach ($BlockedEnv in @("GTEST_FILTER", "GTEST_TOTAL_SHARDS", "GTEST_SHARD_INDEX", "GTEST_REPEAT", "GTEST_SHARD_STATUS_FILE", "GTEST_ALSO_RUN_DISABLED_TESTS")) {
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
    $ExecutedCxx = @{}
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

        $OkMatches = [regex]::Matches($TargetText, "(?m)^\[\s+OK\s+\]\s+([A-Za-z0-9_]+\.[A-Za-z0-9_\/]+)\s+\(\d+\s+ms\)\s*$")
        $CaseSet = New-Object 'System.Collections.Generic.HashSet[string]' ([System.StringComparer]::Ordinal)
        foreach ($okm in $OkMatches) {
            $CaseName = $okm.Groups[1].Value
            if (-not $CaseSet.Add($CaseName)) {
                Write-Host $CTestOutput
                throw "CTest target '$TargetName' reported duplicate passing case: $CaseName"
            }
        }
        if ($OkMatches.Count -ne $PassN -or $CaseSet.Count -ne $PassN) {
            Write-Host $CTestOutput
            throw "CTest target '$TargetName' passing case count ($($CaseSet.Count)) did not match GoogleTest PASSED summary ($PassN)."
        }

        $ExecutedCxx[$TargetName] = $CaseSet
        $TargetCounts[$TargetName] = $PassN
        $CxxPassedCount += $PassN
    }

    foreach ($SuitePrefix in @("ByteSwap.", "Path.", "StackString.", "StringUtil.", "CodegenTests.")) {
        $HasSuite = $false
        foreach ($c in $ExecutedCxx["common_test"]) {
            if ($c.StartsWith($SuitePrefix, [System.StringComparison]::Ordinal)) { $HasSuite = $true; break }
        }
        if (-not $HasSuite) {
            Write-Host $CTestOutput
            throw "common_test validation did not execute required baseline suite: $SuitePrefix"
        }
    }

    foreach ($SuitePrefix in @("Patch.", "ReadTest.", "WriteTest.", "ReadAndExpandTest.")) {
        $HasSuite = $false
        foreach ($c in $ExecutedCxx["core_test"]) {
            if ($c.StartsWith($SuitePrefix, [System.StringComparison]::Ordinal)) { $HasSuite = $true; break }
        }
        if (-not $HasSuite) {
            Write-Host $CTestOutput
            throw "core_test validation did not execute required baseline suite: $SuitePrefix"
        }
    }

    $RequiredProbeCxxCases = @(
        "ProbeSPU2.FreezeLoadResetsProbeAfterCyclesThawed",
        "ProbeSPU2.FreezeLoadRejectsIncompatibleAndCorruptDataWithoutResettingProbe",
        "ProbeSPU2.FiveStateContinuityOverflowDiscontinuityShutdownResetRestart",
        "ProbeSPU2.ResetCountOnlyOnRealResetAndKeyEventsWhileOff",
        "ProbePad.FreezeReadClearsAllSlotsAndBufferedHistoryPreservingPollCounter",
        "ProbePad.FreezeReadRejectsInvalidTypeAndCorruptMismatchWithoutClearingProbe",
        "ProbePad.OverrideClearPreservesHistoryWhileDiscontinuityClearsHistory",
        "ProbePad.OverrideMode1RejectsNonzeroStartOrDuration",
        "ProbeGS.DiscontinuityInvalidatesCommittedAndRingFramesPreservingMonotonicSeq",
        "ProbeGS.SharedSnapshotNoDeepCopyAndDiscontinuity",
        "ProbeGS.DisabledVsEnabledEmptyFrameAndVsyncPacketId",
        "ProbeEETrace.SQC2UsesVU0RegisterAndFull128BitChangeDetection",
        "ProbeEETrace.PartialStoresMatchExactByteSpanAndValue",
        "ProbePINE.CapabilitiesDispatchFramingWireAndClearRange",
        "ProbePINE.ReadOnlyClassificationAndCommandPeek",
        "ProbePINE.ReadGSPrimDisabledVsEmptyHeader",
        "ProbePINE.LastErrorSlotUtf8AndClear",
        "ProbePINE.BulkMemoryBoundsAndClearRange",
        "ProbePINE.RingRamBoundsValidation",
        "ProbePINE.SpeedModeValidationAndRestore",
        "ProbePINE.SaveLoadSyncRequestValidation",
        "ProbePINE.DisconnectCleanupCancellationAndSpeedRestore",
        "ProbePINE.FrameAdvanceValidationAndCancel",
        "ProbePINE.ClientSocketDisconnectDetection",
        "ProbePINE.GameInfoPayloadClamping",
        "ProbePINE.CaptureGSFrameNoFrameAndBorderDefaults",
        "ProbeSaveState.SpanLoadingBoundsAndZeroCopy",
        "ProbeSaveState.ValidateArchiveRejectsBadAndMissingFiles"
    )
    foreach ($ReqCase in $RequiredProbeCxxCases) {
        if (-not $ExecutedCxx["core_test"].Contains($ReqCase)) {
            Write-Host $CTestOutput
            throw "core_test validation did not execute required probe regression case: $ReqCase"
        }
    }

    # Cross-check source-defined tests in probe_tests.cpp so newly added or #if-0'd tests cannot silently disappear.
    $ProbeTestsSrc = Join-Path $RepoRoot "tests\ctest\core\probe_tests.cpp"
    if (-not (Test-Path -LiteralPath $ProbeTestsSrc)) {
        throw "Required probe test source file missing: $ProbeTestsSrc"
    }
    $ProbeSrcText = Get-Content -LiteralPath $ProbeTestsSrc -Raw
    $ProbeSrcNoComments = [regex]::Replace($ProbeSrcText, '"(?:\\.|[^"\\])*"|''(?:\\.|[^''\\])*''|/\*[\s\S]*?\*/|//[^\r\n]*', {
        param($m)
        if ($m.Value.StartsWith("/")) { return "" }
        return $m.Value
    })
    $SourceProbeCases = [regex]::Matches($ProbeSrcNoComments, "\bTEST(?:_F)?\s*\(\s*([A-Za-z0-9_]+)\s*,\s*([A-Za-z0-9_]+)\s*\)")
    if ($SourceProbeCases.Count -eq 0) {
        throw "No TEST() definitions found in $ProbeTestsSrc"
    }
    foreach ($sm in $SourceProbeCases) {
        $SrcCase = "$($sm.Groups[1].Value).$($sm.Groups[2].Value)"
        if (-not $ExecutedCxx["core_test"].Contains($SrcCase)) {
            Write-Host $CTestOutput
            throw "core_test validation did not execute source-defined probe test (stale build or disabled code?): $SrcCase"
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

    $ExecutedPy = New-Object 'System.Collections.Generic.HashSet[string]' ([System.StringComparer]::Ordinal)
    $PyOkMatches = [regex]::Matches($PyOutput, "(?m)^([A-Za-z0-9_]+)\s+\(([A-Za-z0-9_.]+)\)\s+\.\.\.\s+ok\s*$")
    foreach ($pm in $PyOkMatches) {
        $MethodName = $pm.Groups[1].Value
        $QualName = $pm.Groups[2].Value
        $CanonicalPyCase = if ($QualName.EndsWith(".$MethodName", [System.StringComparison]::Ordinal)) {
            $QualName
        } else {
            "$QualName.$MethodName"
        }
        if (-not $ExecutedPy.Add($CanonicalPyCase)) {
            Write-Host $PyOutput
            throw "Python probe validation reported duplicate passing test case: $CanonicalPyCase"
        }
    }
    if ($PyOkMatches.Count -ne $PyTestCount -or $ExecutedPy.Count -ne $PyTestCount) {
        Write-Host $PyOutput
        throw "Python probe passing case count ($($ExecutedPy.Count)) did not match unittest Ran summary ($PyTestCount)."
    }

    $RequiredPyCases = @(
        "test_record.RecordTests.test_trigger_and_wrapped_tick_keep_native_alignment",
        "test_record.RecordTests.test_fixed_window_trims_last_block",
        "test_record.RecordTests.test_discontinuous_ticks_fail",
        "test_record.InputGateTests.test_restores_previous_mask_after_exception",
        "test_record.InputGateTests.test_old_fork_allows_default_without_writing",
        "test_record.InputGateTests.test_cli_passes_zero_mask_through",
        "test_record.ProbeStatusAndCompatibilityTests.test_capabilities_decodes_spu2_status_flag_and_bounds",
        "test_record.ProbeStatusAndCompatibilityTests.test_capabilities_returns_none_on_older_build",
        "test_record.ProbeStatusAndCompatibilityTests.test_spu2_status_decodes_overflow_and_discontinuity_wire_fields",
        "test_record.ProbeStatusAndCompatibilityTests.test_spu2_status_returns_none_on_older_build_and_rejects_bad_payload",
        "test_record.ProbeStatusAndCompatibilityTests.test_legacy_read_pcm_wire_format_preserved",
        "test_record.Phase1ProtocolTests.test_reply_cap_matches_server_2mb",
        "test_record.Phase1ProtocolTests.test_open_socket_and_slow_opcode_timeouts",
        "test_record.Phase1ProtocolTests.test_new_opcodes_0xac_to_0xb1_wire_roundtrip",
        "test_record.Phase1ProtocolTests.test_uncovered_agent_opcodes_0x90_to_0xaa_helpers",
        "test_record.Phase1ProtocolTests.test_protocol_schema_matches_pine_h_and_probe_py",
        "test_record.Phase1ProtocolTests.test_cli_save_load_sync_slot_does_not_collide_with_pine_slot",
        "test_record.Phase1ProtocolTests.test_read_gs_prim_ring_frame_with_prims_and_ram_blob",
        "test_record.Phase2AProtocolTests.test_pad_schedule_matches_pad_h_21_bytes",
        "test_record.Phase2AProtocolTests.test_phase2a_opcodes_0xb2_0xb3_roundtrip_and_timeouts",
        "test_record.Phase2AProtocolTests.test_call_auto_attaches_0xac_without_recursion",
        "test_record.Phase2AProtocolTests.test_decoded_prims_and_event_records_preserve_raw_bytes",
        "test_record.Phase2AProtocolTests.test_mem_read_cli_out_auto_chunks_and_bulk_stays_single_request",
        "test_record.Phase2AProtocolTests.test_windows_socket_flag_errors_explicitly",
        "test_record.Phase2AProtocolTests.test_cli_exposes_all_agent_facing_opcodes"
    )
    foreach ($ReqPy in $RequiredPyCases) {
        if (-not $ExecutedPy.Contains($ReqPy)) {
            Write-Host $PyOutput
            throw "Python probe validation did not execute required regression case: $ReqPy"
        }
    }

    # Cross-check AST-defined test_* methods in tools/pine_probe/**/test_*.py so no case silently fails discovery.
    $AstScript = "import ast, pathlib, sys; d=pathlib.Path(sys.argv[1]); out=[]; " +
        "[out.extend([('.'.join(f.relative_to(d).with_suffix('').parts), n.name, m.name) for n in ast.parse(f.read_text(encoding='utf-8'), str(f)).body if isinstance(n, ast.ClassDef) for m in n.body if isinstance(m, (ast.FunctionDef, ast.AsyncFunctionDef)) and m.name.startswith('test_')]) for f in sorted(d.rglob('test_*.py')) if '__pycache__' not in f.parts]; " +
        "seen=set(); dups=[f'{a}.{b}.{c}' for a,b,c in out if f'{a}.{b}.{c}' in seen or seen.add(f'{a}.{b}.{c}')]; " +
        "sys.exit('DUPLICATE:' + ','.join(dups)) if dups else print('\n'.join(f'{a}.{b}.{c}' for a,b,c in out))"
    $AstRun = Invoke-NativeCaptured -FilePath "python" -Arguments @("-B", "-I", "-c", $AstScript, $PyTestDir)
    if ($AstRun.ExitCode -ne 0) {
        throw "Python probe AST test inventory failed: $($AstRun.Output)"
    }
    $AstCases = @($AstRun.Output -split "\r?\n" | Where-Object { -not [string]::IsNullOrWhiteSpace($_) })
    if ($AstCases.Count -eq 0) {
        throw "No Python test_* methods discovered in $PyTestDir"
    }
    foreach ($AstCase in $AstCases) {
        if (-not $ExecutedPy.Contains($AstCase)) {
            Write-Host $PyOutput
            throw "Python probe validation did not execute AST-defined test case: $AstCase"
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
