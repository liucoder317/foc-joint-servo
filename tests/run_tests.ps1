[CmdletBinding(DefaultParameterSetName='Full', PositionalBinding=$false)]
param(
    [Parameter(ParameterSetName='Target')][ValidateNotNullOrEmpty()][string[]]$Suite,
    [Parameter(ParameterSetName='Group')][ValidateSet('foc','servo','can')][string]$Module,
    [Parameter(ParameterSetName='Inventory')][switch]$List
)

$ErrorActionPreference = "Stop"

$testsDir = $PSScriptRoot
$repoRoot = Split-Path -Parent $testsDir
$focDir = Join-Path $repoRoot "firmware\foc"
$servoDir = Join-Path $repoRoot "firmware\servo"
$bspDir = Join-Path $repoRoot "firmware\bsp"
$canProtoDir = Join-Path $repoRoot "common\can_proto"
$buildDir = if ($env:FOC_TEST_BUILD_DIR) { $env:FOC_TEST_BUILD_DIR } else { Join-Path $testsDir "build" }
$outCanProtoExe = Join-Path $buildDir "test_can_proto.exe"
$outCanTxExe = Join-Path $buildDir "test_bsp_can_tx.exe"

$focSuites = @(
    @{ Name = "test_foc"; Csv = (Join-Path $buildDir "svpwm_saddle.csv") },
    @{ Name = "test_foc_encoder"; Csv = $null },
    @{ Name = "test_foc_loop"; Csv = $null },
    @{ Name = "test_foc_cal_scan"; Csv = $null },
    @{ Name = "test_foc_cogging"; Csv = $null }
)

$servoSuites = @(
    "test_servo",
    "test_servo_encoder",
    "test_servo_zero_cal",
    "test_servo_speed",
    "test_servo_position",
    "test_servo_can",
    "test_servo_scope",
    "test_servo_cal",
    "test_swing_model"
)

$all = @($focSuites.Name) + $servoSuites + @('test_can_proto', 'test_bsp_can_tx')
$groups = [ordered]@{
    foc   = @($focSuites.Name)
    servo = $servoSuites
    can   = @('test_servo_can', 'test_can_proto', 'test_bsp_can_tx')
}
if ($List) {
    foreach ($key in $groups.Keys) { Write-Output ("{0}: {1}" -f $key, ($groups[$key] -join ', ')) }
    return
}
$selected = $all
if ($PSBoundParameters.ContainsKey('Suite')) {
    $requested = @($Suite -split ',' | ForEach-Object { $_.Trim() })
    foreach ($item in $requested) {
        if ($item -notin $all) { throw "Unknown suite '$item'. Use -List." }
    }
    $selected = @($all | Where-Object { $_ -in $requested })
} elseif ($Module) {
    $Module = $Module.ToLowerInvariant()
    $selected = @($groups[$Module])
}
if (-not $selected -or @($selected | Where-Object { $_ -notin $all }).Count) { throw 'Empty test selection' }
$partial = $PSBoundParameters.ContainsKey('Suite') -or $Module
if ($partial) { Write-Host "[PARTIAL] $selected (not full regression)" }

New-Item -ItemType Directory -Force -Path $buildDir | Out-Null

$commonFlags = @(
    "-std=c11",
    "-Wall",
    "-Wextra",
    "-Wdouble-promotion",
    "-Werror"
)

# 1. Pure FOC math + open-loop + encoder + motion loop + calibration scan unit tests
$focCommonSources = @(
    (Join-Path $servoDir "servo_openloop.c")
)
if (Test-Path $focDir) {
    $focFiles = Get-ChildItem -Path $focDir -Filter "*.c" | ForEach-Object { $_.FullName }
    if ($focFiles) {
        $focCommonSources += $focFiles
    }
}

$ran = @()
foreach ($entry in $focSuites) {
    if ($entry.Name -notin $selected) { continue }
    $suiteExe = Join-Path $buildDir "$($entry.Name).exe"
    $suiteSources = @((Join-Path $testsDir "$($entry.Name).c")) + $focCommonSources
    $focArgs = $commonFlags + @(
        "-DHOST_TEST",
        "-I$testsDir",
        "-I$focDir",
        "-I$servoDir"
    ) + $suiteSources + @("-o", $suiteExe, "-lm")

    Write-Host "[BUILD] gcc $($focArgs -join ' ')"
    & gcc @focArgs
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }

    $ran += $entry.Name
    if ($entry.Csv) {
        Write-Host "[RUN] $suiteExe $($entry.Csv)"
        & $suiteExe $entry.Csv
    } else {
        Write-Host "[RUN] $suiteExe"
        & $suiteExe
    }
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

# 2. Servo safety state machine, fault latch, zero-cal, speed/position loops, and CAN unit tests (mocked BSP)
$servoCommonSources = @(
    (Join-Path $testsDir "mock_bsp.c"),
    (Join-Path $canProtoDir "motion_can_proto.c")
)
if (Test-Path $focDir) {
    $focFiles2 = Get-ChildItem -Path $focDir -Filter "*.c" | ForEach-Object { $_.FullName }
    if ($focFiles2) {
        $servoCommonSources += $focFiles2
    }
}
if (Test-Path $servoDir) {
    $servoFiles = Get-ChildItem -Path $servoDir -Filter "*.c" | ForEach-Object { $_.FullName }
    if ($servoFiles) {
        $servoCommonSources += $servoFiles
    }
}

foreach ($suiteName in $servoSuites) {
    if ($suiteName -notin $selected) { continue }
    $suiteExe = Join-Path $buildDir "$suiteName.exe"
    $suiteSources = @((Join-Path $testsDir "$suiteName.c")) + $servoCommonSources
    $servoArgs = $commonFlags + @(
        "-DHOST_TEST",
        "-I$testsDir",
        "-I$focDir",
        "-I$servoDir",
        "-I$bspDir",
        "-I$canProtoDir",
        "-DSERVO_CAN_ENABLED=1"
    ) + $suiteSources + @("-o", $suiteExe, "-lm")

    if ($suiteName -in @("test_servo_scope", "test_servo_cal", "test_swing_model")) {
        $servoArgs = @("-DBOARD_CAL_SCAN_ENABLED=1") + $servoArgs
    }
    if ($suiteName -eq "test_servo_cal") {
        $servoArgs = @("-DFOC_TEST_EXTERNAL_TABLE") + $servoArgs
    }
    Write-Host "[BUILD] gcc $($servoArgs -join ' ')"
    & gcc @servoArgs
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }

    Write-Host "[RUN] $suiteExe"
    & $suiteExe
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }

    $ran += $suiteName
    if ($suiteName -eq "test_servo_cal") {
        # Exercise both configurations even when the board default changes.
        $primary = & nm $suiteExe
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        $other = if ($primary -match 'g_slow_prof') { 0 } else { 1 }
        $altExe = Join-Path $buildDir "test_servo_cal_prof_$other.exe"
        $altArgs = @("-DBOARD_SLOW_PROF=$other") + $servoArgs
        $altArgs[[array]::IndexOf($altArgs, $suiteExe)] = $altExe
        Write-Host "[BUILD] CAL_SCAN BOARD_SLOW_PROF=$other"
        & gcc @altArgs
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        $alternate = & nm $altExe
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        $off = if ($other) { $primary } else { $alternate }
        $on = if ($other) { $alternate } else { $primary }
        if (($off -match 'g_slow_prof|Servo_SlowProf_|Servo_Enc_ProfEdgeSeen|Servo_Scope_ProfValidSamples') -or
            -not ($on -match 'g_slow_prof')) {
            throw "Unexpected slow profiler symbols in CAL_SCAN builds"
        }
        Write-Host "[RUN] $altExe"
        & $altExe
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

        # Also verify the default runtime build (BOARD_CAL_SCAN_ENABLED=0) strips cal-scan symbols and rejects cal requests.
        $rtExe = Join-Path $buildDir "test_servo_cal_runtime.exe"
        $rtSources = @((Join-Path $testsDir "test_servo_cal.c")) + ($servoCommonSources | Where-Object { (Split-Path $_ -Leaf) -ne "foc_cal_scan.c" })
        $rtArgs = @("-DFOC_TEST_EXTERNAL_TABLE", "-DBOARD_CAL_SCAN_ENABLED=0") + $commonFlags + @(
            "-DHOST_TEST",
            "-I$testsDir",
            "-I$focDir",
            "-I$servoDir",
            "-I$bspDir",
            "-I$canProtoDir",
            "-DSERVO_CAN_ENABLED=1"
        ) + $rtSources + @("-o", $rtExe, "-lm")
        Write-Host "[BUILD] RUNTIME BOARD_CAL_SCAN_ENABLED=0"
        & gcc @rtArgs
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        $rtSyms = & nm $rtExe
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        $calRealPattern = '\b(collect_fast_flags|stop_scan_from_isr|abort_speed_capture|speed_capture_valid|scope_cal_cfg_valid|scope_cal_index|scope_cal_update|scope_format_cal_line|FOC_CalScan_Init|FOC_CalScan_Step|s_cal_scan|s_scan_fb|s_cal_capture_cfg)\b'
        if (($rtSyms -match $calRealPattern) -or -not ($primary -match 'FOC_CalScan_Step|scope_format_cal_line')) {
            throw "Unexpected calibration scan symbols in runtime/bench_cal builds"
        }
        Write-Host "[RUN] $rtExe"
        & $rtExe
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    }
}

if ('test_can_proto' -in $selected) {
    # 3. Shared Classic CAN 500 kbps protocol & simplified CiA 402 state machine unit tests
    $canProtoSources = @(
        (Join-Path $testsDir "test_can_proto.c"),
        (Join-Path $canProtoDir "motion_can_proto.c")
    )

    $canProtoArgs = $commonFlags + @(
        "-I$testsDir",
        "-I$canProtoDir"
    ) + $canProtoSources + @("-o", $outCanProtoExe, "-lm")

    Write-Host "[BUILD] gcc $($canProtoArgs -join ' ')"
    & gcc @canProtoArgs
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }

    Write-Host "[RUN] $outCanProtoExe"
    $ran += "test_can_proto"
    & $outCanProtoExe
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

$canTxExit = 0
if ('test_bsp_can_tx' -in $selected) {
    # 4. Exercise the actual transmit slot module without the mock BSP.
    $canTxArgs = $commonFlags + @(
        "-DHOST_TEST",
        "-I$bspDir",
        "-I$canProtoDir",
        (Join-Path $testsDir "test_bsp_can_tx.c"),
        (Join-Path $bspDir "bsp_can_tx.c"),
        "-o", $outCanTxExe
    )
    Write-Host "[BUILD] gcc $($canTxArgs -join ' ')"
    & gcc @canTxArgs
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }

    Write-Host "[RUN] $outCanTxExe"
    $ran += "test_bsp_can_tx"
    & $outCanTxExe
    $canTxExit = $LASTEXITCODE
}

if (Compare-Object $selected $ran) { throw "Suite mismatch: expected $selected; ran $ran" }
if ($partial) {
    if ($canTxExit -ne 0) { exit $canTxExit }
    if ($Module) {
        & python -B -X utf8 (Join-Path $repoRoot 'tools/check_repo.py') --module $Module
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    }
    Write-Host "[PASS] PARTIAL: $selected"
    exit 0
}

# 5. Run the repository checks even when a transmit assertion failed.
$checkScript = Join-Path $repoRoot "tools\check_repo.py"
if (-not (Test-Path $checkScript)) { throw "Missing $checkScript" } else {
    Write-Host "[CHECK] python $checkScript"
    & python $checkScript
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

# 6. Verify M3 discrete current-loop model consistency and one-click CSV -> SVG reproduction.
$m3ReproScript = Join-Path $repoRoot "tools\verify_m3_repro.py"
if (-not (Test-Path $m3ReproScript)) { throw "Missing $m3ReproScript" } else {
    Write-Host "[CHECK] python $m3ReproScript"
    & python $m3ReproScript
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

$calibrationChecks = Join-Path $repoRoot "tools\verify_m3_cal_scripts.py"
Write-Host "[CHECK] python $calibrationChecks"
& python -B $calibrationChecks
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

if ($canTxExit -eq 0) { Write-Host "[PASS] All host suites and repository checks" }
exit $canTxExit
