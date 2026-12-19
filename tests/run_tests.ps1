$ErrorActionPreference = "Stop"

$testsDir = $PSScriptRoot
$repoRoot = Split-Path -Parent $testsDir
$focDir = Join-Path $repoRoot "firmware\foc"
$servoDir = Join-Path $repoRoot "firmware\servo"
$bspDir = Join-Path $repoRoot "firmware\bsp"
$canProtoDir = Join-Path $repoRoot "common\can_proto"
$buildDir = if ($env:FOC_TEST_BUILD_DIR) { $env:FOC_TEST_BUILD_DIR } else { Join-Path $testsDir "build" }
$outFocExe = Join-Path $buildDir "test_foc.exe"
$outServoExe = Join-Path $buildDir "test_servo.exe"
$outCanProtoExe = Join-Path $buildDir "test_can_proto.exe"
$outCanTxExe = Join-Path $buildDir "test_bsp_can_tx.exe"

New-Item -ItemType Directory -Force -Path $buildDir | Out-Null

$commonFlags = @(
    "-std=c11",
    "-Wall",
    "-Wextra",
    "-Wdouble-promotion",
    "-Werror"
)

# 1. Pure FOC math + open-loop unit tests
$focSources = @(
    (Join-Path $testsDir "test_foc.c"),
    (Join-Path $servoDir "servo_openloop.c")
)
if (Test-Path $focDir) {
    $focFiles = Get-ChildItem -Path $focDir -Filter "*.c" | ForEach-Object { $_.FullName }
    if ($focFiles) {
        $focSources += $focFiles
    }
}

$focArgs = $commonFlags + @(
    "-I$testsDir",
    "-I$focDir",
    "-I$servoDir"
) + $focSources + @("-o", $outFocExe, "-lm")

Write-Host "[BUILD] gcc $($focArgs -join ' ')"
& gcc @focArgs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$outCsv = Join-Path $buildDir "svpwm_saddle.csv"
Write-Host "[RUN] $outFocExe $outCsv"
& $outFocExe $outCsv
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

# 2. Servo safety state machine, fault latch, and scope unit tests (mocked BSP)
$servoSources = @(
    (Join-Path $testsDir "test_servo.c"),
    (Join-Path $testsDir "mock_bsp.c"),
    (Join-Path $canProtoDir "motion_can_proto.c")
)
if (Test-Path $focDir) {
    $focFiles2 = Get-ChildItem -Path $focDir -Filter "*.c" | ForEach-Object { $_.FullName }
    if ($focFiles2) {
        $servoSources += $focFiles2
    }
}
if (Test-Path $servoDir) {
    $servoFiles = Get-ChildItem -Path $servoDir -Filter "*.c" | ForEach-Object { $_.FullName }
    if ($servoFiles) {
        $servoSources += $servoFiles
    }
}

$servoArgs = $commonFlags + @(
    "-I$testsDir",
    "-I$focDir",
    "-I$servoDir",
    "-I$bspDir",
    "-I$canProtoDir",
    "-DSERVO_CAN_ENABLED=1"
) + $servoSources + @("-o", $outServoExe, "-lm")

Write-Host "[BUILD] gcc $($servoArgs -join ' ')"
& gcc @servoArgs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

Write-Host "[RUN] $outServoExe"
& $outServoExe
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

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
& $outCanProtoExe
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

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
& $outCanTxExe
$canTxExit = $LASTEXITCODE

# 5. Run the repository checks even when a transmit assertion failed.
$checkScript = Join-Path $repoRoot "tools\check_repo.py"
if (Test-Path $checkScript) {
    Write-Host "[CHECK] python $checkScript"
    & python $checkScript
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

# 6. Verify M3 discrete current-loop model consistency and one-click CSV -> SVG reproduction.
$m3ReproScript = Join-Path $repoRoot "tools\verify_m3_repro.py"
if (Test-Path $m3ReproScript) {
    Write-Host "[CHECK] python $m3ReproScript"
    & python $m3ReproScript
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

exit $canTxExit
