$ErrorActionPreference = "Stop"

$testsDir = $PSScriptRoot
$focDir = Join-Path $testsDir "..\firmware\foc"
$servoDir = Join-Path $testsDir "..\firmware\servo"
$buildDir = if ($env:FOC_TEST_BUILD_DIR) { $env:FOC_TEST_BUILD_DIR } else { Join-Path $testsDir "build" }
$outExe = Join-Path $buildDir "test_foc.exe"

New-Item -ItemType Directory -Force -Path $buildDir | Out-Null

$sources = @(Join-Path $testsDir "test_foc.c")
$sources += Join-Path $servoDir "servo_openloop.c"
if (Test-Path $focDir) {
    $focSources = Get-ChildItem -Path $focDir -Filter "*.c" | ForEach-Object { $_.FullName }
    if ($focSources) {
        $sources += $focSources
    }
}

$gccArgs = @(
    "-std=c11",
    "-Wall",
    "-Wextra",
    "-Wdouble-promotion",
    "-Werror",
    "-I$testsDir",
    "-I$focDir",
    "-I$servoDir"
) + $sources + @("-o", $outExe, "-lm")

Write-Host "[BUILD] gcc $($gccArgs -join ' ')"
& gcc @gccArgs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$outCsv = Join-Path $buildDir "svpwm_saddle.csv"
Write-Host "[RUN] $outExe $outCsv"
& $outExe $outCsv
exit $LASTEXITCODE
