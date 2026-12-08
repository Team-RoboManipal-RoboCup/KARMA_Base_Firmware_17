param([string]$Compiler = "gcc")
$ErrorActionPreference = "Stop"
$projectRoot = Split-Path $PSScriptRoot -Parent
$testOutput = Join-Path $projectRoot "build/host-tests"
New-Item -ItemType Directory -Force -Path $testOutput | Out-Null
foreach ($name in @("encoder", "motor", "imu")) {
    $exe = Join-Path $testOutput "$name.exe"
    & $Compiler -std=c99 "-I$PSScriptRoot/stubs" "-I$projectRoot/Core/Inc" "$PSScriptRoot/$($name)_test.c" -o $exe -lm
    if ($LASTEXITCODE -ne 0) { throw "$name compilation failed" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "$name test failed" }
    Write-Output "$name passed"
}
