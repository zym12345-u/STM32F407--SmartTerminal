# run.ps1
# Host-side boundary tests for W25Q128 and 24C02 drivers (no board needed).
# Requires gcc on PATH (MinGW). Exit code 0 = all pass.
$ErrorActionPreference = "Stop"
$here   = Split-Path -Parent $MyInvocation.MyCommand.Path
$repo   = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $here))
$w25Dir = Join-Path $repo "stm32f407_hmi\Core\App\Bsp\W25Q128"
$eeDir  = Join-Path $repo "stm32f407_hmi\Core\App\Bsp\24C02"
$incW   = Join-Path $here "stub_w25q"
$incE   = Join-Path $here "stub_24c02"
$exeW   = Join-Path $env:TEMP "w25q128_host_test.exe"
$exeE   = Join-Path $env:TEMP "at24c02_host_test.exe"
$rc     = 0

Write-Host "== w25q128 host test ==" -ForegroundColor Cyan
& gcc -std=c99 -Wall -Wextra -Werror -DW25Q_HOST_TEST -I $incW -I $w25Dir `
    (Join-Path $w25Dir "bsp_W25Q128.c") (Join-Path $here "w25q128_host_test.c") -o $exeW
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $exeW
if ($LASTEXITCODE -ne 0) { $rc = 1 }

Write-Host "== at24c02 host test ==" -ForegroundColor Cyan
& gcc -std=c99 -Wall -Wextra -Werror -I $incE -I $eeDir `
    (Join-Path $eeDir "bsp_24C02.c") (Join-Path $here "at24c02_host_test.c") -o $exeE
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $exeE
if ($LASTEXITCODE -ne 0) { $rc = 1 }

exit $rc
