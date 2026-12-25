# run.ps1
# Host-side unit test for BmsCan.c (no board needed).
# Requires gcc on PATH (MinGW). Exit code 0 = all pass.
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$repo = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $here))
$src  = Join-Path $repo "stm32f407_hmi\Core\App\Bms\BmsCan.c"
$incB = Join-Path $repo "stm32f407_hmi\Core\App\Bms"
$incT = Join-Path $repo "stm32f407_hmi\Core\App\Types"
$out  = Join-Path $env:TEMP "bms_can_host_test.exe"

& gcc -std=c99 -Wall -Wextra -Werror -I $incB -I $incT $src (Join-Path $here "bms_can_host_test.c") -o $out
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $out
exit $LASTEXITCODE
