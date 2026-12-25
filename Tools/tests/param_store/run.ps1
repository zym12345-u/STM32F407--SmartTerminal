# run.ps1
# Host-side unit test for ParamStore.c (no board needed).
# Requires gcc on PATH (MinGW). Exit code 0 = all pass.
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$repo = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $here))
$out  = Join-Path $env:TEMP "param_store_host_test.exe"
$src1 = Join-Path $repo "stm32f407_hmi\Core\App\Param\ParamStore.c"
$src2 = Join-Path $here "param_store_host_test.c"
$inc1 = Join-Path $here "stub"
$inc2 = Join-Path $repo "stm32f407_hmi\Core\App\Param"
$inc3 = Join-Path $repo "stm32f407_hmi\Core\App\Types"

& gcc -std=c99 -Wall -Wextra -Werror -I $inc1 -I $inc2 -I $inc3 $src1 $src2 -o $out
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $out
exit $LASTEXITCODE
