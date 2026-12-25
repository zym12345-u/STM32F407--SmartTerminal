# run.ps1
# Host-side unit test for Filter.c (no board needed).
# Requires gcc on PATH (MinGW). Exit code 0 = all pass.
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$repo = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $here))
$src  = Join-Path $repo "stm32f407_hmi\Core\App\Filter\Filter.c"
$inc  = Join-Path $repo "stm32f407_hmi\Core\App\Filter"
$out  = Join-Path $env:TEMP "filter_host_test.exe"

& gcc -std=c99 -Wall -Wextra -Werror -I $inc $src (Join-Path $here "filter_host_test.c") -o $out
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $out
exit $LASTEXITCODE
