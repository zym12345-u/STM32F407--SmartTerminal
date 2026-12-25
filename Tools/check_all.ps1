# check_all.ps1
# 一键质量门禁：编译 + 代码风格（带基线） + cppcheck 静态检查。
# 任一环节 FAIL，退出码 1；全部通过（允许 SKIP）退出码 0。
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File Tools\check_all.ps1
#   -SkipBuild        跳过编译（只改脚本/文档时用）
#   -SkipStyle        跳过风格检查
#   -SkipCppcheck     跳过 cppcheck
#   -UpdateBaseline   重新冻结风格基线（仅在有意识接受债务时用）
#
# 约定：
#   - 编译走 Keil UV4 -b，必须用 Start-Process -Wait -PassThru 才能拿到退出码与日志
#   - 风格基线在 Tools\style_baseline.json：只拦新增违规，历史债务不报
#   - cppcheck 默认在 D:\Tools\cppcheck\cppcheck.exe；找不到时记 SKIP 并提示，不误判失败

param(
    [switch]$SkipBuild,
    [switch]$SkipStyle,
    [switch]$SkipCppcheck,
    [switch]$UpdateBaseline
)

$ErrorActionPreference = "Stop"

$repo        = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$uv          = "D:\KeilMDK5\UV4\UV4.exe"
$proj        = Join-Path $repo "stm32f407_hmi\MDK-ARM\stm32f407ve.uvprojx"
$styleScript = Join-Path $repo ".trae\skills\stm32-app-architecture\scripts\check_style.ps1"
$baseline    = Join-Path $repo "Tools\style_baseline.json"
$cppCandidates = @(
    "D:\Tools\cppcheck\cppcheck.exe",
    "D:\Softwares\cppcheck\cppcheck.exe",
    "C:\Program Files\Cppcheck\cppcheck.exe",
    "C:\Program Files (x86)\Cppcheck\cppcheck.exe"
)

$script:results = @()

function Add-Result {
    param([string]$Name, [string]$Status, [string]$Detail)

    $script:results += [pscustomobject]@{ Name = $Name; Status = $Status; Detail = $Detail }
    $color = "Yellow"
    if ($Status -eq "PASS") { $color = "Green" }
    if ($Status -eq "FAIL") { $color = "Red" }
    Write-Host ("[{0}] {1}  {2}" -f $Status, $Name, $Detail) -ForegroundColor $color
}

Write-Host "== check_all：一键质量门禁 ==" -ForegroundColor Cyan
Write-Host ("工程: {0}" -f $proj) -ForegroundColor DarkGray

# ---------------- 1. 编译 ----------------
if ($SkipBuild)
{
    Add-Result "编译" "SKIP" "已指定 -SkipBuild"
}
elseif (-not (Test-Path $uv))
{
    Add-Result "编译" "FAIL" ("找不到 UV4.exe: {0}" -f $uv)
}
elseif (-not (Test-Path $proj))
{
    Add-Result "编译" "FAIL" ("找不到工程: {0}" -f $proj)
}
else
{
    $log = Join-Path $env:TEMP "check_all_build.log"
    if (Test-Path $log) { Remove-Item $log -Force }

    $p = Start-Process -FilePath $uv -ArgumentList @('-b', $proj, '-j0', '-o', $log) -Wait -PassThru

    $text = ""
    if (Test-Path $log) { $text = Get-Content $log -Raw -Encoding Default }

    $sizeMatch = [regex]::Match($text, "Program Size:.*")
    $sizeTxt = ""
    if ($sizeMatch.Success) { $sizeTxt = ($sizeMatch.Value.Trim() -replace '\s+', ' ') }

    if (($text -match '0 Error\(s\), 0 Warning\(s\)') -and ($p.ExitCode -eq 0))
    {
        Add-Result "编译" "PASS" $sizeTxt
    }
    else
    {
        $tail = ($text -split "`r?`n" | Where-Object { $_ -match 'Error|Warning' } | Select-Object -Last 3) -join " ; "
        if ($tail -eq "") { $tail = "详见 $log" }
        Add-Result "编译" "FAIL" ("exit={0}; {1}" -f $p.ExitCode, $tail)
    }
}

# ---------------- 2. 代码风格（带基线） ----------------
if ($UpdateBaseline)
{
    if (-not (Test-Path $styleScript))
    {
        Add-Result "风格基线" "FAIL" ("找不到 check_style.ps1: {0}" -f $styleScript)
    }
    else
    {
        & powershell -NoProfile -ExecutionPolicy Bypass -File $styleScript -WriteBaseline -BaselinePath $baseline
        if ($LASTEXITCODE -eq 0)
        {
            Add-Result "风格基线" "PASS" ("已重新冻结 -> {0}" -f $baseline)
        }
        else
        {
            Add-Result "风格基线" "FAIL" ("写入失败，退出码 {0}" -f $LASTEXITCODE)
        }
    }
}
elseif ($SkipStyle)
{
    Add-Result "风格" "SKIP" "已指定 -SkipStyle"
}
elseif (-not (Test-Path $styleScript))
{
    Add-Result "风格" "FAIL" ("找不到 check_style.ps1: {0}" -f $styleScript)
}
else
{
    & powershell -NoProfile -ExecutionPolicy Bypass -File $styleScript -BaselinePath $baseline
    $code = $LASTEXITCODE
    if ($code -eq 0)
    {
        Add-Result "风格" "PASS" "无新增违规（历史债务已冻结）"
    }
    elseif ($code -eq 2)
    {
        Add-Result "风格" "FAIL" ("基线文件缺失: {0}（先跑 -UpdateBaseline）" -f $baseline)
    }
    else
    {
        Add-Result "风格" "FAIL" "有新增违规，见上方明细"
    }
}

# ---------------- 3. cppcheck ----------------
if ($SkipCppcheck)
{
    Add-Result "cppcheck" "SKIP" "已指定 -SkipCppcheck"
}
else
{
    $cpp = $cppCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
    if (-not $cpp)
    {
        $cmd = Get-Command cppcheck -ErrorAction SilentlyContinue
        if ($null -ne $cmd) { $cpp = $cmd.Source }
    }

    if (-not $cpp)
    {
        Add-Result "cppcheck" "SKIP" "未安装（装到 D:\Tools\cppcheck\ 或加入 PATH 后自动启用）"
    }
    else
    {
        # include 路径从 uvprojx 读，避免和 Keil 工程配置各写一份
        $xml = Get-Content -Raw $proj
        $incStr = [regex]::Match($xml, '<IncludePath>([^<]+)</IncludePath>').Groups[1].Value
        $mdkDir = Split-Path -Parent $proj
        $incArgs = @()
        foreach ($inc in ($incStr -split ';'))
        {
            $t = $inc.Trim()
            if ($t -eq "") { continue }
            $fullInc = [System.IO.Path]::GetFullPath((Join-Path $mdkDir $t))
            $incArgs += ("-I{0}" -f $fullInc)
        }

        $appDir = Join-Path $repo "stm32f407_hmi\Core\App"
        $argList = @(
            "--enable=warning,style",
            "--inline-suppr",
            "--suppress=missingIncludeSystem",
            "--suppress=missingInclude",
            "--suppress=unmatchedSuppression",
            "--suppress=*:*/LVGL/*",
            "--suppress=*:*/Drivers/*",
            "--suppress=*:*/Middlewares/*",
            "--error-exitcode=1",
            "-DUSE_HAL_DRIVER",
            "-DSTM32F407xx",
            "-q"
        ) + $incArgs + @($appDir)

        & $cpp @argList
        if ($LASTEXITCODE -eq 0)
        {
            Add-Result "cppcheck" "PASS" "0 问题"
        }
        else
        {
            Add-Result "cppcheck" "FAIL" ("发现问题，退出码 {0}" -f $LASTEXITCODE)
        }
    }
}

# ---------------- 汇总 ----------------
$pass = @($script:results | Where-Object { $_.Status -eq "PASS" }).Count
$fail = @($script:results | Where-Object { $_.Status -eq "FAIL" }).Count
$skip = @($script:results | Where-Object { $_.Status -eq "SKIP" }).Count

Write-Host ""
$summaryColor = "Green"
if ($fail -gt 0) { $summaryColor = "Red" }
Write-Host ("== 门禁结果：{0} 通过 / {1} 失败 / {2} 跳过 ==" -f $pass, $fail, $skip) -ForegroundColor $summaryColor

foreach ($r in ($script:results | Where-Object { $_.Status -eq "FAIL" }))
{
    Write-Host ("  失败: {0}  {1}" -f $r.Name, $r.Detail) -ForegroundColor Red
}

if ($fail -gt 0) { exit 1 }
exit 0
