﻿param(
    [string]$Target = "stm32f1x",
    [string]$PyocdTarget = "stm32f103c8",
    [int]$TimeoutSec = 25
)

# ST-Link 探针脚本：检查三件事
#   1. Windows 有没有认到 ST-Link（USB VID_0483）
#   2. 机器上有没有可用的探针命令行（CubeProgrammer CLI / ST-LINK_CLI / OpenOCD / pyOCD）
#   3. 有的话直接连目标，读 Device ID（能读出来就说明 MCU 核心活着）
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File stm32f407_hmi\Tools\probe_stlink.ps1
#   powershell -ExecutionPolicy Bypass -File stm32f407_hmi\Tools\probe_stlink.ps1 -Target stm32f4x
#
# 注意：目标板必须已上电；烧录口只接 GND/SWDIO/SWCLK（3.3V 视情况）。

Write-Output "== 1. USB: ST-Link 是否被 Windows 识别 =="
$usb = @()
try {
    $usb = Get-PnpDevice -PresentOnly -ErrorAction Stop |
        Where-Object { $_.InstanceId -match "VID_0483" }
} catch {
    $usb = Get-WmiObject Win32_PnPEntity -ErrorAction SilentlyContinue |
        Where-Object { $_.DeviceID -match "VID_0483" }
}

$stlink = @($usb | Where-Object { ($_.InstanceId -match "PID_37") -or ($_.DeviceID -match "PID_37") })
if ($stlink.Count -eq 0) {
    Write-Output "  [X] 没找到 ST-Link（VID_0483 / PID_37xx）"
    Write-Output "      检查 USB 线、换个 USB 口、装 ST-Link 驱动"
} else {
    foreach ($d in $stlink) {
        $name = if ($d.FriendlyName) { $d.FriendlyName } else { $d.Name }
        $id   = if ($d.InstanceId) { $d.InstanceId } else { $d.DeviceID }
        Write-Output ("  [OK] {0}  ({1})" -f $name, $id)
    }
}

Write-Output ""
Write-Output "== 2. 本机可用的探针命令行 =="
$cli = $null
$cliKind = ""

$candidates = @(
    "C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
    "C:\Program Files (x86)\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
    "D:\Softwares\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
    "D:\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
    "C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe",
    "D:\Softwares\ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe",
    "C:\Program Files\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe"
)
foreach ($p in $candidates) {
    if (Test-Path $p) {
        $cli = $p
        if ($p -match "Programmer_CLI") { $cliKind = "cubeprog" } else { $cliKind = "stlinkutil" }
        break
    }
}
if ($null -eq $cli) {
    $c = Get-Command "STM32_Programmer_CLI" -ErrorAction SilentlyContinue
    if ($c) { $cli = $c.Source; $cliKind = "cubeprog" }
}
if ($null -eq $cli) {
    $c = Get-Command "ST-LINK_CLI" -ErrorAction SilentlyContinue
    if ($c) { $cli = $c.Source; $cliKind = "stlinkutil" }
}

if ($null -ne $cli) {
    Write-Output ("  [OK] {0}  ({1})" -f $cli, $cliKind)
} else {
    Write-Output "  [X] 没找到 STM32CubeProgrammer CLI / ST-LINK_CLI"
}

$openocd = $null
foreach ($p in @("D:\mcu-tools\openocd\bin\openocd.exe", "C:\OpenOCD\bin\openocd.exe", "D:\OpenOCD\bin\openocd.exe")) {
    if (Test-Path $p) { $openocd = $p; break }
}
if ($null -eq $openocd) {
    $c = Get-Command "openocd" -ErrorAction SilentlyContinue
    if ($c) { $openocd = $c.Source }
}
if ($null -ne $openocd) { Write-Output ("  [OK] {0}" -f $openocd) }
else { Write-Output "  [--] 没找到 OpenOCD" }

$pyocd = Get-Command "pyocd" -ErrorAction SilentlyContinue
if ($pyocd) { Write-Output ("  [OK] pyocd: {0}" -f $pyocd.Source) }
else { Write-Output "  [--] 没找到 pyocd" }

Write-Output ""
Write-Output "== 3. 连目标读 Device ID =="
if ($null -eq $cli -and $null -eq $openocd -and $null -eq $pyocd) {
    Write-Output "  [跳过] 没有可用的连接工具，无法读目标。"
    Write-Output "        装 STM32CubeProgrammer（ST 官网，免费）后重跑本脚本。"
    exit 2
}

# pyocd 兜底：先看探针在不在，再用 reset 验证能否连上目标
if ($null -eq $cli -and $null -eq $openocd) {
    $probeTxt = (& $pyocd.Source list --probes 2>&1 | Out-String)
    Write-Output "  pyocd list --probes:"
    Write-Output ($probeTxt.Trim())
    if ($probeTxt -match "No available|no available") {
        Write-Output "  [X] pyocd 也看不到探针：ST-Link 没插到电脑 / 线只供电 / 缺驱动"
        exit 3
    }

    $plog = Join-Path $env:TEMP "pyocd_probe.log"
    if (Test-Path $plog) { Remove-Item $plog -Force }
    $p = Start-Process -FilePath $pyocd.Source `
         -ArgumentList @("reset", "-t", $PyocdTarget) `
         -NoNewWindow -PassThru -RedirectStandardOutput $plog -RedirectStandardError "$plog.err"
    if (-not $p.WaitForExit($TimeoutSec * 1000)) {
        $p.Kill()
        Write-Output "  [X] pyocd 复位超时（${TimeoutSec}s）"
    }
    $out = ""
    if (Test-Path $plog)       { $out += (Get-Content $plog -Raw -ErrorAction SilentlyContinue) }
    if (Test-Path "$plog.err") { $out += "`r`n" + (Get-Content "$plog.err" -Raw -ErrorAction SilentlyContinue) }
    if ([string]::IsNullOrWhiteSpace($out)) { $out = "(pyocd 没有输出)" }
    Write-Output "  --- pyocd 输出 ---"
    Write-Output $out.Trim()
    Write-Output ""
    if ($p.ExitCode -eq 0) {
        Write-Output "== 4. 结论 =="
        Write-Output "  [OK] 目标有应答，MCU 核心活着。"
    } else {
        Write-Output "== 4. 结论 =="
        Write-Output "  [X] 目标无应答（见上面输出）。先查供电/SWDIO/SWCLK/GND。"
    }
    exit 0
}

$log = Join-Path $env:TEMP "stlink_probe.log"
if (Test-Path $log) { Remove-Item $log -Force }

if ($null -ne $cli) {
    if ($cliKind -eq "cubeprog") {
        # -c port=SWD mode=UR：SWD 连接，"under reset" 适合跑飞/锁住的芯片
        $toolArgs = @("-c", "port=SWD mode=UR", "-q")
    } else {
        $toolArgs = @("-c", "SWD", "UR", "-q")
    }
    $p = Start-Process -FilePath $cli -ArgumentList $toolArgs -NoNewWindow -PassThru `
         -RedirectStandardOutput $log -RedirectStandardError "$log.err"
    if (-not $p.WaitForExit($TimeoutSec * 1000)) {
        $p.Kill()
        Write-Output "  [X] 连接超时（${TimeoutSec}s），目标可能没上电或 SWD 没接对"
    }
} else {
    $cfg = Join-Path (Split-Path $PSScriptRoot -Parent) ".."
    $p = Start-Process -FilePath $openocd `
         -ArgumentList @("-f", "interface/stlink.cfg", "-f", "target/$Target.cfg",
                         "-c", "init; reset halt; flash probe 0; exit") `
         -NoNewWindow -PassThru -RedirectStandardOutput $log -RedirectStandardError "$log.err"
    if (-not $p.WaitForExit($TimeoutSec * 1000)) {
        $p.Kill()
        Write-Output "  [X] OpenOCD 连接超时（${TimeoutSec}s）"
    }
}

$out = ""
if (Test-Path $log)     { $out += (Get-Content $log -Raw -ErrorAction SilentlyContinue) }
if (Test-Path "$log.err") { $out += "`r`n" + (Get-Content "$log.err" -Raw -ErrorAction SilentlyContinue) }
if ([string]::IsNullOrWhiteSpace($out)) { $out = "(工具没有输出)" }
Write-Output "  --- 工具输出 ---"
Write-Output $out.Trim()

Write-Output ""
Write-Output "== 4. 结论 =="
if ($out -match "Device ID|device id|0x41|0x410|flash size|Flash size|STM32F10") {
    Write-Output "  [OK] 目标有应答，MCU 核心活着 —— 可以擦除重烧。"
} elseif ($out -match "No STM32|not found|Error|error|failed|Failed|Cannot|can't|无法") {
    Write-Output "  [X] 目标无应答。先确认：目标是否上电 / SWDIO/SWCLK 是否接反 / GND 是否共地。"
} else {
    Write-Output "  [??] 无法自动判断，把上面输出贴给作者看。"
}
