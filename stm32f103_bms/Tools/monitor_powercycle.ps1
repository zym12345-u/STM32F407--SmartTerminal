# monitor_powercycle.ps1
# SLMC607 拔插上电自动监测：用 485 反复发 FUN=03 读 BQ76920 寄存器。
# 每次检测到「断线 -> 恢复」当作一次上电；上电后等 SettleMs 再判定状态，自动打印 PASS/FAIL。
#
# 用法：
#   powershell -File .\monitor_powercycle.ps1 -Port COM6 -DurationSec 180
#
# PASS 条件（与厂商固件正常初始化后的寄存器一致）：
#   SysStatus=0x80, SysCtrl1=0x18, SysCtrl2=0x43, Protect1=0x9F,
#   Protect2=0x7F, Protect3=0xF0, OVTrip=0xAE, UVTrip=0x96, CCCfg=0x19

param(
    [string]$Port = "COM6",
    [int]$Baud = 115200,
    [int]$DurationSec = 180,
    [int]$SettleMs = 3000,
    [int]$PollMs = 150
)

$ErrorActionPreference = "Stop"

function Read-Regs([System.IO.Ports.SerialPort]$sp) {
    $sp.DiscardInBuffer()
    [byte[]]$tx = 0xA8, 0x11, 0x03, 0x01, 0x00, 0x43
    $sp.Write($tx, 0, 6)

    $deadline = [DateTime]::Now.AddMilliseconds(120)
    $rx = New-Object System.Collections.Generic.List[byte]
    while ([DateTime]::Now -lt $deadline) {
        while ($sp.BytesToRead -gt 0) { $rx.Add([byte]$sp.ReadByte()) }
        if ($rx.Count -ge 17) { break }
        Start-Sleep -Milliseconds 5
    }
    $r = $rx.ToArray()

    for ($i = 0; $i -le $r.Length - 17; $i++) {
        if ($r[$i] -eq 0xA8 -and $r[$i + 1] -eq 0x11 -and $r[$i + 2] -eq 0x03 -and $r[$i + 3] -eq 0x0C) {
            $f = $r[$i..($i + 16)]
            $sum = 0
            foreach ($b in $f) { $sum = ($sum + $b) -band 0xFF }
            if ($sum -ne 0) { return $null }
            return @{
                SysStatus = [int]$f[4]
                SysCtrl1  = [int]$f[8]
                SysCtrl2  = [int]$f[9]
                Protect1  = [int]$f[10]
                Protect2  = [int]$f[11]
                Protect3  = [int]$f[12]
                OVTrip    = [int]$f[13]
                UVTrip    = [int]$f[14]
                CCCfg     = [int]$f[15]
            }
        }
    }
    return $null
}

function Test-Healthy($r) {
    return ($r.SysStatus -eq 0x80 -and $r.SysCtrl1 -eq 0x18 -and $r.SysCtrl2 -eq 0x43 -and
            $r.Protect1 -eq 0x9F -and $r.Protect2 -eq 0x7F -and $r.Protect3 -eq 0xF0 -and
            $r.OVTrip -eq 0xAE -and $r.UVTrip -eq 0x96 -and $r.CCCfg -eq 0x19)
}

function Explain-Fail($r) {
    $msg = @()
    if (($r.SysStatus -band 0x10) -ne 0) { $msg += "OVRD_ALERT 仍置位" }
    if ($r.SysCtrl1 -ne 0x18) { $msg += ("SysCtrl1=0x{0:X2}(应为0x18，初始化没写进去)" -f $r.SysCtrl1) }
    if (($r.SysCtrl2 -band 0x03) -ne 0x03) { $msg += ("SysCtrl2=0x{0:X2}(CHG/DSG MOS 没开)" -f $r.SysCtrl2) }
    if ($r.Protect1 -ne 0x9F -or $r.Protect2 -ne 0x7F -or $r.Protect3 -ne 0xF0 -or `
        $r.OVTrip -ne 0xAE -or $r.UVTrip -ne 0x96 -or $r.CCCfg -ne 0x19) {
        $msg += "配置寄存器不完整"
    }
    if (($r.SysStatus -band 0x78) -ne 0 -and ($r.SysStatus -band 0x10) -eq 0) { $msg += ("SysStatus=0x{0:X2} 有告警位" -f $r.SysStatus) }
    if ($msg.Count -eq 0) { $msg += "寄存器值与预期不符" }
    return ($msg -join "；")
}

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$sp.ReadTimeout = 100
$sp.WriteTimeout = 500
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.Open()
$sp.DiscardInBuffer()

Write-Host ("监听 {0} @{1}，时长 {2}s。现在可以开始拔插 J1（拔掉等 5 秒再插回）..." -f $Port, $Baud, $DurationSec)

$sw = [System.Diagnostics.Stopwatch]::StartNew()
$powered = $false
$cycle = 0; $pass = 0; $fail = 0
$cycleStartMs = 0; $judged = $false
$missCount = 0          # 连续无响应计数（去抖：偶发一次没回不算断电）

while ($sw.ElapsedMilliseconds -lt ($DurationSec * 1000)) {
    $r = Read-Regs $sp

    if ($null -eq $r) {
        $missCount++
        if ($powered -and $missCount -ge 4) {
            $powered = $false
            $missCount = 0
            Write-Host ("[{0:mm\:ss}]   断电/断线（第 {1} 次上电结束）" -f $sw.Elapsed, $cycle)
        }
        Start-Sleep -Milliseconds $PollMs
        continue
    }
    $missCount = 0

    if (-not $powered) {
        $powered = $true
        $cycle++
        $cycleStartMs = $sw.ElapsedMilliseconds
        $judged = $false
        Write-Host ("[{0:mm\:ss}] 上电 #{1} 检测到首次响应，等 {2}ms 判定..." -f $sw.Elapsed, $cycle, $SettleMs)
    }

    if ((-not $judged) -and (($sw.ElapsedMilliseconds - $cycleStartMs) -ge $SettleMs)) {
        $judged = $true
        if (Test-Healthy $r) {
            $pass++
            Write-Host ("[{0:mm\:ss}] 上电 #{1}: PASS  (SysStatus=0x80 SysCtrl1=0x18 SysCtrl2=0x43)" -f $sw.Elapsed, $cycle)
        } else {
            $fail++
            Write-Host ("[{0:mm\:ss}] 上电 #{1}: FAIL  SysStatus=0x{2:X2} SysCtrl1=0x{3:X2} SysCtrl2=0x{4:X2} Protect1=0x{5:X2} -> {6}" -f `
                $sw.Elapsed, $cycle, $r.SysStatus, $r.SysCtrl1, $r.SysCtrl2, $r.Protect1, (Explain-Fail $r))
        }
    }

    Start-Sleep -Milliseconds $PollMs
}

$sp.Close()
Write-Host ("==== 汇总：检测到上电 {0} 次，PASS {1}，FAIL {2} ====" -f $cycle, $pass, $fail)
