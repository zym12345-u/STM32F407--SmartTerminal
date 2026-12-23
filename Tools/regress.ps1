# regress.ps1
# 串口回归脚本：按 07_清单/清单_回归_2026-12-14.md 的 AUTO 用例，逐条注入并比对回显。
#
# 两种模式：
#   真机： .\Tools\regress.ps1 -Port COM3
#         前提是板子烧的是 BMS_SOURCE_RS485=0 的仿真固件，否则前置检查会直接拦下。
#   干跑： .\Tools\regress.ps1 -DryRun
#         内置一个按固件同规则的虚拟设备，用来验证脚本的解析/判定逻辑，不碰串口。
#
# 判定：每一步的 Expect 里的正则必须全部命中；NotExpect 里的一条都不能命中。
# 退出码：0=全部通过；1=有失败；2=前置检查失败（连不上串口/固件不是仿真模式）。
#
# 范围说明：本脚本只覆盖走 USART1 文本命令的用例（R01~R06、R10、R11）。
#   R07/R08 需要在屏上点 ACK；R09 需要 485 口发 Modbus 帧；R12~R19 需要真板/改代码。
#   这些都留在清单里人工执行。

param(
    [string]$Port = "COM3",
    [int]$Baud = 115200,
    [switch]$DryRun,
    [string[]]$Only = @(),
    [int]$DefaultTimeoutMs = 3000
)

$ErrorActionPreference = "Stop"

# ---------------------------------------------------------------- 结果记录
$script:Results = @()
$script:DryRun = [bool]$DryRun
$script:DefaultTimeoutMs = $DefaultTimeoutMs

# ---------------------------------------------------------------- 串口封装
function Connect-Port {
    param([string]$Name, [int]$BaudRate)

    $sp = New-Object System.IO.Ports.SerialPort $Name, $BaudRate, 'None', 8, 'One'
    $sp.ReadTimeout = 100
    $sp.WriteTimeout = 1000
    # 【DTR 必须保持低电平】2026-12-23 真机实测：本板 DTR 经自动复位电路接到 NRST，
    # DTR 拉高会把 MCU 按在复位状态 —— 打开串口后 8 秒零输出，前置检查必然失败。
    # 原写法 $sp.DtrEnable = $true 是照搬 ESP 系例程留下的，对本板是错的。
    $sp.DtrEnable = $false
    $sp.RtsEnable = $false
    $sp.Open()
    $sp.DiscardInBuffer()
    return $sp
}

# 发一行命令并等回显：等到 Expect 全部命中（或超时）为止
function Invoke-RealStep {
    param($Dev, $Step)

    $expect = @($Step.Expect)
    $timeout = if ($null -ne $Step.TimeoutMs) { [int]$Step.TimeoutMs } else { $script:DefaultTimeoutMs }

    $Dev.DiscardInBuffer()
    $Dev.WriteLine($Step.Cmd)

    $sb = New-Object System.Text.StringBuilder
    $sw = [System.Diagnostics.Stopwatch]::StartNew()

    while ($sw.ElapsedMilliseconds -lt $timeout) {
        $chunk = $Dev.ReadExisting()
        if ($chunk) { [void]$sb.Append($chunk) }

        $text = $sb.ToString()
        $hit = $true
        foreach ($p in $expect) {
            if ($text -notmatch $p) { $hit = $false; break }
        }
        # 只做"必须不出现"判定的步骤，要熬满超时才敢下结论
        if ($hit -and ($null -eq $Step.NotExpect)) { break }
        Start-Sleep -Milliseconds 25
    }
    return $sb.ToString()
}

# ---------------------------------------------------------------- 干跑仿真器
# 规则与 BmsSim.c / AlarmMgr.c 保持一致：报警用 AlarmMgr 的阈值，保护用 BmsSim 的阈值
$script:Emu = @{
    Cell   = @(3700, 3700, 3700, 3700, 3700)
    Cur    = 0
    Temp   = @(250, 248)          # 滤波后温度（对外发布值）
    TempRaw = @(250, 248)         # 注入的原始温度（等于传感器读数）
    TempWin = @(@(250, 250, 250), @(248, 248, 248))
    TempIdx = @(0, 0)
    TempYQ8 = @((250 * 256), (248 * 256))
    Link   = $true
    Seq    = 0
    Active = 0
    State  = 0          # BMS_ST_IDLE
    RecoverStart = 0
    Now    = 0          # 虚拟毫秒时钟，配合 WaitMs 模拟状态机迁移
}

# C 风格整数除法（向 0 截断），用于复现 Filter.c 的 Q8 定点运算
function Emu-TruncDiv {
    param([int]$A, [int]$B)
    return [int]([Math]::Truncate([double]$A / [double]$B))
}

# 温度滤波一拍：3 点中值 + Q8 一阶低通（α=1/4），与 Filter.c 逐位一致
function Emu-TempTick {
    $s = $script:Emu
    for ($ch = 0; $ch -lt 2; $ch++) {
        $win = @($s.TempWin[$ch][0], $s.TempWin[$ch][1], $s.TempWin[$ch][2])
        $idx = [int]$s.TempIdx[$ch]
        $win[$idx] = [int]$s.TempRaw[$ch]
        $s.TempWin[$ch] = $win
        $s.TempIdx[$ch] = ($idx + 1) % 3
        $arr = @($win[0], $win[1], $win[2]) | Sort-Object
        $med = [int]$arr[1]
        $y = [int]$s.TempYQ8[$ch]
        $y = $y + (Emu-TruncDiv ($med * 256 - $y) 4)
        $s.TempYQ8[$ch] = $y
        if ($y -ge 0) {
            $s.Temp[$ch] = Emu-TruncDiv ($y + 128) 256
        } else {
            $s.Temp[$ch] = Emu-TruncDiv ($y - 128) 256
        }
    }
}

function Emu-ProtectFlags {
    $s = $script:Emu
    $f = 0
    $max = ($s.Cell | Measure-Object -Maximum).Maximum
    $min = ($s.Cell | Measure-Object -Minimum).Minimum
    if ($max -gt 4250) { $f = $f -bor 0x0001 }
    if ($min -lt 3000) { $f = $f -bor 0x0002 }
    if (($s.Cur -gt 10000) -or ($s.Cur -lt -8000)) { $f = $f -bor 0x0004 }
    foreach ($t in $s.Temp) {
        if ($t -gt 550) { $f = $f -bor 0x0008 }
        if ($t -lt -100) { $f = $f -bor 0x0010 }
    }
    if (($max - $min) -gt 300) { $f = $f -bor 0x0020 }
    return $f
}

# 单个报警位的带死区更新，对应 AlarmMgr 的 Alarm_EvalBit
function Emu-EvalBit {
    param([int]$Act, [int]$Code, [bool]$Set, [bool]$Clr)

    if (($Act -band $Code) -eq 0) {
        if ($Set) { return ($Act -bor $Code) }
    } else {
        if ($Clr) { return ($Act -band (-bnot $Code)) }
    }
    return $Act
}

# 按固件规则推进报警集合（带回差）：链路断时只保留 OFFLINE
function Emu-UpdateAlarms {
    $s = $script:Emu

    if (-not $s.Link) {
        $s.Active = 0x0040
        return
    }

    $act = [int]$s.Active -band (-bnot 0x0040)
    $pf  = Emu-ProtectFlags
    $max = ($s.Cell | Measure-Object -Maximum).Maximum
    $min = ($s.Cell | Measure-Object -Minimum).Minimum
    $dv  = $max - $min

    $act = Emu-EvalBit $act 0x0001 (($max -gt 4200) -or (($pf -band 0x0001) -ne 0)) `
                                   (($max -lt 4150) -and (($pf -band 0x0001) -eq 0))
    $act = Emu-EvalBit $act 0x0002 (($min -lt 3100) -or (($pf -band 0x0002) -ne 0)) `
                                   (($min -gt 3200) -and (($pf -band 0x0002) -eq 0))
    $act = Emu-EvalBit $act 0x0020 ($dv -gt 100) ($dv -lt 80)

    $tmax = ($s.Temp | Measure-Object -Maximum).Maximum
    $tmin = ($s.Temp | Measure-Object -Minimum).Minimum
    $act = Emu-EvalBit $act 0x0008 ($tmax -gt 550) ($tmax -lt 500)
    $act = Emu-EvalBit $act 0x0010 ($tmin -lt 0)   ($tmin -gt 30)

    $iabs = [Math]::Abs($s.Cur)
    $act = Emu-EvalBit $act 0x0004 ($iabs -gt 5000) ($iabs -lt 4500)

    $s.Active = $act
}

function Emu-LevelOf([int]$Mask) {
    if (($Mask -band 0x005F) -ne 0) { return 2 }   # OV/UV/OC/OT/UT/OFFLINE
    if ($Mask -ne 0) { return 1 }
    return 0
}

# 联锁动作：与 AlarmMgr.c 的 s_policy 表一致
function Emu-InterlockOf([int]$Mask) {
    $il = 0
    if (($Mask -band 0x0001) -ne 0) { $il = $il -bor 1 }   # OV: 禁充
    if (($Mask -band 0x0002) -ne 0) { $il = $il -bor 2 }   # UV: 禁放
    if (($Mask -band 0x001C) -ne 0) { $il = $il -bor 3 }   # OC/OT/UT: 禁充放
    return $il
}

# 主 DTC：与 AlarmMgr.c 的表顺序一致（CRITICAL 先于 WARNING）
function Emu-PrimaryDtc([int]$Mask) {
    $map = @(
        @(0x0001, 0x0101), @(0x0002, 0x0102), @(0x0004, 0x0103), @(0x0008, 0x0104),
        @(0x0010, 0x0105), @(0x0040, 0x0201), @(0x0020, 0x0106), @(0x0080, 0x0301)
    )
    foreach ($m in $map) {
        if (($Mask -band $m[0]) -ne 0) { return $m[1] }
    }
    return 0
}

# 推进一次报警状态并把变化折成固件那行日志；没变化返回空串
function Emu-AlarmDiff {
    $old = [int]$script:Emu.Active
    Emu-UpdateAlarms
    $now = [int]$script:Emu.Active
    if ($now -eq $old) { return "" }
    $set = $now -band (-bnot $old)
    $clr = $old -band (-bnot $now)
    return ("[ALM] +0x{0:X4} -0x{1:X4} active=0x{2:X4} lv={3}" -f $set, $clr, $now, (Emu-LevelOf $now))
}

# 故障有效：AFE 硬保护动作位（不含只告警不关断的压差 0x20）或软件联锁
function Emu-FaultActive {
    $pf = Emu-ProtectFlags
    if (($pf -band 0x001F) -ne 0) { return $true }
    return ((Emu-InterlockOf ([int]$script:Emu.Active)) -ne 0)
}

# 状态机一拍（对应 BmsState.c 的 BmsState_Eval）
function Emu-EvalState {
    $s = $script:Emu
    $fault = Emu-FaultActive
    switch ([int]$s.State) {
        3 {
            if (-not $fault) { $s.State = 4; $s.RecoverStart = $s.Now }
        }
        4 {
            if ($fault) { $s.State = 3; $s.RecoverStart = $s.Now }
            elseif (($s.Now - $s.RecoverStart) -ge 2000) { $s.State = 0 }
        }
        default {
            if ($fault) { $s.State = 3 }
            elseif ($s.Cur -gt 50) { $s.State = 2 }       # DSG
            elseif ($s.Cur -lt -50) { $s.State = 1 }      # CHG
            else { $s.State = 0 }                         # IDLE
        }
    }
}

# 推进虚拟时钟：按 200ms 节拍评估状态机（与 BmsSim 定时器同节拍）
function Emu-Advance {
    param([int]$Ms)
    if ($Ms -le 0) { return }
    $left = $Ms
    while ($left -gt 0) {
        $tick = if ($left -ge 200) { 200 } else { $left }
        $script:Emu.Now += $tick
        $left -= $tick
        if ($tick -eq 200) { Emu-TempTick }   # BmsSim 定时器 200ms 一拍，只在这拍推滤波
        Emu-UpdateAlarms
        Emu-EvalState
    }
}

function Emu-Status {
    $s = $script:Emu
    $pf  = Emu-ProtectFlags
    $max = ($s.Cell | Measure-Object -Maximum).Maximum
    $min = ($s.Cell | Measure-Object -Minimum).Minimum
    $sum = ($s.Cell | Measure-Object -Sum).Sum
    $chg = 1; $dsg = 1
    if (($pf -band 0x001D) -ne 0) { $chg = 0 }   # OV|OC|OT|UT
    if (($pf -band 0x001E) -ne 0) { $dsg = 0 }   # UV|OC|OT|UT
    # 软件联锁：活动严重报警提前禁止充/放
    $almMask = [int]$s.Active
    $il = Emu-InterlockOf $almMask
    if (($il -band 1) -ne 0) { $chg = 0 }
    if (($il -band 2) -ne 0) { $dsg = 0 }
    $bal = 0
    if ((($max - $min) -gt 30) -and ($s.Cur -lt 500)) {
        for ($i = 0; $i -lt 5; $i++) {
            if ($s.Cell[$i] -gt ($min + 20)) { $bal = $bal -bor (1 -shl $i) }
        }
    }
    $s.Seq = $s.Seq + 1

    $lines = @()
    $lines += ("[BMS] pack={0}mV cur={1}mA soc=80% state={3} pf=0x{2:X4}" -f $sum, $s.Cur, $pf, $s.State)
    $lines += ("[BMS] cell: {0} {1} {2} {3} {4} mV, max={5} min={6} dV={7}" -f `
               $s.Cell[0], $s.Cell[1], $s.Cell[2], $s.Cell[3], $s.Cell[4], $max, $min, ($max - $min))
    $lines += ("[BMS] temp={0},{1} Cx10 chg={2} dsg={3} bal=0x{4:X2}" -f `
               $s.Temp[0], $s.Temp[1], $chg, $dsg, $bal)
    $linkTxt = if ($s.Link) { "link-up" } else { "link-DOWN" }
    $lines += ("[BMS] seq={0} sim={1}" -f $s.Seq, $linkTxt)
    $lines += ("[BMS] alm=0x{0:X4} unack=0x{0:X4} lv={1} il=0x{2:X2} dtc=0x{3:X4}" -f `
               $almMask, (Emu-LevelOf $almMask), $il, (Emu-PrimaryDtc $almMask))
    return ($lines -join "`r`n")
}

function Invoke-EmuStep {
    param($Step)

    $cmd = $Step.Cmd.Trim()
    $out = ""

    if ($cmd -match '^bms\s+cell\s+(\d+)\s+(\d+)$') {
        $idx = [int]$Matches[1]; $mv = [int]$Matches[2]
        if (($idx -ge 1) -and ($idx -le 5) -and ($mv -ge 2500) -and ($mv -le 4500)) {
            $script:Emu.Cell[$idx - 1] = $mv
            $out = "[BMS] cell $idx = $mv mV"
        } else {
            $out = "[CMD] usage: bms cell <1-5> <2500-4500>"
        }
    }
    elseif ($cmd -match '^bms\s+cur\s+(-?\d+)$') {
        $script:Emu.Cur = [int]$Matches[1]
        $out = "[BMS] current = $($script:Emu.Cur) mA"
    }
    elseif ($cmd -match '^bms\s+temp\s+(\d+)\s+(-?\d+)$') {
        $idx = [int]$Matches[1]; $c10 = [int]$Matches[2]
        if (($idx -ge 1) -and ($idx -le 2) -and ($c10 -ge -400) -and ($c10 -le 1000)) {
            $script:Emu.TempRaw[$idx - 1] = $c10
            $out = "[BMS] temp$idx = $c10 x10C"
        } else {
            $out = "[CMD] usage: bms temp <1-2> <-400-1000>"
        }
    }
    elseif ($cmd -match '^bms\s+link\s+(\d+)$') {
        $script:Emu.Link = ([int]$Matches[1] -ne 0)
        $out = if ($script:Emu.Link) { "[BMS] link = up" } else { "[BMS] link = DOWN, expect ALM_BMS_OFFLINE in 3s" }
    }
    elseif ($cmd -match '^bms\s+clear$') {
        $out = "[BMS] faults cleared"
    }
    elseif ($cmd -match '^bms\s+status$') {
        $out = Emu-Status
    }
    else {
        $out = "[CMD] usage: bms status|cell <1-5> <mv>|cur <ma>|temp <1-2> <c10>|link <0|1>|clear|mos <chg> <dsg>"
    }

    $diff = Emu-AlarmDiff
    if ($diff -ne "") { $out = "$out`r`n$diff" }
    return $out
}

function Reset-Emu {
    $script:Emu.Cell    = @(3700, 3700, 3700, 3700, 3700)
    $script:Emu.Cur     = 0
    $script:Emu.Temp    = @(250, 248)
    $script:Emu.TempRaw = @(250, 248)
    $script:Emu.TempWin = @(@(250, 250, 250), @(248, 248, 248))
    $script:Emu.TempIdx = @(0, 0)
    $script:Emu.TempYQ8 = @((250 * 256), (248 * 256))
    $script:Emu.Link    = $true
    $script:Emu.Active  = 0
    $script:Emu.State   = 0
    $script:Emu.RecoverStart = 0
}

# ---------------------------------------------------------------- 判定
# 取出回显里最后一个 alm= / active= 的掩码；两处都找不到返回 $null
function Get-LastMask {
    param([string]$Text)

    foreach ($name in @("alm", "active")) {
        $ms = [regex]::Matches($Text, "$name=0x([0-9A-Fa-f]{4})")
        if ($ms.Count -gt 0) {
            return [Convert]::ToInt32($ms[$ms.Count - 1].Groups[1].Value, 16)
        }
    }
    return $null
}

# 取出最后一个 pf=0x....（保护标志），没有返回 $null
function Get-LastPf {
    param([string]$Text)

    $ms = [regex]::Matches($Text, "pf=0x([0-9A-Fa-f]{4})")
    if ($ms.Count -eq 0) { return $null }
    return [Convert]::ToInt32($ms[$ms.Count - 1].Groups[1].Value, 16)
}

function Test-StepOutput {
    param([string]$Text, $Step)

    if ($null -ne $Step.Expect) {
        foreach ($p in @($Step.Expect)) {
            if ($Text -notmatch $p) { return $false }
        }
    }
    if ($null -ne $Step.NotExpect) {
        foreach ($p in @($Step.NotExpect)) {
            if ($Text -match $p) { return $false }
        }
    }

    # 位判定：只要 alm/active 里对应位为 1（或为 0），不要求整掩码完全相等，
    # 这样别的报警同时在也不影响本条的结论
    if (($null -ne $Step.MaskSet) -or ($null -ne $Step.MaskClear)) {
        $mask = Get-LastMask $Text
        if ($null -eq $mask) { return $false }
        if ($null -ne $Step.MaskSet) {
            foreach ($bit in @($Step.MaskSet)) {
                if (($mask -band $bit) -eq 0) { return $false }
            }
        }
        if ($null -ne $Step.MaskClear) {
            foreach ($bit in @($Step.MaskClear)) {
                if (($mask -band $bit) -ne 0) { return $false }
            }
        }
    }

    # pf 同理：压差位经常会顺带置上，不能用等值比较
    if (($null -ne $Step.PfSet) -or ($null -ne $Step.PfClear)) {
        $pf = Get-LastPf $Text
        if ($null -eq $pf) { return $false }
        if ($null -ne $Step.PfSet) {
            foreach ($bit in @($Step.PfSet)) {
                if (($pf -band $bit) -eq 0) { return $false }
            }
        }
        if ($null -ne $Step.PfClear) {
            foreach ($bit in @($Step.PfClear)) {
                if (($pf -band $bit) -ne 0) { return $false }
            }
        }
    }
    return $true
}

# ---------------------------------------------------------------- 用例定义
# 每条：Id / Name / Steps
#   Cmd      要发的命令
#   Expect   必须命中的正则（全部）
#   NotExpect 必须不命中的正则
#   MaskSet / MaskClear  对 alm= / active= 掩码做位判定，不要求整掩码相等
#   WaitMs   发完命令后等多久（等报警那 500ms 周期跑过去）
#   TimeoutMs 本步最长等待，默认取 DefaultTimeoutMs
$script:Cases = @(
    @{
        Id = "R01"; Name = "单体过压 - 报警置位、禁充并给出 DTC"
        Steps = @(
            @{ Cmd = "bms cell 1 4300"; Expect = @('cell 1 = 4300'); WaitMs = 1000 },
            @{ Cmd = "bms status"; Expect = @('chg=0', 'dsg=1', 'il=0x01', 'dtc=0x0101', 'state=3')
               PfSet = 0x0001; MaskSet = 0x0001 }
        )
    },
    @{
        Id = "R02"; Name = "过压回差 - 4180 保持、4100 才清除"
        Steps = @(
            @{ Cmd = "bms cell 1 4300"; WaitMs = 1000 },
            @{ Cmd = "bms status"; MaskSet = 0x0001 },
            @{ Cmd = "bms cell 1 4180"; WaitMs = 1000 },
            @{ Cmd = "bms status"; MaskSet = 0x0001; PfClear = 0x0001; Expect = @('il=0x01') },
            @{ Cmd = "bms cell 1 4100"; WaitMs = 1000 },
            @{ Cmd = "bms status"; MaskClear = 0x0001; Expect = @('il=0x00') }
        )
    },
    @{
        Id = "R03"; Name = "单体欠压 - 软件联锁禁放先于 AFE 硬保护"
        Steps = @(
            @{ Cmd = "bms cell 1 3050"; Expect = @('cell 1 = 3050'); WaitMs = 1000 },
            @{ Cmd = "bms status"; Expect = @('chg=1', 'dsg=0', 'il=0x02', 'dtc=0x0102', 'state=3')
               PfClear = 0x0002; MaskSet = 0x0002 },
            @{ Cmd = "bms cell 1 2900"; Expect = @('cell 1 = 2900'); WaitMs = 700 },
            @{ Cmd = "bms status"; Expect = @('chg=1', 'dsg=0', 'state=3'); PfSet = 0x0002; MaskSet = 0x0002 }
        )
    },
    @{
        Id = "R04"; Name = "过温与低温 - 联锁禁充放"
        Steps = @(
            # P1-7 起温度先过 3 点中值 + α=1/4 一阶低通：25→60℃ 约 8 拍(1.6s)越过 OT 阈值，
            # 再留 500ms 报警轮询 + 余量，等待从 1000ms 加到 2600/3000/1600ms
            @{ Cmd = "bms temp 1 600"; WaitMs = 2600 },
            @{ Cmd = "bms status"; Expect = @('il=0x03', 'dtc=0x0104'); MaskSet = 0x0008 },
            @{ Cmd = "bms temp 1 -50"; WaitMs = 3000 },
            @{ Cmd = "bms status"; Expect = @('il=0x03', 'dtc=0x0105'); MaskSet = 0x0010; MaskClear = 0x0008 },
            @{ Cmd = "bms temp 1 250"; WaitMs = 1600 },
            @{ Cmd = "bms status"; Expect = @('il=0x00', 'state=4'); MaskClear = 0x0010 }
        )
    },
    @{
        Id = "R05"; Name = "压差告警 - 只报不关断且启动均衡"
        Steps = @(
            @{ Cmd = "bms cell 1 3800"; WaitMs = 400 },
            @{ Cmd = "bms cell 2 3600"; WaitMs = 700 },
            @{ Cmd = "bms status"; Expect = @('chg=1', 'dsg=1', 'il=0x00', 'state=0'); MaskSet = 0x0020; NotExpect = @('bal=0x00') }
        )
    },
    @{
        Id = "R06"; Name = "过流联锁 - 6000 软件联锁禁充放、12000 AFE 硬保护"
        Steps = @(
            @{ Cmd = "bms cur 6000"; WaitMs = 1000 },
            @{ Cmd = "bms status"; Expect = @('pf=0x0000', 'chg=0', 'dsg=0', 'il=0x03', 'dtc=0x0103', 'state=3')
               MaskSet = 0x0004 },
            @{ Cmd = "bms cur 12000"; WaitMs = 700 },
            @{ Cmd = "bms status"; Expect = @('chg=0', 'dsg=0', 'il=0x03', 'state=3'); PfSet = 0x0004; MaskSet = 0x0004 }
        )
    },
    @{
        Id = "R10"; Name = "链路断开 - 3s 后 OFFLINE 且清数值报警"
        Steps = @(
            @{ Cmd = "bms link 0"; Expect = @('link = DOWN'); WaitMs = 3500 },
            @{ Cmd = "bms status"; Expect = @('link-DOWN', 'il=0x00'); MaskSet = 0x0040
               MaskClear = @(0x0001, 0x0002, 0x0004, 0x0008, 0x0010, 0x0020) }
        )
    },
    @{
        Id = "R11"; Name = "链路恢复 - OFFLINE 清除"
        Steps = @(
            @{ Cmd = "bms link 0"; Expect = @('link = DOWN'); WaitMs = 3500 },
            @{ Cmd = "bms status"; MaskSet = 0x0040 },
            @{ Cmd = "bms link 1"; Expect = @('link = up'); WaitMs = 800 },
            @{ Cmd = "bms status"; Expect = @('link-up', 'il=0x00'); MaskClear = 0x0040 }
        )
    },
    @{
        Id = "R21"; Name = "状态机 - 充放方向/保护/恢复五态"
        Steps = @(
            @{ Cmd = "bms status"; Expect = @('state=0') },
            @{ Cmd = "bms cur 200"; WaitMs = 500 },
            @{ Cmd = "bms status"; Expect = @('state=2') },
            @{ Cmd = "bms cur -200"; WaitMs = 500 },
            @{ Cmd = "bms status"; Expect = @('state=1') },
            @{ Cmd = "bms cur 0"; WaitMs = 500 },
            @{ Cmd = "bms status"; Expect = @('state=0') },
            @{ Cmd = "bms cell 1 4300"; WaitMs = 1000 },
            @{ Cmd = "bms status"; Expect = @('state=3') },
            @{ Cmd = "bms cell 1 3700"; WaitMs = 1000 },
            @{ Cmd = "bms status"; Expect = @('state=4', 'il=0x00') },
            @{ Cmd = "bms cell 1 3700"; WaitMs = 2000 },
            @{ Cmd = "bms status"; Expect = @('state=0') }
        )
    }
)

# 每条用例开始前的归零动作，避免上一条的注入污染下一条
$script:ResetCmds = @(
    "bms link 1", "bms cur 0",
    "bms cell 1 3700", "bms cell 2 3700", "bms cell 3 3700", "bms cell 4 3700", "bms cell 5 3700",
    "bms temp 1 250", "bms temp 2 248", "bms clear"
)

# ---------------------------------------------------------------- 主流程
function Invoke-Case {
    param($Dev, $Case)

    $failStep = 0
    $failText = ""
    $failExpect = ""

    for ($i = 0; $i -lt $Case.Steps.Count; $i++) {
        $step = $Case.Steps[$i]

        if ($script:DryRun) {
            $text = Invoke-EmuStep $step
            if ($null -ne $step.WaitMs) { Emu-Advance ([int]$step.WaitMs) }
        } else {
            $text = Invoke-RealStep $Dev $step
            # 报警判定在 MonitorTask 500ms 周期里跑，注入后必须等它跑过去再查快照
            if ($null -ne $step.WaitMs) { Start-Sleep -Milliseconds ([int]$step.WaitMs) }
        }

        if (-not (Test-StepOutput $text $step)) {
            $failStep = $i + 1
            $failText = $text
            $want = @()
            if ($null -ne $step.Expect)    { $want += "需匹配: " + (@($step.Expect) -join " & ") }
            if ($null -ne $step.NotExpect) { $want += "需不含: " + (@($step.NotExpect) -join " / ") }
            if ($null -ne $step.MaskSet)   { $want += "需置位: 0x" + ((@($step.MaskSet)   | ForEach-Object { "{0:X4}" -f $_ }) -join ",") }
            if ($null -ne $step.MaskClear) { $want += "需清零: 0x" + ((@($step.MaskClear) | ForEach-Object { "{0:X4}" -f $_ }) -join ",") }
            if ($null -ne $step.PfSet)     { $want += "pf 需置位: 0x" + ((@($step.PfSet)   | ForEach-Object { "{0:X4}" -f $_ }) -join ",") }
            if ($null -ne $step.PfClear)   { $want += "pf 需清零: 0x" + ((@($step.PfClear) | ForEach-Object { "{0:X4}" -f $_ }) -join ",") }
            $failExpect = $want -join "; "
            break
        }
    }

    $ok = ($failStep -eq 0)
    $script:Results += [pscustomobject]@{
        Id = $Case.Id; Name = $Case.Name; Ok = $ok; Step = $failStep
    }

    if ($ok) {
        Write-Host ("[{0}] PASS  {1}" -f $Case.Id, $Case.Name) -ForegroundColor Green
    } else {
        Write-Host ("[{0}] FAIL  {1}" -f $Case.Id, $Case.Name) -ForegroundColor Red
        Write-Host ("        第 {0} 步失败  {1}" -f $failStep, $failExpect) -ForegroundColor Yellow
        $shown = $failText.Trim()
        if ($shown.Length -gt 600) { $shown = $shown.Substring(0, 600) + "..." }
        Write-Host ("        实际回显: {0}" -f ($shown -replace "`r`n", " | ")) -ForegroundColor DarkGray
    }
    return $ok
}

$dev = $null
try {
    if ($script:DryRun) {
        Write-Host "== 干跑模式：使用内置虚拟设备，不打开串口 ==" -ForegroundColor Cyan
    } else {
        Write-Host ("== 连接串口 {0} @ {1} ==" -f $Port, $Baud) -ForegroundColor Cyan
        $dev = Connect-Port -Name $Port -BaudRate $Baud

        # 前置检查：必须是仿真固件，否则注入命令会被拒，后面全错
        $probe = Invoke-RealStep $dev @{ Cmd = "bms status"; Expect = @('seq='); TimeoutMs = 1500 }
        if ($probe -match 'injection ignored') {
            Write-Host "前置检查失败：固件是 BMS_SOURCE_RS485=1（真板模式），注入无效。" -ForegroundColor Red
            Write-Host "请把 bsp_RS485.h 的 BMS_SOURCE_RS485 改成 0 后重新编译烧录。" -ForegroundColor Red
            exit 2
        }
        if ($probe -notmatch 'seq=\d+') {
            Write-Host "前置检查失败：串口无有效回显，检查端口号/波特率/是否被串口助手占用。" -ForegroundColor Red
            Write-Host ("收到的内容: {0}" -f $probe) -ForegroundColor DarkGray
            exit 2
        }
    }

    $targets = $script:Cases
    if ($Only.Count -gt 0) {
        $targets = $script:Cases | Where-Object { $Only -contains $_.Id }
        if ($targets.Count -eq 0) {
            Write-Host ("没有匹配的用例: {0}" -f ($Only -join ",")) -ForegroundColor Red
            exit 1
        }
    }

    foreach ($case in $targets) {
        # 归零：干跑直接重置模型；真机发命令并留出两个判定周期
        if ($script:DryRun) {
            Reset-Emu
        } else {
            $dev.DiscardInBuffer()
            foreach ($c in $script:ResetCmds) { $dev.WriteLine($c) }
            Start-Sleep -Milliseconds 1200
            $dev.DiscardInBuffer()
        }
        [void](Invoke-Case $dev $case)
    }

    $passed = @($script:Results | Where-Object { $_.Ok }).Count
    $failed = @($script:Results | Where-Object { -not $_.Ok }).Count

    Write-Host ""
    Write-Host ("== 结果：{0} 通过 / {1} 失败，共 {2} 条 ==" -f $passed, $failed, $script:Results.Count) `
               -ForegroundColor $(if ($failed -eq 0) { "Green" } else { "Red" })

    foreach ($r in ($script:Results | Where-Object { -not $_.Ok })) {
        Write-Host ("  失败: {0} {1}" -f $r.Id, $r.Name) -ForegroundColor Red
    }

    if ($failed -gt 0) { exit 1 }
    exit 0
}
finally {
    if ($null -ne $dev) {
        if ($dev.IsOpen) { $dev.Close() }
        $dev.Dispose()
    }
}
