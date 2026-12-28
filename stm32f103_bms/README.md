# SLMC607 5S BMS 固件（STM32F103 + BQ76920）

基于 STM32F103C8T6 + BQ76920 的 5 串锂电池管理板固件，裸机运行，不依赖 RTOS。
实现 BQ76920 唤醒与配置、单体电压/总压/温度/电流采集、SOC 估算、被动均衡、充放电状态机与 MOS 控制，
并通过 RS485 以 SLMC607 厂家自定义协议（115200-8-N-1）与 F407 主控屏交互。

> 说明：本工程是按我们自己的分层、命名和注释风格重写的自研实现；SLMC607 厂家协议与硬件定义仅作参考，
> 厂商源码不随本仓库分发。
> 配套主控屏工程：[STM32F407--SmartTerminal](https://github.com/zym12345-u/STM32F407--SmartTerminal)。

## 一、功能清单

- 上电自动唤醒处于 SHIP 模式的 BQ76920（PB3 拉高 1s）
- 读取 ADC 增益/偏置，计算并写入 OVTrip/UVTrip 保护阈值，配置回读校验失败自动重试
- 200ms 周期采集：5 串单体电压、总压、3 路温度（本板只用 TS1）、电流
- SOC：上电/静置 OCV 查表 + 充放电安时积分 + 温度容量修正
- 被动均衡：静置且压差/最低压达标时选最高电压的若干串，写 BQ 内部均衡位，约 180s 一轮
- 状态机：充电/放电/待机/休眠（逻辑态），初始化完成后延时 1s 清 OVRD_ALERT 并打开充/放电 MOS
- RS485 从机协议：FUN=01/02/03 查询与 FUN=04 控制（MOS 开关、清告警、船运模式）
- 船运模式：按 BQ 手册序列写 SHUT_B/SHUT_A 后拉低 PB5 切断整板供电

## 二、硬件平台与引脚

| 项目 | 参数 |
|---|---|
| MCU | STM32F103C8T6（64KB Flash / 20KB RAM，72MHz） |
| AFE | BQ76920，5S，7 位 I2C 地址 `0x08` |
| 采样电阻 | 5mΩ（配置值 `shuntSpec=5000`） |
| 串数/容量 | 5S / 默认 2.0Ah（`capaRate=200`） |
| 调试/烧录 | SWD（ST-Link v2.1 + pyocd），USART1 预留未启用 |

| 引脚 | 方向 | 用途 |
|---|---|---|
| PB6 | 开漏输出 | 软件 I2C SCL（BQ76920） |
| PB7 | 开漏输出/输入 | 软件 I2C SDA（BQ76920，需外部上拉） |
| PB3 | 推挽输出 | BQ_Wake，高电平拉高 TS1 唤醒 BQ |
| PB5 | 推挽输出 | SYS_Power，高=保持整板供电，低=断电（船运模式） |
| PB8 | 浮空输入 | BQ ALERT 输入（当前仅配置，未参与逻辑） |
| PB14 | 推挽输出 | 运行 LED，低电平点亮，500ms 翻转心跳 |
| PB15 | 推挽输出 | RS485 方向，高=发送，低=接收 |
| PA2 | 复用推挽 | USART2_TX（接 RS485 收发器） |
| PA3 | 浮空输入 | USART2_RX |

> 注意：旧版 SLMC607 板 RS485 **无隔离**，与主控板连接时必须确认共地/电平安全，避免浮地共模损坏收发器；
> 后续新板优先选隔离 485。实验时请使用带保护的小容量电池组。

## 三、目录结构

```text
.
├─ Source/
│  ├─ App/                     应用与业务层
│  │  ├─ main.c                入口：上电初始化 + 100/200/500ms 周期调度
│  │  ├─ BmsConfig.[ch]        默认参数、限幅、BQ 通道映射
│  │  ├─ BmsData.[ch]          运行时数据 g_bmsData（单写者：主循环顺序写）
│  │  ├─ Bq76920.[ch]          BQ76920 驱动：CRC8 块读写、唤醒、配置、MOS/均衡/船运
│  │  ├─ BmsSample.[ch]        测量块解码：电压/总压/温度表/电流/极值
│  │  ├─ BmsSoc.[ch]           SOC：OCV 表 + 安时积分 + 温度容量修正
│  │  ├─ BmsBalance.[ch]       被动均衡状态机
│  │  ├─ BmsState.[ch]         模式状态机、MOS 使能、船运断电
│  │  └─ BmsProto.[ch]         RS485 帧解析与组帧（FUN 01~04）
│  └─ Bsp/                     板级驱动层
│     ├─ bsp_delay.[ch]        SysTick 忙等延时（us/ms）
│     ├─ bsp_gpio.[ch]         板级引脚初始化与操作
│     ├─ bsp_i2c.[ch]          软件 I2C 字节原语（PB6/PB7）
│     ├─ bsp_tick.[ch]         TIM1 1ms 节拍，Tick_Ms()
│     └─ bsp_usart2.[ch]       USART2 驱动：256B 环形接收缓冲 + 阻塞发送
├─ User/                       Keil 工程、启动文件、StdPeriph 配置
├─ Libraries/                  CMSIS + STM32F10x 标准外设库
└─ Tools/monitor_powercycle.ps1 拔插上电自动判定脚本
```

分层依赖方向：`main` → `Bms*` 业务模块 → `Bq76920` / `Bsp/*`；`Bq76920` 只依赖 `bsp_i2c/gpio/delay`，
不反向依赖 `BmsData`；`BmsConfig`、`BmsData` 是只读配置/运行时数据中心。

## 四、启动与调度

上电流程（`main.c`）：

1. NVIC 分组 2 → `Gpio_Init()`（释放 JTAG 引脚、PB5 拉高保持供电、引脚置安全电平）
2. `Delay_Init()` → `I2CBus_Init()` → `Usart2_Init(115200)` → `Tick_Init()`（TIM1 1ms）
3. `BmsConfig_InitDefaults()` → `BmsData_Init()` → `BmsSoc_Init()` → `BmsBalance_Init()` → `BmsState_Init()`
4. `Bq76920_Wake()`：PB3 拉高 1s 再释放（把 BQ 从 SHIP 唤醒）
5. `Bq76920_Init(&g_bmsConfig)`：初始化成功置 `g_bmsData.initReady=1`；失败由 500ms 任务自动重试
6. 进入主循环

主循环周期任务：

| 周期 | 动作 | 说明 |
|---|---|---|
| 持续 | `BmsProto_Poll()` | 消费 USART2 环形缓冲，收齐一帧立即应答 |
| 100ms | `BmsState_Task100ms()` | 初始化成功并等 1s 后：清 `OVRD_ALERT` → 开 DSG → 开 CHG，失败下一拍重试 |
| 200ms | `BmsSample_Update()` → `BmsState_Task200ms()` → `BmsBalance_Task()` → `BmsSoc_Task()` | 采样、模式判断、均衡、SOC |
| 500ms | 翻转 LED；`Bq76920_ReadConfig()`；未就绪则重试 `Bq76920_Init()` | 配置缓存供 FUN=03 返回 |

初始化耗时约 1s（BQ 唤醒），期间 485 不响应；之后每 500ms 回读一次 BQ 配置寄存器。

## 五、BQ76920 驱动要点

- **软件 I2C**：开漏输出 + 外部上拉，半周期 2µs，字节间额外 5µs 间隔；读 IDR 获取引脚电平。
- **CRC8**：poly `0x07`、MSB 优先、初值 0。块写首字节 CRC 覆盖 `写地址+寄存器+首数据`，
  后续每字节 CRC 只覆盖该字节；块读首字节 CRC 覆盖 `读地址+首数据`，后续只覆盖该数据字节。
- **失败处理**：任何读写失败都会发 STOP 释放总线；读块即使中途 CRC 错也把剩余字节收完再 STOP，
  避免从机仍在输出时主机发 STOP 把 SDA 卡死。
- **初始化**：读 `ADCGAIN1/2`、`ADCOFFSET` → 算 `gain = 365 + ((GAIN1&0x0C)<<1) + ((GAIN2&0xE0)>>5)`；
  按 `(阈值mV - 有符号偏移)*1000/gain` 计算 OVTrip/UVTrip；写 8 字节配置并回读比对，最多重试 5 次。
- **默认寄存器值**（5S 板实测，地址 0x00~0x0B）：

| 寄存器 | 值 | 含义 |
|---|---|---|
| SYS_STAT | `0x80` | CC_READY |
| SYS_CTRL1 | `0x18` | TEMP_SEL + ADC_EN |
| SYS_CTRL2 | `0x40`（初始化后）→ `0x43`（开 MOS 后） | CC_EN；CHG_ON + DSG_ON |
| PROTECT1 | `0x9F` | RSNS=1，SCD 延时档 3、阈值档 7 |
| PROTECT2 | `0x7F` | OCD 延时档 7、阈值档 15 |
| PROTECT3 | `0xF0` | UV/OV 延时档 3 |
| OV_TRIP / UV_TRIP | `0xAE` / `0x96` | 4.2V / 2.5V 换算结果（gain=378，offset=43） |
| CC_CFG | `0x19` | 库仑计配置 |

默认配置参数（`BmsConfig.c`）：5S、2.0Ah、5mΩ、OV 4200mV、UV 2500mV、均衡最低 3000mV/压差 100mV/最多 3 串/900 拍（约 180s）。

## 六、数据换算

- **单体电压**：`cell_mV = raw * gain / 1000 ± offset`（offset 按有符号处理），
  通道按 `BmsConfig_GetCellMap()` 映射（5S=`0x001F`，4S=`0x0017`，3S=`0x0013`）。
- **总压**：`pack_mV = raw * 1532 / 1000`。
- **电流**：`0.01A` 单位，负=放电、正=充电；原始值 bit15 为符号，
  `|I| = mag * 844 / shuntSpec`（5mΩ 对应 5000）。
- **温度**：`TS1_mV = raw * 382 / 1000`，按 `-20℃~100℃`、步进 4℃ 的 NTC 表分段线性插值；
  保留厂家 `*90/100` 标定系数。正温度段与厂家固件逐字节一致。
- **SOC**：100 点 OCV 表（`4194mV→100%` … `3292mV→1%`）线性插值；
  充电到 `OV-2mV` 强制 100%，非充电放到 `UV+2mV` 强制 0%；
  静置 20min 重新 OCV 校正；其余时间按 200ms 周期累加/扣减 `|currentCs|`（2.0Ah = 3,600,000 单位）。
- **状态阈值**：`currentCs ≥ +20` 充电、`≤ -20` 放电（0.01A 单位，即 ±0.2A），静置 2h 进逻辑休眠。

## 七、RS485 协议（SLMC607 厂家自定义）

物理层：115200-8-N-1，半双工，BMS 为从机（F407 主控发请求）。

```text
帧：A8  11  FUN  LEN  DATA...  CRC
CRC = (0x100 - sum(前面所有字节)) & 0xFF，整帧（含 CRC）累加应为 0
多字节字段大端（高字节在前）
```

| FUN | 请求示例 | 响应数据长 | 说明 |
|---|---|---|---|
| 01 | `A8 11 01 01 00 45` | 3B | 增益 2B + 偏移 1B |
| 02 | `A8 11 02 01 00 44` | 46B（整帧 51B） | 读全部数据 |
| 03 | `A8 11 03 01 00 43` | 12B | 读 0x00~0x0B BQ 寄存器缓存 |
| 04 | `A8 11 04 01 xx crc` | 无应答 | 控制子命令 |

### FUN=02 数据区（46 字节，从帧下标 4 开始）

| 数据偏移 | 长度 | 内容 | 说明 |
|---|---|---|---|
| 0..29 | 30 | 15 路单体电压 | mV 大端，5S 只用 0..9 |
| 30..31 | 2 | 总压 | mV 大端 |
| 32..33 | 2 | TS1 温度 | 0.1℃，bit15=符号，低 15 位=幅值 |
| 34..35 | 2 | TS2 温度 | BQ76920 无此路，忽略 |
| 36..37 | 2 | TS3 温度 | BQ76920 无此路，忽略 |
| 38..39 | 2 | 电流 | int16，0.01A，负=放电 |
| 40..41 | 2 | SOC | 0~1000 = 0.0~100.0% |
| 42..45 | 4 | 均衡位图 | 大端，bit0=第 1 串 |

FUN=04 子命令：`01` 放电 MOS 开、`02` 放电 MOS 关、`03` 充电 MOS 开、`04` 充电 MOS 关、
`05` 清告警（写 `SYS_STAT` bit0~4）、`06` 进入船运（写 SHUT 序列后拉低 PB5 断电）。

已实测样例：

- FUN=01：`A8 11 01 03 01 7A 2B 9D` → 增益 `0x017A=378`、偏移 `0x2B=43`
- FUN=03：`A8 11 03 0C 80 00 00 00 18 43 9F 7F F0 AE 96 19 F2`
- FUN=02：`A8 11 02 2E` + 46 字节数据 + 1 字节 CRC，共 51 字节，整帧累加和为 0

## 八、构建、烧录与调试

- 编译（Keil MDK5，AC5）：
  `D:\KeilMDK5\UV4\UV4.exe -b User\SLMC607.uvproj -o build.log -j0`
  当前尺寸：`Code=14238 RO=598 RW=100 ZI=2036`，0 Error / 0 Warning。
- 烧录/复位：`pyocd flash -t stm32f103c8 OBJ\SLMC607.hex`；
  `pyocd commander -t stm32f103c8 -c "reset"`。
- 串口调试：COM6 115200-8-N-1，`DTR=false`；发十六进制请求帧读回应答。
- 上电判定：`Tools/monitor_powercycle.ps1` 反复发 FUN=03，按健康寄存器值判定 PASS/FAIL。
- 调试注意：ST-Link 的 3V3 会给 MCU 供电，插着 ST-Link 时拔 J1 不会让 MCU 掉电；
  验证“BQ 在 SHIP 下冷启动”可拔插 J1 后再执行 `pyocd reset`，由固件重新唤醒 BQ 并初始化。

## 九、已修正的厂家问题与已知局限

**相对厂家 V1.6 的有意差异**

1. 负温度编码：厂家 `TemChange()` 负数分支编码有误（-20℃ 会输出 `0xE71A`，被 F407 判为约 -2639℃ 无效而丢弃）；
   本工程按协议输出符号-幅值。当前测试板未接 TS1 NTC，冷端钳位输出 `0x80B4`（bit15 符号位 + 幅值 `0xB4`，即 -18.0℃）。
   接上 10K NTC 后正温度段与厂家换算逐字节一致。
2. 修正厂家 SOC 的负温度容量分段漏段、OCV 查表超过 100%、休眠退出条件恒假、配置写校验失败无法恢复的问题。
3. I2C 失败路径释放总线；485 请求增加地址/长度校验与 50ms 半帧超时。

**已知局限 / 未做项**

- 参数仅存 RAM，掉电恢复默认值（厂家原版也未启用 Flash 参数持久化）。
- 保护切断主要依赖 BQ76920 内部硬件保护，软件不做二级保护切断。
- 未启用独立看门狗（IWDG）；CPU 休眠仅做逻辑状态，不进入低功耗模式。
- 仅调试场景下 MCU 被 ST-Link 单独供电、而 BQ 掉电时，固件不会自动重新唤醒 BQ（真实电池供电时整板同时掉电，不存在该场景）。
- 均衡与保护动作的长期带载验证待完成；当前只做了静态采样、协议、MOS 控制与冷启动验证。

## 十、与 F407 主控屏的对接

F407 工程的 `Core/App/Tasks/BmsMasterTask.c` 周期发 `A8 11 02 01 00 44`，由 `BmsProto.c` 解析 51 字节应答；
F407 内部约定电流正=放电，因此收到本板的“负=放电”后会取反；温度按 `-40~125℃` 判有效。
编译开关 `BMS_SOURCE_RS485` 在 `stm32f407_hmi/Core/App/Bsp/RS485/bsp_RS485.h`，默认 `1`（BMS 真板主站模式）。
