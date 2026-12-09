/* BmsMasterTask.c
 * 功    能：F407 作为 SLMC607 电池管理板（BMS）的 RS485 **主站**，周期读电池数据并上屏。
 *
 * 模块定位：Tasks 层数据源任务。它和 BmsSim（软件仿真源）是同一个 `g_bmsData` 的**两个写者**，
 *           接真板时用本任务替代 BmsSim，上层（Gui / Modbus / MQTT / 历史记录）完全不用改——
 *           这正是项目里「BmsData 契约 + 单写者」设计的用意。
 *
 * 数据流  ：本任务 200ms 发一帧请求 → SLMC607 回 51 字节 → 解析 → 临界区内写 g_bmsData
 *           → GUI 电池页 / 命令 cell / Modbus 寄存器 / MQTT 遥测读同一份快照。
 *           **只有本任务写 g_bmsData**（单写者），读方用 Bms_GetSnapshot 拷走，不加锁。
 *
 * 协议要点（SLMC607，厂家自定义，非标准 Modbus）：
 *   - 串口 115200-8-N-1；请求固定 6 字节 `A8 11 02 01 00 44`（地址 A8、功能码 02=读全部）；
 *   - 应答 51 字节 = 4 字节头 + 46 字节数据 + 1 字节校验；
 *   - 校验是 **8 位累加取反**：整帧（含校验字节）相加等于 0 即通过——比 CRC16 弱，够用；
 *   - 多字节字段 **大端**（高字节在前），与本项目 CAN/MQTT 的约定一致。
 *
 * 术    语：SOC=剩余电量百分比；均衡=把电压高的单体放电拉齐；IDLE 中断=串口空闲中断，
 *           一帧发完线路静默即触发，用它一次取走整帧，比「按字节收+超时判断帧尾」可靠。
 *
 * 调用约束：本任务与 ModbusTask 共用 USART3（RS485 总线），**二者只能二选一**，
 *           由 bsp_RS485.h 的 BMS_SOURCE_RS485 编译开关决定，绝不能同时建两个任务——
 *           同一总线上主从同时发会撞车。任务栈 1280B，帧缓冲放 static 不占栈。
 */
#include "bsp_RS485.h"

#if BMS_SOURCE_RS485

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "usart.h"
#include "bsp_IWDG.h"
#include "BmsData.h"
#include "comm_log.h"        /*485 通道登记：诊断页的链路健康与原始帧都靠它*/

#define BMS_REQ_LEN          6U
#define BMS_RESP_LEN         51U     /* 4 字节头 + 46 字节数据 + 1 字节校验 */
#define BMS_RESP_BUF_SIZE    64U     /* 留一点余量，超过按噪声丢弃 */
#define BMS_FRAME_CELLS      5U      /* FUN=02 帧固定带 5 节（本板 5 串） */

/*读 BMS 数据请求：A8 11 02 01 00 44*/
static const uint8_t s_bmsReq[BMS_REQ_LEN] = {0xA8U, 0x11U, 0x02U, 0x01U, 0x00U, 0x44U};

/*接收帧缓冲放 static，不占任务栈*/
static uint8_t s_bmsFrame[BMS_RESP_BUF_SIZE];

/**
  * 功    能：校验应答帧的 8 位累加和——SLMC607 厂家协议，整帧（含校验字节）相加应为 0。
  *           校验字节就是前面所有字节累加后取反，所以补上它总和归零。
  * 参    数：frame  帧首地址；len  帧长度（含 4 字节头 + 数据 + 1 字节校验）
  * 返 回 值：1=通过，0=失败（调用方丢弃整帧，等下一轮重读）
  * 补    充：这是**累加和不是 CRC**，检错能力弱（两个字节互换仍能通过），但厂家协议如此；
  *           不要拿标准 CRC16 去验，会对不上。
  */
static uint8_t BmsMaster_ChecksumOk(const uint8_t *frame, uint16_t len)
{
    uint8_t sum = 0U;
    uint16_t i;

    for (i = 0U; i < len; i++)
    {
        sum = (uint8_t)(sum + frame[i]);
    }
    return (sum == 0U) ? 1U : 0U;
}

/**
  * 功    能：把一帧解析结果写进 g_bmsData，供 GUI / 命令 / 历史记录读取
  * 参    数：cells      5 节单体电压 mV
  *            packMv     总压 mV
  *            currentMa  电流 mA，正=放电（调用方已由 BMS 的「负=放电」换算过来）
  *            tempC10    温度 ×10℃
  *            tempValid  1=温度可信；0=未接 NTC 之类的异常值，保留上一次的值
  *            soc        SOC 0~100 %
  *            balance    均衡位，bit0 = 第 1 节
  * 返 回 值：无
  * 补    充：FUN=02 帧里没有保护状态和 MOS 状态，所以 protectFlags 固定 0、
  *            mosChg/mosDsg 保持原值不改；保护动作由 BMS 板自己执行
  */
static void BmsMaster_Publish(const uint16_t *cells, uint16_t packMv, int16_t currentMa,
                              int16_t tempC10, uint8_t tempValid,
                              uint8_t soc, uint32_t balance)
{
    uint16_t maxMv = cells[0];
    uint16_t minMv = cells[0];
    uint8_t  i;

    for (i = 1U; i < BMS_FRAME_CELLS; i++)
    {
        if (cells[i] > maxMv) { maxMv = cells[i]; }
        if (cells[i] < minMv) { minMv = cells[i]; }
    }

    taskENTER_CRITICAL();
    g_bmsData.cellCount = BMS_FRAME_CELLS;
    for (i = 0U; i < BMS_FRAME_CELLS; i++)
    {
        g_bmsData.cellMv[i] = cells[i];
    }
    g_bmsData.packMv       = packMv;
    g_bmsData.maxCellMv    = maxMv;
    g_bmsData.minCellMv    = minMv;
    g_bmsData.deltaMv      = (uint16_t)(maxMv - minMv);
    g_bmsData.currentMa    = (int32_t)currentMa;
    if (tempValid != 0U)
    {
        g_bmsData.tempC10[0] = tempC10;
    }
    g_bmsData.soc          = soc;
    g_bmsData.soh          = 100U;
    g_bmsData.protectFlags = 0U;
    g_bmsData.balanceMask  = (uint8_t)(balance & 0x1FU);

    if (currentMa > 50)
    {
        g_bmsData.state = (uint8_t)BMS_ST_DISCHARGE;
    }
    else if (currentMa < -50)
    {
        g_bmsData.state = (uint8_t)BMS_ST_CHARGE;
    }
    else
    {
        g_bmsData.state = (uint8_t)BMS_ST_IDLE;
    }
    taskEXIT_CRITICAL();
}

/**
  * 功    能：按 SLMC607 FUN=02 的 46 字节数据区解析电池状态，打印一行日志，并发布到 g_bmsData。
  *
  * 数据区布局（从 frame[4] 起，全部大端高字节在前）：
  *   [0..9]   5 节单体电压，每节 2 字节，单位 mV
  *   [30..31] 总压 mV
  *   [32..33] 温度，1 位符号 + 15 位数值，单位 0.1℃（0x8000 表示负温）
  *   [38..39] 电流，有符号，单位 0.01A
  *   [40..41] SOC，单位 0.1%
  *   [42..45] 均衡位图，bit0=第 1 节
  *
  * 参    数：frame  完整 51 字节帧；len  帧长度
  * 返 回 值：无（校验不过或长度不对就打日志后返回，不发布脏数据）
  * 补    充：两处**单位换算**是新人最容易写错的：BMS 电流单位 0.01A 要 ×10 变 mA；
  *           BMS「负电流=放电」与本项目 BmsData「正=放电」相反，发布时取反（见下方 -currentMa）。
  */
static void BmsMaster_PrintFrame(const uint8_t *frame, uint16_t len)
{
    const uint8_t *d;
    uint16_t cellMv[BMS_FRAME_CELLS];  // 5 节单体电压，单位 mV，来自帧数据区 [0..9]
    uint16_t packMv;                   // 总压，单位 mV，数据区 [30..31]
    uint16_t tempRaw;                  // 温度原始值，数据区 [32..33]
    int16_t  tempC10;                  // 换算后温度，单位 0.1℃（不是 ℃！打印时要除以 10）
    int16_t  currentRaw;               // 电流原始值，有符号，数据区 [38..39]
    int16_t  currentMa;                // 换算后电流，单位 mA，正=放电（本项目口径）
    uint16_t soc10;                    // SOC 原始值，单位 0.1%，数据区 [40..41]
    uint32_t balance;                  // 均衡位图，bit0=第 1 节，数据区 [42..45]
    uint16_t i;

    if ((len < BMS_RESP_LEN) ||
        (frame[0] != 0xA8U) || (frame[1] != 0x11U) || (frame[2] != 0x02U))
    {
        UART_Printf("[BMS] invalid frame: hdr=%02X %02X fun=%02X len=%u\r\n",
                    frame[0], frame[1], frame[2], (unsigned)len);
        return;
    }

    if (BmsMaster_ChecksumOk(frame, len) == 0U)
    {
        UART_Printf("[BMS] checksum fail\r\n");
        return;
    }

    d = &frame[4];

    for (i = 0U; i < BMS_FRAME_CELLS; i++)
    {
        cellMv[i] = (uint16_t)(((uint16_t)d[i * 2U] << 8) | d[i * 2U + 1U]);  // 大端：高字节在前
    }
    packMv = (uint16_t)(((uint16_t)d[30] << 8) | d[31]);

    tempRaw = (uint16_t)(((uint16_t)d[32] << 8) | d[33]);
    tempC10 = (int16_t)((tempRaw & 0x8000U) ? -(int16_t)(tempRaw & 0x7FFFU) : (int16_t)tempRaw);  // bit15=符号位

    currentRaw = (int16_t)(((uint16_t)d[38] << 8) | d[39]);
    currentMa  = (int16_t)(currentRaw * 10);  // BMS 单位是 0.01A，本项目用 mA，所以 ×10

    soc10   = (uint16_t)(((uint16_t)d[40] << 8) | d[41]);
    balance = ((uint32_t)d[42] << 24) | ((uint32_t)d[43] << 16) |
              ((uint32_t)d[44] << 8)  |  (uint32_t)d[45];  // 4 字节大端拼成位图

    UART_Printf("[BMS] c1=%u c2=%u c3=%u c4=%u c5=%u pack=%u mV\r\n",
                (unsigned)cellMv[0], (unsigned)cellMv[1], (unsigned)cellMv[2],
                (unsigned)cellMv[3], (unsigned)cellMv[4], (unsigned)packMv);

    UART_Printf("[BMS] temp=%s%d.%d C current=%d mA soc=%u.%u%% bal=0x%08X\r\n",
                (tempC10 < 0) ? "-" : "",
                (int)((tempC10 < 0 ? -tempC10 : tempC10) / 10),
                (int)((tempC10 < 0 ? -tempC10 : tempC10) % 10),
                (int)currentMa,
                (unsigned)(soc10 / 10U), (unsigned)(soc10 % 10U),
                (unsigned)balance);

    /*BMS 负电流=放电，本项目模型正=放电，所以取反；温度超出 -40~125℃ 视为未接 NTC*/
    BmsMaster_Publish(cellMv, packMv,
                      (int16_t)(-currentMa),
                      tempC10,
                      (uint8_t)(((tempC10 >= -400) && (tempC10 <= 1250)) ? 1U : 0U),
                      (uint8_t)(soc10 / 10U),
                      balance);
}

/**
  * 功    能：主站任务主体：发请求 -> 等 IDLE -> 取帧 -> 解析打印
  * 参    数：argument  未使用
  * 返 回 值：无
  * 补    充：轮询周期 200ms，打印每 5 次轮询一次（1 秒 1 行）；
  *            每次循环喂 WDT_TASK_MODBUS 心跳，替代 ModbusTask
  */
static void StartBmsMasterTask(void *argument)
{
    uint8_t printDiv = 0U;   /* 0=本次打印；1~4=跳过。200ms 轮询，5 次打印 1 次即 1 秒 1 行 */

    (void)argument;

    RS485_Init();
    RS485_SetNotifyTask(xTaskGetCurrentTaskHandle());
    RS485_EnableIdleIT();

    UART_Printf("[BMS] RS485 master ok (USART3 PB10/PB11, %u-8-N-1)\r\n",
                (unsigned)RS485_BAUDRATE);

    for (;;)
    {
        uint16_t cnt;
        uint16_t i;
        uint8_t  printNow = (printDiv == 0U) ? 1U : 0U;

        RS485_Send(s_bmsReq, BMS_REQ_LEN);
        CommLog_PushHex(1U, s_bmsReq, BMS_REQ_LEN);   /*发方向入环：诊断页 485 tab 有帧可看*/

        if (xTaskNotifyWait(0U, 0U, NULL, pdMS_TO_TICKS(150U)) == pdTRUE)
        {
            cnt = RS485_RxCount();
            if ((cnt >= BMS_RESP_LEN) && (cnt <= BMS_RESP_BUF_SIZE))
            {
                for (i = 0U; i < cnt; i++)
                {
                    (void)RS485_ReadByte(&s_bmsFrame[i]);
                }
                /*收方向入环：CommLog_RxSeq 靠它统计"有没有回包"，拔线时诊断页
                 *会看到 rx 0/s + idle 递增，而不是像只看总流量那样一直是 1/s*/
                CommLog_PushHex(0U, s_bmsFrame, cnt);
                if (printNow != 0U)
                {
                    BmsMaster_PrintFrame(s_bmsFrame, cnt);
                }
            }
            else
            {
                if (printNow != 0U)
                {
                    UART_Printf("[BMS] rx len=%u, drop\r\n", (unsigned)cnt);
                }
                RS485_RxFlush();
            }
        }
        else
        {
            if (printNow != 0U)
            {
                UART_Printf("[BMS] timeout\r\n");
            }
            RS485_RxFlush();
        }

        printDiv = (uint8_t)((printDiv + 1U) % 5U);
        Watchdog_Heartbeat(WDT_TASK_MODBUS);
        osDelay(pdMS_TO_TICKS(200U));
    }
}

/**
  * 功    能：创建 BMS RS485 主站任务
  * 参    数：无
  * 返 回 值：无
  */
void BmsMasterTask_Create(void)
{
    const osThreadAttr_t attr = {
        .name = "BmsMasterTask",
        .stack_size = 1280U,          /* 字节；帧缓冲 static，栈只用局部变量 */
        .priority = (osPriority_t)osPriorityNormal,
    };
    (void)osThreadNew(StartBmsMasterTask, NULL, &attr);
}

#endif /* BMS_SOURCE_RS485 */
