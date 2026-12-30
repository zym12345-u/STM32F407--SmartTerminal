/* BmsProto.c
 * SLMC607（厂家自定义，非标准 Modbus）RS485 协议：校验、字段解码、单位换算、写 g_bmsData。
 *
 * 模块定位：Bms 业务域的"协议解析"部分。传输编排（发请求、等 IDLE、取字节）在
 *           Tasks/BmsMasterTask.c；本文件只认字节流，不碰 UART 收发。
 *
 * 协议要点（115200-8-N-1）：
 *   - 请求固定 6 字节 `A8 11 02 01 00 44`（地址 A8、功能码 02=读全部）；
 *   - 应答 51 字节 = 4 字节头 + 46 字节数据 + 1 字节校验；
 *   - 校验是 **8 位累加取反**：整帧（含校验字节）相加等于 0 即通过——比 CRC16 弱，够用；
 *   - 多字节字段 **大端**（高字节在前），与本项目 CAN/MQTT 的约定一致。
 *
 * 数据区布局（从 frame[4] 起，全部大端高字节在前）：
 *   [0..9]   5 节单体电压，每节 2 字节，单位 mV
 *   [30..31] 总压 mV
 *   [32..33] 温度，bit15=符号位，其余 15 位是数值，单位 0.1℃
 *   [38..39] 电流，有符号，单位 0.01A（BMS 口径：负=放电）
 *   [40..41] SOC，单位 0.1%
 *   [42..45] 均衡位图，bit0=第 1 节
 *
 * 单写者：本文件是 g_bmsData 的写方之一（另一个是 BmsSim，由 BMS_SOURCE_RS485 二选一），
 *         写操作在 taskENTER_CRITICAL 内完成；读者一律用 Bms_GetSnapshot 拷快照。
 * 上下文：只在任务上下文调用，禁止在 ISR 里调。
 */

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "AlarmMgr.h"      /* P1-3 软件联锁：真板模式的状态机故障源 */
#include "BmsData.h"
#include "BmsProto.h"
#include "BmsState.h"
#include "Filter.h"        /* P1-7 真板温度同样过 3 点中值 + 一阶低通 */
#include "usart.h"

#define BMS_FRAME_CELLS      5U      /* FUN=02 帧固定带 5 节（本板 5 串） */

/*读 BMS 数据请求：A8 11 02 01 00 44（地址 A8、功能码 02=读全部、参数 01/00、校验 44）*/
const uint8_t g_bmsReqFrame[BMS_PROTO_REQ_LEN] = {0xA8U, 0x11U, 0x02U, 0x01U, 0x00U, 0x44U};

/*读 BQ 寄存器块请求：A8 11 03 01 00 43（功能码 03，校验 = -(A8+11+03+01+00) & 0xFF）*/
const uint8_t g_bmsRegsReqFrame[BMS_PROTO_REQ_LEN] = {0xA8U, 0x11U, 0x03U, 0x01U, 0x00U, 0x43U};

/* 真板温度滤波状态：零初始化 primed=0，首个有效帧自动装载（不经过假阶跃） */
static MedianIir_t s_tempFilter;

/**
  * 功    能：校验应答帧的 8 位累加和——SLMC607 厂家协议，整帧（含校验字节）相加应为 0。
  *           校验字节就是前面所有字节累加后取反，所以补上它总和归零。
  * 参    数：frame  帧首地址；len  帧长度（含 4 字节头 + 数据 + 1 字节校验）
  * 返 回 值：1=通过，0=失败（调用方丢弃整帧，等下一轮重读）
  * 补    充：这是**累加和不是 CRC**，检错能力弱（两个字节互换仍能通过），但厂家协议如此；
  *           不要拿标准 CRC16 去验，会对不上。
  */
static uint8_t BmsProto_ChecksumOk(const uint8_t *frame, uint16_t len)
{
    uint8_t  sum = 0U;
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
  *            tempValid  1=温度可信；0=未接 NTC 之类的异常值，发布哨兵 -450 并置无效
  *            soc        SOC 0~100 %
  *            balance    均衡位，bit0 = 第 1 节
  * 返 回 值：无
  * 补    充：FUN=02 帧里没有保护状态和 MOS 状态，所以 protectFlags 固定 0、
  *            mosChg/mosDsg 保持原值不改；保护动作由 BMS 板自己执行。
  *            临界区内只做拷贝与比较，不做打印/换算。
  */
static void BmsProto_Publish(const uint16_t *cells, uint16_t packMv, int16_t currentMa,
                             int16_t tempC10, uint8_t tempValid,
                             uint8_t soc, uint32_t balance)
{
    uint16_t maxMv = cells[0];
    uint16_t minMv = cells[0];
    int16_t  tempFiltered = 0;
    uint8_t  i;
    uint8_t  st;
    AlarmSnapshot_t alm;

    /* 温度有效才进滤波器；无效帧保留上一次滤波值（与原来的"保留旧值"语义一致） */
    if (tempValid != 0U)
    {
        tempFiltered = (int16_t)Filter_Update(&s_tempFilter, (int32_t)tempC10);
    }

    for (i = 1U; i < BMS_FRAME_CELLS; i++)
    {
        if (cells[i] > maxMv)
        {
            maxMv = cells[i];
        }
        if (cells[i] < minMv)
        {
            minMv = cells[i];
        }
    }

    /* 状态机（P1-2）：协议帧没有 protectFlags/MOS，故障源取软件联锁（AlarmMgr）；
     * 与 BmsSim 共用同一状态机，真板/仿真状态语义一致 */
    Alarm_GetSnapshot(&alm);
    st = BmsState_Eval((uint8_t)((alm.interlockMask != ALM_INHIBIT_NONE) ? 1U : 0U),
                       (int32_t)currentMa,
                       (uint32_t)osKernelGetTickCount());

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
    g_bmsData.tempC10[1]   = -450;      /* 真协议只带 TS1，第二路填无效哨兵避免被当 0℃ 有效值 */
    if (tempValid != 0U)
    {
        g_bmsData.tempC10[0] = tempFiltered;
        g_bmsData.tempValid  = 1U;
    }
    else
    {
        g_bmsData.tempC10[0] = -450;    /* 显式清掉旧温度，避免低温告警残留 */
        g_bmsData.tempValid  = 0U;
    }
    g_bmsData.soc          = soc;
    g_bmsData.soh          = 100U;
    g_bmsData.protectFlags = 0U;
    g_bmsData.balanceMask  = (uint8_t)(balance & 0x1FU);
    g_bmsData.state        = st;
    g_bmsData.updateSeq++;      /* 供报警管理判断"数据还在更新" */
    taskEXIT_CRITICAL();
}

/**
  * 功    能：按 SLMC607 协议组装 FUN=04 控制请求帧
  * 参    数：cmd    控制子命令（BMS_CTRL_*）
  *            frame  输出缓冲，至少 BMS_PROTO_REQ_LEN 字节
  * 返 回 值：无
  * 补    充：布局与读请求一致：SOF A8 | ID 11 | FUN 04 | LEN 01 | DATA cmd | 校验(累加取反)
  */
void BmsProto_BuildCtrlFrame(uint8_t cmd, uint8_t *frame)
{
    uint8_t sum;

    if (frame == NULL)
    {
        return;
    }
    frame[0] = 0xA8U;
    frame[1] = 0x11U;
    frame[2] = 0x04U;
    frame[3] = 0x01U;
    frame[4] = cmd;
    sum = (uint8_t)(frame[0] + frame[1] + frame[2] + frame[3] + frame[4]);
    frame[5] = (uint8_t)(0U - sum);
}

/**
  * 功    能：处理一帧 FUN=03 寄存器块应答：校验后把 MOS 状态写回 g_bmsData
  * 参    数：frame  完整帧首地址；len  帧长度；verbose  1=打印寄存器摘要
  * 返 回 值：1=已更新；0=长度/帧头/长度字节/校验不通过
  * 补    充：12 字节块对应 BQ76920 寄存器 0x00~0x0B：
  *           [0]=SYS_STAT、[1..3]=CELLBAL1~3、[4]=SYS_CTRL1、[5]=SYS_CTRL2；
  *           SYS_CTRL2 的 bit0=CHG_ON、bit1=DSG_ON，用来确认 FUN=04 控制是否生效
  */
uint8_t Bms_OnRegsFrame(const uint8_t *frame, uint16_t len, uint8_t verbose)
{
    const uint8_t *r;
    uint8_t ctrl2;

    if ((frame == NULL) || (len < BMS_PROTO_REGS_RESP_LEN))
    {
        if (verbose != 0U)
        {
            UART_Printf("[BMS] regs short len=%u\r\n", (unsigned)len);
        }
        return 0U;
    }
    if ((frame[0] != 0xA8U) || (frame[1] != 0x11U) || (frame[2] != 0x03U) || (frame[3] != 0x0CU))
    {
        if (verbose != 0U)
        {
            UART_Printf("[BMS] regs invalid hdr=%02X %02X fun=%02X len=%u\r\n",
                        frame[0], frame[1], frame[2], (unsigned)frame[3]);
        }
        return 0U;
    }
    if (BmsProto_ChecksumOk(frame, len) == 0U)
    {
        if (verbose != 0U)
        {
            UART_Printf("[BMS] regs checksum fail\r\n");
        }
        return 0U;
    }

    r = &frame[4];
    ctrl2 = r[5];
    taskENTER_CRITICAL();
    g_bmsData.mosChg = ((ctrl2 & 0x01U) != 0U) ? 1U : 0U;
    g_bmsData.mosDsg = ((ctrl2 & 0x02U) != 0U) ? 1U : 0U;
    taskEXIT_CRITICAL();

    if (verbose != 0U)
    {
        UART_Printf("[BMS] regs stat=0x%02X ctrl2=0x%02X chg=%u dsg=%u bal=%02X%02X%02X\r\n",
                    (unsigned)r[0], (unsigned)ctrl2,
                    (unsigned)g_bmsData.mosChg, (unsigned)g_bmsData.mosDsg,
                    (unsigned)r[1], (unsigned)r[2], (unsigned)r[3]);
    }
    return 1U;
}

/**
  * 功    能：处理一帧应答：长度/帧头/校验 → 解码 → 打印（可选）→ 发布
  * 参    数：见 BmsProto.h
  * 返 回 值：1=已发布；0=被拒（数据未改动）
  * 补    充：两处**单位换算**是新人最容易写错的：BMS 电流单位 0.01A 要 ×10 变 mA；
  *           BMS「负电流=放电」与本项目 BmsData「正=放电」相反，发布时取反（见 -currentMa）。
  */
uint8_t Bms_OnFrame(const uint8_t *frame, uint16_t len, uint8_t verbose)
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

    if ((frame == NULL) || (len < BMS_PROTO_RESP_LEN))
    {
        if (verbose != 0U)
        {
            UART_Printf("[BMS] short frame len=%u\r\n", (unsigned)len);
        }
        return 0U;
    }

    if ((frame[0] != 0xA8U) || (frame[1] != 0x11U) || (frame[2] != 0x02U))
    {
        if (verbose != 0U)
        {
            UART_Printf("[BMS] invalid frame: hdr=%02X %02X fun=%02X len=%u\r\n",
                        frame[0], frame[1], frame[2], (unsigned)len);
        }
        return 0U;
    }

    if (BmsProto_ChecksumOk(frame, len) == 0U)
    {
        if (verbose != 0U)
        {
            UART_Printf("[BMS] checksum fail\r\n");
        }
        return 0U;
    }

    d = &frame[4];

    for (i = 0U; i < BMS_FRAME_CELLS; i++)
    {
        cellMv[i] = (uint16_t)(((uint16_t)d[i * 2U] << 8) | d[i * 2U + 1U]);  // 大端：高字节在前
    }
    packMv = (uint16_t)(((uint16_t)d[30] << 8) | d[31]);
    if (packMv == 0U)
    {
        /* BMS 刚上电/复位后首帧尚未采样完成，全 0 帧直接丢弃，保留上一拍有效数据 */
        if (verbose != 0U)
        {
            UART_Printf("[BMS] pack=0, drop\r\n");
        }
        return 0U;
    }

    tempRaw = (uint16_t)(((uint16_t)d[32] << 8) | d[33]);
    tempC10 = (int16_t)((tempRaw & 0x8000U) ? -(int16_t)(tempRaw & 0x7FFFU) : (int16_t)tempRaw);  // bit15=符号位

    currentRaw = (int16_t)(((uint16_t)d[38] << 8) | d[39]);
    currentMa  = (int16_t)(currentRaw * 10);  // BMS 单位是 0.01A，本项目用 mA，所以 ×10

    soc10   = (uint16_t)(((uint16_t)d[40] << 8) | d[41]);
    balance = ((uint32_t)d[42] << 24) | ((uint32_t)d[43] << 16) |
              ((uint32_t)d[44] << 8)  |  (uint32_t)d[45];  // 4 字节大端拼成位图

    /*打印只在 verbose=1 时做（任务侧 1/5 抽稀，1 秒 1 行）；数据发布不受它影响*/
    if (verbose != 0U)
    {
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
    }

    /*BMS 负电流=放电，本项目模型正=放电，所以取反；温度超出 -40~125℃ 视为未接 NTC*/
    BmsProto_Publish(cellMv, packMv,
                     (int16_t)(-currentMa),
                     tempC10,
                     (uint8_t)(((tempC10 >= -400) && (tempC10 <= 1250)) ? 1U : 0U),
                     (uint8_t)(soc10 / 10U),
                     balance);
    return 1U;
}
