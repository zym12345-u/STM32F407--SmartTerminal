/* BmsProto.c
 * SLMC607 RS485 协议解析与应答实现。
 * 上下文：仅主循环调用（BmsProto_Poll 消费 Usart2 环形缓冲；响应通过 Usart2_Send 阻塞发送）。
 * 注意：
 *   - 校验是 8 位累加取反，不是 CRC8/CRC16，整帧（含校验字节）相加为 0；
 *   - 多字节字段全部大端（高字节在前）；
 *   - 温度字段 bit15 是符号位、低 15 位是幅值，不是标准补码；
 *   - 电流有符号 0.01A，负=放电（F407 侧负责取反成自己的口径）。
 */
#include "BmsProto.h"

#include <stddef.h>

#include "BmsData.h"
#include "BmsState.h"
#include "Bq76920.h"
#include "bsp_tick.h"
#include "bsp_usart2.h"

#define BMS_PROTO_SOF               0xA8U
#define BMS_PROTO_ID                0x11U
#define BMS_PROTO_FUN_GAIN          0x01U
#define BMS_PROTO_FUN_FULL          0x02U
#define BMS_PROTO_FUN_REGS          0x03U
#define BMS_PROTO_FUN_CTRL          0x04U

#define BMS_PROTO_REQ_MAX_LEN       32U     /* 请求数据区上限，正常只有 1 字节 */
#define BMS_PROTO_FRAME_HDR_LEN     4U      /* SOF+ID+FUN+LEN */
#define BMS_PROTO_FULL_DATA_LEN     46U
#define BMS_PROTO_GAIN_DATA_LEN     3U
#define BMS_PROTO_REGS_DATA_LEN     12U
#define BMS_PROTO_FULL_CELLS        15U     /* FUN=02 固定带 15 个单体槽位 */
#define BMS_PROTO_RX_TIMEOUT_MS     50UL    /* 半帧超时丢弃 */

/* FUN=04 子命令 */
#define BMS_CMD_DSG_ON              0x01U
#define BMS_CMD_DSG_OFF             0x02U
#define BMS_CMD_CHG_ON              0x03U
#define BMS_CMD_CHG_OFF             0x04U
#define BMS_CMD_CLEAR_ALERT         0x05U
#define BMS_CMD_ENTER_SHIP          0x06U

typedef enum ProtoRxState {
    RX_WAIT_SOF = 0,        /* 等 0xA8 */
    RX_ID,                  /* 收地址 */
    RX_FUN,                 /* 收功能码 */
    RX_LEN,                 /* 收数据长度 */
    RX_DATA,                /* 收数据区 */
    RX_CRC                  /* 收校验字节 */
} ProtoRxState_t;

static uint8_t  s_frame[BMS_PROTO_FRAME_HDR_LEN + BMS_PROTO_REQ_MAX_LEN + 1U];
static uint8_t  s_index = 0U;
static uint8_t  s_dataLen = 0U;
static ProtoRxState_t s_rxState = RX_WAIT_SOF;
static uint32_t s_lastByteMs = 0UL;

/* 有符号温度(0.1℃) -> 协议格式：bit15=符号，低 15 位=幅值 */
static uint16_t BmsProto_EncodeTemp(int16_t tempC10)
{
    if (tempC10 < 0)
    {
        return (uint16_t)(0x8000U | (uint16_t)(-tempC10));
    }
    return (uint16_t)tempC10;
}

/* 组一帧发送：A8 11 FUN LEN DATA... CRC */
static void BmsProto_SendFrame(uint8_t fun, const uint8_t *data, uint8_t len)
{
    uint8_t frame[BMS_PROTO_FRAME_HDR_LEN + BMS_PROTO_FULL_DATA_LEN + 1U];
    uint8_t sum;
    uint8_t i;

    if ((len > BMS_PROTO_FULL_DATA_LEN) || ((data == NULL) && (len > 0U)))
    {
        return;
    }

    frame[0] = BMS_PROTO_SOF;
    frame[1] = BMS_PROTO_ID;
    frame[2] = fun;
    frame[3] = len;
    sum = (uint8_t)(frame[0] + frame[1] + frame[2] + frame[3]);
    for (i = 0U; i < len; i++)
    {
        frame[BMS_PROTO_FRAME_HDR_LEN + i] = data[i];
        sum = (uint8_t)(sum + data[i]);
    }
    frame[BMS_PROTO_FRAME_HDR_LEN + len] = (uint8_t)(0U - sum);
    Usart2_Send(frame, (uint16_t)(BMS_PROTO_FRAME_HDR_LEN + len + 1U));
}

/* FUN=01：3 字节 增益高/低 + 偏移原始字节 */
static void BmsProto_SendGain(void)
{
    uint8_t data[BMS_PROTO_GAIN_DATA_LEN];
    uint16_t gain;
    int8_t offset;

    gain = Bq76920_GetGainUv();
    offset = Bq76920_GetOffset();
    data[0] = (uint8_t)(gain >> 8);
    data[1] = (uint8_t)(gain & 0xFFU);
    data[2] = (uint8_t)offset;
    BmsProto_SendFrame(BMS_PROTO_FUN_GAIN, data, BMS_PROTO_GAIN_DATA_LEN);
}

/* FUN=02：46 字节数据区 */
static void BmsProto_SendFull(void)
{
    uint8_t data[BMS_PROTO_FULL_DATA_LEN];
    uint8_t i;
    uint16_t tempEnc;
    uint16_t currBits;

    /* [0..29] 15 路单体 mV，大端 */
    for (i = 0U; i < BMS_PROTO_FULL_CELLS; i++)
    {
        data[i * 2U] = (uint8_t)(g_bmsData.cellMv[i] >> 8);
        data[i * 2U + 1U] = (uint8_t)(g_bmsData.cellMv[i] & 0xFFU);
    }
    /* [30..31] 总压 mV */
    data[30] = (uint8_t)(g_bmsData.packMv >> 8);
    data[31] = (uint8_t)(g_bmsData.packMv & 0xFFU);
    /* [32..37] TS1~TS3，0.1℃，bit15 符号位+幅值 */
    for (i = 0U; i < BMS_TEMP_MAX; i++)
    {
        tempEnc = BmsProto_EncodeTemp(g_bmsData.tempC10[i]);
        data[32U + (i * 2U)] = (uint8_t)(tempEnc >> 8);
        data[33U + (i * 2U)] = (uint8_t)(tempEnc & 0xFFU);
    }
    /* [38..39] 电流 int16，0.01A，负=放电 */
    currBits = (uint16_t)g_bmsData.currentCs;
    data[38] = (uint8_t)(currBits >> 8);
    data[39] = (uint8_t)(currBits & 0xFFU);
    /* [40..41] SOC 0~1000 */
    data[40] = (uint8_t)(g_bmsData.socPermille >> 8);
    data[41] = (uint8_t)(g_bmsData.socPermille & 0xFFU);
    /* [42..45] 均衡位图 32 位大端，bit0=第 1 串 */
    data[42] = (uint8_t)((g_bmsData.balanceMask >> 24) & 0xFFUL);
    data[43] = (uint8_t)((g_bmsData.balanceMask >> 16) & 0xFFUL);
    data[44] = (uint8_t)((g_bmsData.balanceMask >> 8) & 0xFFUL);
    data[45] = (uint8_t)(g_bmsData.balanceMask & 0xFFUL);
    BmsProto_SendFrame(BMS_PROTO_FUN_FULL, data, BMS_PROTO_FULL_DATA_LEN);
}

/* FUN=03：直接回 12 字节 BQ 寄存器缓存 */
static void BmsProto_SendRegs(void)
{
    const uint8_t *regs;

    regs = Bq76920_GetRegBlock();
    BmsProto_SendFrame(BMS_PROTO_FUN_REGS, regs, BMS_PROTO_REGS_DATA_LEN);
}

/* FUN=04：控制子命令，无应答 */
static void BmsProto_HandleCtrl(uint8_t cmd)
{
    switch (cmd)
    {
    case BMS_CMD_DSG_ON:
        (void)Bq76920_SetDsg(1U);
        break;
    case BMS_CMD_DSG_OFF:
        (void)Bq76920_SetDsg(0U);
        break;
    case BMS_CMD_CHG_ON:
        (void)Bq76920_SetChg(1U);
        break;
    case BMS_CMD_CHG_OFF:
        (void)Bq76920_SetChg(0U);
        break;
    case BMS_CMD_CLEAR_ALERT:
        (void)Bq76920_ClearStatus(BQ76920_STAT_CLEAR_ALERT);
        break;
    case BMS_CMD_ENTER_SHIP:
        BmsState_EnterShip();
        break;
    default:
        break;      /* 未定义子命令直接忽略 */
    }
}

/**
  * 功    能：校验完整请求帧并分发
  * 参    数：无（帧已在 s_frame）
  * 返 回 值：无
  * 补    充：地址必须 0x11，整帧累加和必须为 0；非法帧静默丢弃
  */
static void BmsProto_ProcessFrame(void)
{
    uint8_t sum;
    uint8_t i;
    uint8_t total;
    uint8_t fun;

    total = (uint8_t)(BMS_PROTO_FRAME_HDR_LEN + s_dataLen + 1U);
    sum = 0U;
    for (i = 0U; i < total; i++)
    {
        sum = (uint8_t)(sum + s_frame[i]);
    }
    if ((s_frame[1] != BMS_PROTO_ID) || (sum != 0U))
    {
        return;
    }

    fun = s_frame[2];
    switch (fun)
    {
    case BMS_PROTO_FUN_GAIN:
        BmsProto_SendGain();
        break;
    case BMS_PROTO_FUN_FULL:
        BmsProto_SendFull();
        break;
    case BMS_PROTO_FUN_REGS:
        BmsProto_SendRegs();
        break;
    case BMS_PROTO_FUN_CTRL:
        if (s_dataLen >= 1U)
        {
            BmsProto_HandleCtrl(s_frame[BMS_PROTO_FRAME_HDR_LEN]);
        }
        break;
    default:
        break;      /* 未知功能码忽略 */
    }
}

/* 接收状态机喂 1 字节，收满整帧就处理并回到等 0xA8 */
static void BmsProto_FeedByte(uint8_t byte)
{
    switch (s_rxState)
    {
    case RX_WAIT_SOF:
        if (byte == BMS_PROTO_SOF)
        {
            s_frame[0] = byte;
            s_index = 1U;
            s_rxState = RX_ID;
        }
        break;

    case RX_ID:
        s_frame[s_index++] = byte;
        s_rxState = RX_FUN;
        break;

    case RX_FUN:
        s_frame[s_index++] = byte;
        s_rxState = RX_LEN;
        break;

    case RX_LEN:
        if (byte > BMS_PROTO_REQ_MAX_LEN)
        {
            s_rxState = RX_WAIT_SOF;    /* 长度非法，重新找帧头 */
            break;
        }
        s_dataLen = byte;
        s_frame[s_index++] = byte;
        s_rxState = (byte == 0U) ? RX_CRC : RX_DATA;
        break;

    case RX_DATA:
        s_frame[s_index++] = byte;
        if ((uint8_t)(s_index - BMS_PROTO_FRAME_HDR_LEN) >= s_dataLen)
        {
            s_rxState = RX_CRC;
        }
        break;

    case RX_CRC:
        s_frame[s_index++] = byte;
        BmsProto_ProcessFrame();
        s_rxState = RX_WAIT_SOF;
        break;

    default:
        s_rxState = RX_WAIT_SOF;
        break;
    }
}

/**
  * 功    能：清空任务：超时丢半帧 + 消费接收缓冲全部字节
  * 参    数：无
  * 返 回 值：无
  * 补    充：无
  */
void BmsProto_Poll(void)
{
    uint8_t byte;
    uint32_t nowMs;

    nowMs = Tick_Ms();
    if ((s_rxState != RX_WAIT_SOF)
        && ((uint32_t)(nowMs - s_lastByteMs) > BMS_PROTO_RX_TIMEOUT_MS))
    {
        s_rxState = RX_WAIT_SOF;
        s_index = 0U;
    }

    while (Usart2_ReadByte(&byte) != 0U)
    {
        s_lastByteMs = Tick_Ms();
        BmsProto_FeedByte(byte);
    }
}
