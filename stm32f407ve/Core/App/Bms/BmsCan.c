/* BmsCan.c
 * BMS 状态帧组包：BmsData_t → 5 帧标准 CAN 数据帧（0x301/302/303/304/307），大端 8 字节。
 * 调用方：CanTask 周期轮发；主机单测可直接编译本文件（无 HAL/RTOS 依赖）。
 * 上下文：纯函数，任意任务可调；只有 CanTask 调用，单写者。
 * 帧格式与字段偏移见 CanData.h 的 BMS 段与《CAN 帧 ID 与信号定义表》规格。
 */
#include "BmsCan.h"

#include <stddef.h>
#include <string.h>

/* 大端写 16 位：CAN 帧与 Modbus 大端习惯一致，接收端按高字节在前拼 */
static void BmsCan_PutU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)((v >> 8) & 0xFFU);
    p[1] = (uint8_t)(v & 0xFFU);
}

/* 大端写 16 位有符号：强转 uint16 后走补码 */
static void BmsCan_PutI16(uint8_t *p, int16_t v)
{
    BmsCan_PutU16(p, (uint16_t)v);
}

/**
  * 功    能：初始化一帧输出结构：标准数据帧 DLC=8，data 全清零
  * 参    数：out  输出帧；id  标准帧 ID（11 位）
  * 返 回 值：无
  */
static void BmsCan_InitMsg(CanMsg_t *out, uint32_t id)
{
    memset(out, 0, sizeof(*out));
    out->id  = id;
    out->ide = 0U;
    out->rtr = 0U;
    out->dlc = 8U;
}

/**
  * 功    能：组 0x301 电气量帧：总压/电流/SOC/SOH/状态
  * 参    数：b  快照；out  输出帧（已初始化 ID）
  * 返 回 值：无
  */
static void BmsCan_BuildElec(const BmsData_t *b, CanMsg_t *out)
{
    int32_t cur = b->currentMa;

    /* int16 装不下 ±32767mA 以外的值：饱和而不是回绕，避免大电流被读成反向 */
    if (cur > 32767)
    {
        cur = 32767;
    }
    if (cur < -32768)
    {
        cur = -32768;
    }
    BmsCan_PutU16(&out->data[CAN_BMS_ELEC_OFF_PACK_MSB], b->packMv);
    BmsCan_PutI16(&out->data[CAN_BMS_ELEC_OFF_CUR_MSB], (int16_t)cur);
    out->data[CAN_BMS_ELEC_OFF_SOC]   = b->soc;
    out->data[CAN_BMS_ELEC_OFF_SOH]   = b->soh;
    out->data[CAN_BMS_ELEC_OFF_STATE] = b->state;
    out->data[CAN_BMS_ELEC_OFF_RSV]   = 0U;
}

/**
  * 功    能：组 0x302 保护·MOS 帧：保护位/均衡/MOS/单体数/发布序号
  * 参    数：b  快照；out  输出帧（已初始化 ID）
  * 返 回 值：无
  */
static void BmsCan_BuildProt(const BmsData_t *b, CanMsg_t *out)
{
    BmsCan_PutU16(&out->data[CAN_BMS_PROT_OFF_PF_MSB], b->protectFlags);
    out->data[CAN_BMS_PROT_OFF_BALANCE]  = b->balanceMask;
    out->data[CAN_BMS_PROT_OFF_MOS_CHG]  = (b->mosChg != 0U) ? 1U : 0U;
    out->data[CAN_BMS_PROT_OFF_MOS_DSG]  = (b->mosDsg != 0U) ? 1U : 0U;
    out->data[CAN_BMS_PROT_OFF_CELL_CNT] = b->cellCount;
    BmsCan_PutU16(&out->data[CAN_BMS_PROT_OFF_SEQ_MSB], b->updateSeq);
}

/**
  * 功    能：组 0x303 或 0x304 单体帧：每帧 4 槽，槽号 >= cellCount 填 0xFFFF
  * 参    数：b  快照；out  输出帧（已初始化 ID）；base  本帧首槽号 0 或 4
  * 返 回 值：无
  */
static void BmsCan_BuildCells(const BmsData_t *b, CanMsg_t *out, uint8_t base)
{
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        uint8_t  slot = (uint8_t)(base + i);
        uint16_t mv   = CAN_BMS_CELL_INVALID;

        if ((slot < b->cellCount) && (slot < BMS_CELL_MAX))
        {
            mv = b->cellMv[slot];
        }
        BmsCan_PutU16(&out->data[CAN_BMS_CELL_OFF_0 + (uint8_t)(i * 2U)], mv);
    }
}

/**
  * 功    能：组 0x307 温度·极值帧：两路温度 + 单体最高/最低
  * 参    数：b  快照；out  输出帧（已初始化 ID）
  * 返 回 值：无
  * 补    充：deltaMv 不上总线，由接收端 maxCellMv - minCellMv 计算
  */
static void BmsCan_BuildTemp(const BmsData_t *b, CanMsg_t *out)
{
    BmsCan_PutI16(&out->data[CAN_BMS_TEMP_OFF_T0_MSB], b->tempC10[0]);
    BmsCan_PutI16(&out->data[CAN_BMS_TEMP_OFF_T1_MSB], b->tempC10[1]);
    BmsCan_PutU16(&out->data[CAN_BMS_TEMP_OFF_MAX_MSB], b->maxCellMv);
    BmsCan_PutU16(&out->data[CAN_BMS_TEMP_OFF_MIN_MSB], b->minCellMv);
}

uint8_t BmsCan_Build(uint8_t idx, const BmsData_t *b, CanMsg_t *out)
{
    if ((b == NULL) || (out == NULL))
    {
        return 0U;
    }

    switch (idx)
    {
        case BMSCAN_IDX_ELEC:
            BmsCan_InitMsg(out, CAN_ID_BMS_ELEC);
            BmsCan_BuildElec(b, out);
            return 1U;
        case BMSCAN_IDX_PROT:
            BmsCan_InitMsg(out, CAN_ID_BMS_PROT);
            BmsCan_BuildProt(b, out);
            return 1U;
        case BMSCAN_IDX_CELL1:
            BmsCan_InitMsg(out, CAN_ID_BMS_CELL1);
            BmsCan_BuildCells(b, out, 0U);
            return 1U;
        case BMSCAN_IDX_CELL2:
            /* 本工程最多 5 串：<=4 串时 0x304 没有有效槽，整帧不发省总线 */
            if (b->cellCount <= 4U)
            {
                return 0U;
            }
            BmsCan_InitMsg(out, CAN_ID_BMS_CELL2);
            BmsCan_BuildCells(b, out, 4U);
            return 1U;
        case BMSCAN_IDX_TEMP:
            BmsCan_InitMsg(out, CAN_ID_BMS_TEMP);
            BmsCan_BuildTemp(b, out);
            return 1U;
        default:
            return 0U;
    }
}
