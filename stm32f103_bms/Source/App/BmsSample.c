/* BmsSample.c
 * BQ76920 测量数据解码实现。
 * 上下文：仅主循环调用（BmsProto 读 g_bmsData、BmsSoc/BmsBalance 也都在主循环）。
 * 注意：
 *   - 电流沿用厂家口径：单位 0.01A，负=放电、正=充电；
 *   - 温度用 NTC 分压表换算后乘 0.9 校准（厂家原固件行为，保留以保持读数一致）；
 *   - 单体电压 = raw * gainµV / 1000 ± 偏移(counts)，偏移按有符号处理。
 */
#include "BmsSample.h"

#include "BmsConfig.h"
#include "BmsData.h"
#include "Bq76920.h"

#define BMS_ADC_OFFSET_BAT_LSB      1532UL  /* 总压 LSB（厂家宏 BATVOLTLSB） */
#define BMS_ADC_OFFSET_TEMP_LSB     382UL   /* 温度 LSB（厂家宏 TMEPVOLTLSB） */
#define BMS_ADC_CC_LSB              844UL   /* 电流 LSB（厂家宏 CRUUVOLTLSB） */
#define BMS_TEMP_TABLE_SIZE         31U

/*
 * NTC 温度表：下标 k 对应温度 -20.0℃ + 4.0℃*k，值是该温度下 TS1 的 mV
 * （10K NTC + 上拉分压，温度越高电压越低）；与厂家 adc.c 的 TemD 一致。
 */
static const uint16_t s_tempTable[BMS_TEMP_TABLE_SIZE] =
{
    2890U, 2817U, 2735U, 2642U, 2541U, 2431U, 2318U, 2202U, 2127U, 2007U,
    1846U, 1687U, 1546U, 1422U, 1309U, 1202U, 1099U, 1001U,  907U,  817U,
     727U,  677U,  613U,  550U,  496U,  452U,  414U,  379U,  345U,  311U,
     277U
};

/**
  * 功    能：TS1 电压(mV)换算成温度（0.1℃，有符号）
  * 参    数：adcMv  TS1 电压，单位 mV
  * 返 回 值：温度 0.1℃，已含厂家 0.9 校准；范围约 -18.0~90.0℃
  * 补    充：查表分段线性插值；低于 -20℃ / 高于 100℃ 分别钳位到端点后校准
  */
static int16_t BmsSample_TempC10(uint16_t adcMv)
{
    uint8_t k;
    int32_t t10;

    if (adcMv >= s_tempTable[0])
    {
        t10 = -200;
    }
    else if (adcMv <= s_tempTable[BMS_TEMP_TABLE_SIZE - 1U])
    {
        t10 = 1000;
    }
    else
    {
        t10 = 0;
        for (k = 1U; k < BMS_TEMP_TABLE_SIZE; k++)
        {
            if (adcMv >= s_tempTable[k])
            {
                t10 = -200 + ((int32_t)k * 40);
                t10 -= (40L * ((int32_t)adcMv - (int32_t)s_tempTable[k]))
                       / ((int32_t)s_tempTable[k - 1U] - (int32_t)s_tempTable[k]);
                break;
            }
        }
    }

    /* 厂家标定系数 0.9：对幅值乘 90/100，再还原符号 */
    if (t10 < 0)
    {
        t10 = -(((-t10) * 90L) / 100L);
    }
    else
    {
        t10 = (t10 * 90L) / 100L;
    }
    return (int16_t)t10;
}

/**
  * 功    能：把 40 字节原始测量块解码进 g_bmsData
  * 参    数：raw  0x0C 起的 40 字节原始数据
  * 返 回 值：无
  * 补    充：各字段偏移：VC 在 [0..29]，总压 [30..31]，TS1~3 [32..37]，CC [38..39]
  */
static void BmsSample_Decode(const uint8_t raw[BQ76920_MEAS_BLOCK_LEN])
{
    uint8_t ia;
    uint8_t ib;
    uint8_t count;
    uint8_t tempNum;
    uint16_t map;
    uint16_t rawCell;
    uint16_t cellMv;
    uint16_t rawTs;
    uint16_t tsMv;
    uint16_t rawCc;
    uint16_t ccMag;
    int16_t currentCs;
    int16_t maxMv;
    int16_t minMv;
    int16_t maxT;
    int16_t minT;
    int32_t offset;
    uint32_t gain;

    gain = (uint32_t)Bq76920_GetGainUv();
    offset = (int32_t)Bq76920_GetOffset();

    /* 先清 15 路，未用通道保持 0 */
    for (ia = 0U; ia < BMS_CELL_MAX; ia++)
    {
        g_bmsData.cellMv[ia] = 0U;
    }

    /* 按串数位图把物理 VC 通道映射到逻辑串号 */
    map = BmsConfig_GetCellMap();
    ib = 0U;
    for (ia = 0U; ia < 15U; ia++)
    {
        if ((map & 0x01U) != 0U)
        {
            rawCell = (uint16_t)(((uint16_t)raw[ia * 2U] << 8)
                      | (uint16_t)raw[(ia * 2U) + 1U]);
            cellMv = (uint16_t)(((uint32_t)rawCell * gain) / 1000UL);
            if (offset >= 0)
            {
                cellMv = (uint16_t)(cellMv + (uint16_t)offset);
            }
            else
            {
                cellMv = (uint16_t)(cellMv - (uint16_t)(-offset));
            }
            if (ib < BMS_CELL_MAX)
            {
                g_bmsData.cellMv[ib] = cellMv;
                ib++;
            }
        }
        map >>= 1;
    }

    /* 总压 mV */
    rawCell = (uint16_t)(((uint16_t)raw[30] << 8) | (uint16_t)raw[31]);
    g_bmsData.packMv = (uint16_t)(((uint32_t)rawCell * BMS_ADC_OFFSET_BAT_LSB) / 1000UL);

    /* 三路温度：BQ76920 只有 TS1 有效，TS2/TS3 仍按厂家格式填满协议槽位 */
    for (ia = 0U; ia < BMS_TEMP_MAX; ia++)
    {
        rawTs = (uint16_t)(((uint16_t)raw[32U + (ia * 2U)] << 8)
                | (uint16_t)raw[33U + (ia * 2U)]);
        tsMv = (uint16_t)(((uint32_t)rawTs * BMS_ADC_OFFSET_TEMP_LSB) / 1000UL);
        g_bmsData.tempC10[ia] = BmsSample_TempC10(tsMv);
    }

    tempNum = g_bmsConfig.tempNum;
    if (tempNum == 0U)
    {
        tempNum = 1U;
    }
    if (tempNum > BMS_TEMP_MAX)
    {
        tempNum = BMS_TEMP_MAX;
    }
    maxT = g_bmsData.tempC10[0];
    minT = g_bmsData.tempC10[0];
    for (ia = 1U; ia < tempNum; ia++)
    {
        if (g_bmsData.tempC10[ia] > maxT)
        {
            maxT = g_bmsData.tempC10[ia];
        }
        if (g_bmsData.tempC10[ia] < minT)
        {
            minT = g_bmsData.tempC10[ia];
        }
    }
    g_bmsData.tempMaxC10 = maxT;
    g_bmsData.tempMinC10 = minT;

    /* 电流：CC 原始值 bit15 为符号；0.01A 单位，负=放电 */
    rawCc = (uint16_t)(((uint16_t)raw[38] << 8) | (uint16_t)raw[39]);
    if ((rawCc & 0x8000U) != 0U)
    {
        ccMag = (uint16_t)(0x10000UL - (uint32_t)rawCc);
        currentCs = (int16_t)(-((int32_t)(((uint32_t)ccMag * BMS_ADC_CC_LSB)
                    / (uint32_t)g_bmsConfig.shuntSpec)));
    }
    else
    {
        currentCs = (int16_t)(((uint32_t)rawCc * BMS_ADC_CC_LSB)
                    / (uint32_t)g_bmsConfig.shuntSpec);
    }
    g_bmsData.currentCs = currentCs;

    /* 有效串电压极值 */
    count = g_bmsData.cellCount;
    if ((count == 0U) || (count > BMS_CELL_MAX))
    {
        count = 1U;
    }
    maxMv = (int16_t)g_bmsData.cellMv[0];
    minMv = maxMv;
    for (ia = 1U; ia < count; ia++)
    {
        if ((int16_t)g_bmsData.cellMv[ia] > maxMv)
        {
            maxMv = (int16_t)g_bmsData.cellMv[ia];
        }
        if ((int16_t)g_bmsData.cellMv[ia] < minMv)
        {
            minMv = (int16_t)g_bmsData.cellMv[ia];
        }
    }
    g_bmsData.cellMaxMv = (uint16_t)maxMv;
    g_bmsData.cellMinMv = (uint16_t)minMv;
    g_bmsData.cellDiffMv = (uint16_t)(maxMv - minMv);
}

/**
  * 功    能：读 BQ 测量块并解码更新 g_bmsData
  * 参    数：无
  * 返 回 值：0=成功；1=读失败（保留上次数据，commError=1）
  * 补    充：无
  */
uint8_t BmsSample_Update(void)
{
    uint8_t raw[BQ76920_MEAS_BLOCK_LEN];

    if (Bq76920_ReadMeasRaw(raw) != 0U)
    {
        g_bmsData.commError = 1U;
        return 1U;
    }
    g_bmsData.commError = 0U;
    BmsSample_Decode(raw);
    return 0U;
}
