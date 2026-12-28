/* BmsConfig.c
 * BMS 默认参数与配置辅助函数。
 * 上下文：BmsConfig_InitDefaults 只在 main 上电初始化调用一次；
 *         其余辅助函数纯计算，不依赖外设，任何上下文都可调用。
 * 注意：默认值来自厂家 ConfigPara.c 与协议速查，改动前先确认 BQ 寄存器换算。
 */
#include "BmsConfig.h"

BmsConfig_t g_bmsConfig;

/**
  * 功    能：恢复 SLMC607 5S 默认参数
  * 参    数：无
  * 返 回 值：无
  * 补    充：2.0Ah、5mΩ 采样、4.2V 过压、2.5V 欠压、均衡 3.0V/100mV/最多 3 串/180s
  */
void BmsConfig_InitDefaults(void)
{
    g_bmsConfig.cellCount = 5U;
    g_bmsConfig.cellParallel = 1U;
    g_bmsConfig.tempNum = 1U;
    g_bmsConfig.capaRate = 200U;        /* 2.00Ah */
    g_bmsConfig.shuntSpec = 5000U;      /* 5mΩ */
    g_bmsConfig.ovThreshMv = 4200U;
    g_bmsConfig.uvThreshMv = 2500U;
    g_bmsConfig.scdDelay = 3U;
    g_bmsConfig.scdThresh = 7U;
    g_bmsConfig.ocdDelay = 7U;
    g_bmsConfig.ocdThresh = 15U;
    g_bmsConfig.uvDelay = 3U;
    g_bmsConfig.ovDelay = 3U;
    g_bmsConfig.balStartMv = 3000U;
    g_bmsConfig.balDiffMv = 100U;
    g_bmsConfig.balMaxCells = 3U;
    g_bmsConfig.balCycleTicks = 900U;
}

/**
  * 功    能：把 value 限幅到 [minValue, maxValue]
  * 参    数：value  输入值；minValue  下限；maxValue  上限
  * 返 回 值：限幅后的值
  * 补    充：纯计算
  */
uint16_t BmsConfig_ClampU16(uint16_t value, uint16_t minValue, uint16_t maxValue)
{
    if (value > maxValue)
    {
        return maxValue;
    }
    if (value < minValue)
    {
        return minValue;
    }
    return value;
}

/**
  * 功    能：按 cellCount 返回 15 路 VC 通道有效位图
  * 参    数：无
  * 返 回 值：通道位图，默认 5S 返回 0x001F
  * 补    充：4S/3S 的映射沿用厂家写法（不是简单的前 N 位）
  */
uint16_t BmsConfig_GetCellMap(void)
{
    switch (g_bmsConfig.cellCount)
    {
    case 5U:
        return 0x001FU;
    case 4U:
        return 0x0017U;
    case 3U:
        return 0x0013U;
    default:
        return 0x001FU;
    }
}
