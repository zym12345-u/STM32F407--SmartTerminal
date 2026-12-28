/* BmsData.c
 * BMS 运行时数据全局实例与初始化。
 * 上下文：仅主循环访问，无中断写者。
 * 注意：BmsData_Init 先清零整个结构，再补齐来自配置的字段，避免脏初值。
 */
#include "BmsData.h"

#include "BmsConfig.h"

BmsData_t g_bmsData;

/**
  * 功    能：清零 g_bmsData 并初始化有效串数与初始模式
  * 参    数：无
  * 返 回 值：无
  * 补    充：SOC 初始值由 BmsSoc_Init 设置，模式由 BmsState_Init 设置
  */
void BmsData_Init(void)
{
    uint8_t i;

    g_bmsData.initReady = 0U;
    g_bmsData.cellCount = g_bmsConfig.cellCount;
    for (i = 0U; i < BMS_CELL_MAX; i++)
    {
        g_bmsData.cellMv[i] = 0U;
    }
    g_bmsData.cellMaxMv = 0U;
    g_bmsData.cellMinMv = 0U;
    g_bmsData.cellDiffMv = 0U;
    g_bmsData.packMv = 0U;
    for (i = 0U; i < BMS_TEMP_MAX; i++)
    {
        g_bmsData.tempC10[i] = 0;
    }
    g_bmsData.tempMaxC10 = 0;
    g_bmsData.tempMinC10 = 0;
    g_bmsData.currentCs = 0;
    g_bmsData.socPermille = 0U;
    g_bmsData.balanceMask = 0UL;
    g_bmsData.balanceState = 0U;
    g_bmsData.sysMode = BMS_MODE_STANDBY;
    g_bmsData.commError = 0U;
}
