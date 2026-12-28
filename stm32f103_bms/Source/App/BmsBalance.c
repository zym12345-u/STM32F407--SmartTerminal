/* BmsBalance.c
 * 均衡状态机实现：INIT 清寄存器 -> WAIT 等 11 拍 -> CHECK 条件 -> SELECT 排序选最高 ->
 * MAP 逻辑串转物理 VC 通道 -> SET 写 BQ -> TIMING 保持 900 拍 -> INIT 清零。
 * 上下文：仅主循环 200ms 调用；状态机内部 I2C 失败会退回 INIT 重试。
 * 注意：排序用冒泡降序，只在 < 时交换，保持等压串的原顺序。
 */
#include "BmsBalance.h"

#include "BmsConfig.h"
#include "BmsData.h"
#include "Bq76920.h"

#define BMS_BAL_WAIT_TICKS      10U     /* 清均衡后等待 11 个 200ms 再评估 */

typedef enum BmsBalanceSeq {
    BAL_SEQ_INIT = 0,       /* 清 BQ CellBal1~3 */
    BAL_SEQ_WAIT,           /* 等待电压稳定 */
    BAL_SEQ_CHECK,          /* 判断模式/压差/最低压 */
    BAL_SEQ_SELECT,         /* 排序选最高 N 串 */
    BAL_SEQ_MAP,            /* 逻辑串号位图 -> 物理通道位图 */
    BAL_SEQ_SET,            /* 写 BQ */
    BAL_SEQ_TIMING          /* 保持一轮 */
} BmsBalanceSeq_t;

static BmsBalanceSeq_t s_seq = BAL_SEQ_INIT;
static uint8_t  s_waitTicks = 0U;
static uint16_t s_timeTicks = 0U;
static uint16_t s_physMask = 0U;

/**
  * 功    能：复位均衡状态机
  * 参    数：无
  * 返 回 值：无
  * 补    充：只复位内部变量，不写 BQ；首次任务进入 INIT 会清一次 BQ
  */
void BmsBalance_Init(void)
{
    s_seq = BAL_SEQ_INIT;
    s_waitTicks = 0U;
    s_timeTicks = 0U;
    s_physMask = 0U;
}

/**
  * 功    能：均衡状态机单步（每 200ms 调用一次）
  * 参    数：无
  * 返 回 值：无
  * 补    充：未初始化时强制回到 INIT；任何写失败不会停在 SET 假装均衡
  */
void BmsBalance_Task(void)
{
    uint8_t i;
    uint8_t j;
    uint8_t count;
    uint8_t logical;
    uint16_t maxCells;
    uint16_t map;
    uint16_t phys;
    uint32_t mask;
    uint16_t sortMv[BMS_CELL_MAX];
    uint8_t sortIdx[BMS_CELL_MAX];
    uint16_t tmpMv;
    uint8_t tmpIdx;

    if (g_bmsData.initReady == 0U)
    {
        s_seq = BAL_SEQ_INIT;
        return;
    }

    switch (s_seq)
    {
    case BAL_SEQ_INIT:
        g_bmsData.balanceMask = 0UL;
        g_bmsData.balanceState = 0U;
        if (Bq76920_SetBalanceMask(0U) != 0U)
        {
            break;      /* 写失败下次 200ms 继续清 */
        }
        s_waitTicks = 0U;
        s_seq = BAL_SEQ_WAIT;
        break;

    case BAL_SEQ_WAIT:
        if (++s_waitTicks > BMS_BAL_WAIT_TICKS)
        {
            s_waitTicks = 0U;
            s_seq = BAL_SEQ_CHECK;
        }
        break;

    case BAL_SEQ_CHECK:
        if ((g_bmsData.sysMode != BMS_MODE_STANDBY)
            || (g_bmsData.cellDiffMv < g_bmsConfig.balDiffMv)
            || (g_bmsData.cellMinMv < g_bmsConfig.balStartMv))
        {
            s_seq = BAL_SEQ_INIT;
            break;
        }
        s_seq = BAL_SEQ_SELECT;
        break;

    case BAL_SEQ_SELECT:
        count = g_bmsData.cellCount;
        if ((count == 0U) || (count > BMS_CELL_MAX))
        {
            count = BMS_CELL_MAX;
        }
        for (i = 0U; i < count; i++)
        {
            sortMv[i] = g_bmsData.cellMv[i];
            sortIdx[i] = i;
        }
        for (i = 0U; i < count; i++)
        {
            for (j = 0U; (uint8_t)(j + 1U) < count; j++)
            {
                if (sortMv[j] < sortMv[j + 1U])
                {
                    tmpMv = sortMv[j + 1U];
                    sortMv[j + 1U] = sortMv[j];
                    sortMv[j] = tmpMv;
                    tmpIdx = sortIdx[j + 1U];
                    sortIdx[j + 1U] = sortIdx[j];
                    sortIdx[j] = tmpIdx;
                }
            }
        }
        mask = 0UL;
        maxCells = (uint16_t)g_bmsConfig.balMaxCells;
        for (i = 0U; (i < count) && ((uint16_t)i < maxCells); i++)
        {
            mask |= (1UL << sortIdx[i]);
        }
        g_bmsData.balanceMask = mask;
        s_seq = BAL_SEQ_MAP;
        break;

    case BAL_SEQ_MAP:
        mask = g_bmsData.balanceMask;
        map = BmsConfig_GetCellMap();
        logical = 0U;
        phys = 0U;
        for (i = 0U; i < 15U; i++)
        {
            if ((map & (uint16_t)(1U << i)) != 0U)
            {
                if ((mask & (1UL << logical)) != 0UL)
                {
                    phys |= (uint16_t)(1U << i);
                }
                logical++;
            }
        }
        s_physMask = phys;
        s_seq = BAL_SEQ_SET;
        break;

    case BAL_SEQ_SET:
        if (Bq76920_SetBalanceMask(s_physMask) != 0U)
        {
            s_seq = BAL_SEQ_INIT;
            break;
        }
        g_bmsData.balanceState = 1U;
        s_timeTicks = 0U;
        s_seq = BAL_SEQ_TIMING;
        break;

    case BAL_SEQ_TIMING:
        if (++s_timeTicks > g_bmsConfig.balCycleTicks)
        {
            s_timeTicks = 0U;
            s_seq = BAL_SEQ_INIT;
        }
        break;

    default:
        s_seq = BAL_SEQ_INIT;       /* 状态非法自恢复 */
        break;
    }
}
