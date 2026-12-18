/* BmsState.c
 * 充放电状态机实现：IDLE / CHARGE / DISCHARGE / PROTECT / RECOVER 五态。
 *
 * 状态图与迁移条件（与 BmsState.h 文件头、规格文档逐条对应）：
 *
 *   ┌─────────┐  故障有效   ┌──────────┐
 *   │  IDLE   │ ──────────► │ PROTECT  │ ◄──── 任意状态 + 故障有效
 *   │ CHARGE  │             │          │
 *   │DISCHARGE│ ◄────────── │          │
 *   └────┬────┘   稳定期满   └────┬─────┘
 *        │                       │ 故障清除（开始计时）
 *        │  I > +50mA → DSG      ▼
 *        │  I < -50mA → CHG   ┌──────────┐
 *        └──────────────────── │ RECOVER  │ ── 恢复期内再故障 → PROTECT
 *                              └──────────┘
 *
 * 为什么要有 RECOVER：保护刚清除时如果立刻回到正常态，负载/充电器仍在，
 * 故障条件可能瞬间复现造成 MOS 反复开关（打嗝）。留 2s 稳定观察期，
 * 期满回 IDLE，再由下一拍按电流方向进入 CHG/DSG。
 *
 * 调用约束：仅数据源（BmsSim 或 BmsProto 二选一）单写者调用；
 *           不直接碰 g_bmsData，不依赖硬件；nowMs 传入单调毫秒时间戳。
 */
#include <stdint.h>

#include "BmsData.h"
#include "BmsState.h"

/* 状态机内部状态：只有单写者访问，无需临界区；上电默认 IDLE */
static uint8_t  s_state = (uint8_t)BMS_ST_IDLE;
static uint32_t s_recoverStartMs;   /* 进入 RECOVER 时的毫秒时间戳 */

/**
  * 功    能：初始化状态机（回 IDLE，清恢复计时）
  * 参    数：无
  * 返 回 值：无
  * 补    充：启动时调用一次；运行期不主动复位
  */
void BmsState_Init(void)
{
    s_state = (uint8_t)BMS_ST_IDLE;
    s_recoverStartMs = 0U;
}

/**
  * 功    能：按当前故障与电流评估状态迁移
  * 参    数：faultActive  1=故障有效（AFE 硬保护或软件联锁）
  *            currentMa    电流 mA，正=放电，负=充电
  *            nowMs        单调毫秒时间戳
  * 返 回 值：新的状态值（BMS_ST_*）
  * 补    充：时间差用无符号减法，允许 32 位 tick 回绕
  */
uint8_t BmsState_Eval(uint8_t faultActive, int32_t currentMa, uint32_t nowMs)
{
    switch (s_state)
    {
        case (uint8_t)BMS_ST_PROTECT:
            /* 故障一清即进入 RECOVER 开始计时，不能直接回正常态 */
            if (faultActive == 0U)
            {
                s_state = (uint8_t)BMS_ST_RECOVER;
                s_recoverStartMs = nowMs;
            }
            break;

        case (uint8_t)BMS_ST_RECOVER:
            if (faultActive != 0U)
            {
                /* 恢复观察期内再次故障：立刻重新保护并刷新计时起点 */
                s_state = (uint8_t)BMS_ST_PROTECT;
                s_recoverStartMs = nowMs;
            }
            else if ((uint32_t)(nowMs - s_recoverStartMs) >= BMS_STATE_RECOVER_MS)
            {
                /* 稳定期满先回 IDLE；下一拍再按电流方向进 CHG/DSG */
                s_state = (uint8_t)BMS_ST_IDLE;
            }
            break;

        case (uint8_t)BMS_ST_IDLE:
        case (uint8_t)BMS_ST_CHARGE:
        case (uint8_t)BMS_ST_DISCHARGE:
        default:
            if (faultActive != 0U)
            {
                s_state = (uint8_t)BMS_ST_PROTECT;
            }
            else if (currentMa > BMS_STATE_CURRENT_DEADBAND_MA)
            {
                s_state = (uint8_t)BMS_ST_DISCHARGE;   /* 正=放电 */
            }
            else if (currentMa < -BMS_STATE_CURRENT_DEADBAND_MA)
            {
                s_state = (uint8_t)BMS_ST_CHARGE;      /* 负=充电 */
            }
            else
            {
                s_state = (uint8_t)BMS_ST_IDLE;
            }
            break;
    }

    return s_state;
}

/**
  * 功    能：取当前状态（不推进迁移）
  * 参    数：无
  * 返 回 值：当前状态值
  */
uint8_t BmsState_Get(void)
{
    return s_state;
}

/**
  * 功    能：状态值转短名（用于日志/调试）
  * 参    数：state  状态值
  * 返 回 值：静态字符串，越界返回 "?"
  */
const char *BmsState_Name(uint8_t state)
{
    switch (state)
    {
        case (uint8_t)BMS_ST_IDLE:      return "IDLE";
        case (uint8_t)BMS_ST_CHARGE:    return "CHARGE";
        case (uint8_t)BMS_ST_DISCHARGE: return "DISCHARGE";
        case (uint8_t)BMS_ST_PROTECT:   return "PROTECT";
        case (uint8_t)BMS_ST_RECOVER:   return "RECOVER";
        default:                        return "?";
    }
}
