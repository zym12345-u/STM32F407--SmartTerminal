/* BmsState.c
 * 系统状态机实现：模式判断 + MOS 上电使能 + 船运断电。
 * 上下文：仅主循环 100ms/200ms 任务与 485 命令处理调用。
 * 注意：电流阈值与厂家一致为 ±20（0.01A 单位，即 ±0.2A）；休眠仅做逻辑标记，
 *       原固件没有配置 CPU 低功耗，这里保持一致。
 */
#include "BmsState.h"

#include "BmsData.h"
#include "Bq76920.h"
#include "bsp_gpio.h"

#define BMS_STATE_IDLE_THRESHOLD_CS     20      /* ±0.2A 内判静置 */
#define BMS_STATE_SLEEP_TICKS           36000UL /* 2h / 200ms = 36000 拍 */
#define BMS_STATE_MOS_DELAY_TICKS       10U     /* 初始化成功后等 10*100ms 再开 MOS */

static uint8_t  s_mosEnabled = 0U;
static uint8_t  s_startDelayTicks = 0U;
static uint32_t s_idleTicks = 0UL;

/**
  * 功    能：初始化状态机变量
  * 参    数：无
  * 返 回 值：无
  * 补    充：模式先置待机，与厂家 main 中初始化后的状态一致
  */
void BmsState_Init(void)
{
    g_bmsData.sysMode = BMS_MODE_STANDBY;
    s_mosEnabled = 0U;
    s_startDelayTicks = BMS_STATE_MOS_DELAY_TICKS;
    s_idleTicks = 0UL;
}

/**
  * 功    能：100ms 任务：就绪后延时 1s 清 OVRD_ALERT 并开充/放电 MOS
  * 参    数：无
  * 返 回 值：无
  * 补    充：三个步骤都成功才置 s_mosEnabled，否则下一拍重试
  */
void BmsState_Task100ms(void)
{
    if (s_startDelayTicks > 0U)
    {
        s_startDelayTicks--;
        return;
    }
    if ((g_bmsData.initReady == 0U) || (s_mosEnabled != 0U))
    {
        return;
    }
    if ((Bq76920_ClearStatus(BQ76920_STAT_OVRD_ALERT) == 0U)
        && (Bq76920_SetDsg(1U) == 0U)
        && (Bq76920_SetChg(1U) == 0U))
    {
        s_mosEnabled = 1U;
    }
}

/**
  * 功    能：200ms 任务：按电流更新系统模式
  * 参    数：无
  * 返 回 值：无
  * 补    充：充电电流 ≥+0.2A -> CHARGE；≤-0.2A -> DISCHARGE；其余静置，
  *           静置连续 2h 转 SLEEP；休眠中遇到非静置电流自动退出
  */
void BmsState_Task200ms(void)
{
    int16_t current;

    current = g_bmsData.currentCs;

    if (current >= BMS_STATE_IDLE_THRESHOLD_CS)
    {
        g_bmsData.sysMode = BMS_MODE_CHARGE;
        s_idleTicks = 0UL;
    }
    else if (current <= -BMS_STATE_IDLE_THRESHOLD_CS)
    {
        g_bmsData.sysMode = BMS_MODE_DISCHARGE;
        s_idleTicks = 0UL;
    }
    else
    {
        if (g_bmsData.sysMode != BMS_MODE_SLEEP)
        {
            g_bmsData.sysMode = BMS_MODE_STANDBY;
            if (++s_idleTicks >= BMS_STATE_SLEEP_TICKS)
            {
                s_idleTicks = 0UL;
                g_bmsData.sysMode = BMS_MODE_SLEEP;
            }
        }
    }
}

/**
  * 功    能：进入船运模式并切断整板供电
  * 参    数：无
  * 返 回 值：无
  * 补    充：BQ 写序列失败也继续断电（与厂家 Power_Down 一致）
  */
void BmsState_EnterShip(void)
{
    (void)Bq76920_EnterShip();
    Gpio_SetPower(0U);
}
