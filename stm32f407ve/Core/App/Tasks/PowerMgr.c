/* PowerMgr.c
 * 自动息屏：30s 无操作关背光，触摸/按键唤醒，只动 PA15，不碰 ILI9341 显存。
 * 周期：GuiTask 正常分支每 5ms 调一次 PowerMgr_Process()，息屏后 50ms 轮询触摸。
 * 注意：tick 用无符号减法比较，uint32 溢出天然安全，不要改成绝对大小判断。
 */

#include "PowerMgr.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_LCD_ILI9341.h"
#include "usart.h"

/*最后一次用户活动的 tick，uint32 减法天然处理溢出*/
static volatile TickType_t s_lastActiveTick;

/*息屏标志：1=背光已关，0=正常显示*/
static volatile uint8_t    s_sleeping;

/*降亮标志：1=已降到 POWERMGR_DIM_PERCENT，0=全亮*/
static volatile uint8_t    s_dimmed;

/*息屏状态机：s_sleeping 0 正常显示 / 1 息屏；s_dimmed 记中间降亮档
 * 状态          含义         进入条件                          迁移                     超时
 * 0 正常全亮    背光 100%     上电 Init 或刚唤醒                无操作满 30s 进降亮       无
 * 1 降亮        背光 20%      30s 无操作                        再满 30s 进息屏；有活动回 0  无
 * 2 息屏        背光 0%       60s 无操作                        触摸/按键/命令唤醒回 0     无
 * 切换只发生在 GuiTask 上下文，故两个标志无需加锁。
 */

/**
  * 功    能：进息屏：关显示并关背光。省电主要靠背光（整板电流大头）
  * 参    数：无
  * 返 回 值：无
  */
static void enter_sleep(void)
{
    if (s_sleeping != 0U)
    {
        return;  /* 已息屏,避免重复操作 */
    }
    LCD_DisplayOff();
    s_sleeping = 1U;
    s_dimmed   = 0U;
    UART_Printf("[PWR] enter sleep (backlight off)\r\n");
}

/**
  * 功    能：退出息屏：重新点亮背光
  * 参    数：无
  * 返 回 值：无
  */
static void exit_sleep(void)
{
    if (s_sleeping == 0U)
    {
        return;  /* 未息屏 */
    }
    s_sleeping = 0U;
    s_dimmed   = 0U;
    s_lastActiveTick = xTaskGetTickCount();
    LCD_DisplayOn();
    UART_Printf("[PWR] exit sleep (backlight on)\r\n");
}

/**
  * 功    能：若当前处在降亮档，恢复到全亮（有人操作时调用）
  * 参    数：无
  * 返 回 值：无
  * 补    充：降亮不等于息屏，只调占空比，不动 ILI9341 的显示开关，无需重绘
  */
static void restore_bright(void)
{
    if (s_dimmed != 0U)
    {
        s_dimmed = 0U;
        LCD_BacklightSet(100U);
        UART_Printf("[PWR] back to 100%%\r\n");
    }
}

/**
  * 功    能：初始化自动息屏模块：清状态、记下起始时刻
  * 参    数：无
  * 返 回 值：无
  */
void PowerMgr_Init(void)
{
    /*必须在 GuiTask 进主循环前调用一次，否则 s_lastActiveTick=0 会立刻息屏*/
    s_lastActiveTick = xTaskGetTickCount();
    s_sleeping = 0U;
    s_dimmed   = 0U;
}

/**
  * 功    能：喂一次「有人在操作」的信号：按键、触摸、命令都该调它，把息屏倒计时重置
  * 参    数：无
  * 返 回 值：无
  * 补    充：[2026-12-02] 息屏中收到活动要顺手点亮（和 KeyTask 里调 Wakeup 等价），
  *            否则串口发命令时屏一直是黑的；降亮档同理恢复到全亮
  */
void PowerMgr_Feed(void)
{
    if (s_sleeping != 0U)
    {
        exit_sleep();
        return;
    }
    s_lastActiveTick = xTaskGetTickCount();
    restore_bright();
}

/**
  * 功    能：强制唤醒：正在息屏时点亮屏幕（比如息屏中收到触摸或远程命令）
  * 参    数：无
  * 返 回 值：无
  */
void PowerMgr_Wakeup(void)
{
    if (s_sleeping != 0U)
    {
        exit_sleep();
    }
    else
    {
        /* 未息屏时等价于刷新活动计时，降亮档则顺便恢复全亮 */
        PowerMgr_Feed();
    }
}

/**
  * 功    能：周期处理：30s 无操作降亮、60s 无操作息屏。各任务主循环里调一下即可
  * 参    数：无
  * 返 回 值：无
  */
void PowerMgr_Process(void)
{
    TickType_t now;
    uint32_t   idle;

    /*只在未息屏时查超时：息屏后靠触摸/按键唤醒*/
    if (s_sleeping != 0U)
    {
        return;
    }

    now  = xTaskGetTickCount();
    idle = (uint32_t)((now - s_lastActiveTick) * portTICK_PERIOD_MS);

    if (idle >= POWERMGR_OFF_TIMEOUT_MS)
    {
        enter_sleep();
    }
    else if ((idle >= POWERMGR_DIM_TIMEOUT_MS) && (s_dimmed == 0U))
    {
        s_dimmed = 1U;
        LCD_BacklightSet(POWERMGR_DIM_PERCENT);
        UART_Printf("[PWR] dim to %u%%\r\n", (unsigned)POWERMGR_DIM_PERCENT);
    }
}

/**
  * 功    能：问一下当前是不是息屏中。返回 1 息屏、0 正常显示
  * 参    数：无
  * 返 回 值：1=息屏中，0=正常显示
  */
uint8_t PowerMgr_IsSleeping(void)
{
    return s_sleeping;
}
