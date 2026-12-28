/* bsp_delay.c
 * 阻塞延时实现：SysTick 计数到 0 置 COUNTFLAG，轮询该标志后关闭计数器。
 * 上下文：仅主循环 / 初始化阶段调用；SysTick 不产生中断，不与 TIM1 节拍冲突。
 * 注意：延时期间 CPU 被占住，不要在需要响应 485 的路径里用长延时。
 */
#include "bsp_delay.h"

static uint8_t  s_facUs = 0U;      /* 每微秒 SysTick 计数（HCLK/8 下 72MHz 为 9） */
static uint16_t s_facMs = 0U;      /* 每毫秒 SysTick 计数 */

/**
  * 功    能：初始化 SysTick 延时倍率，时钟源选 HCLK/8
  * 参    数：无
  * 返 回 值：无
  * 补    充：调用前 SystemInit 已把系统时钟配到 72MHz，SystemCoreClock 即当前主频
  */
void Delay_Init(void)
{
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    s_facUs = (uint8_t)(SystemCoreClock / 8000000UL);
    s_facMs = (uint16_t)((uint32_t)s_facUs * 1000UL);
}

/**
  * 功    能：装载 SysTick 并忙等其倒数到 0
  * 参    数：load  装载值，必须小于 2^24
  * 返 回 值：无
  * 补    充：用 COUNTFLAG 判完成，读完 CTRL 自动清标志
  */
static void Delay_WaitTicks(uint32_t load)
{
    uint32_t ctrl;

    SysTick->LOAD = load;
    SysTick->VAL = 0UL;
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
    do
    {
        ctrl = SysTick->CTRL;
    } while (((ctrl & SysTick_CTRL_ENABLE_Msk) != 0UL)
             && ((ctrl & SysTick_CTRL_COUNTFLAG_Msk) == 0UL));
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->VAL = 0UL;
}

/**
  * 功    能：忙等指定微秒数
  * 参    数：us  微秒数，0 直接返回
  * 返 回 值：无
  * 补    充：load 超过 24 位会截断，调用方保证 us 在合理范围
  */
void Delay_Us(uint32_t us)
{
    if (us == 0UL)
    {
        return;
    }
    Delay_WaitTicks(us * (uint32_t)s_facUs);
}

/**
  * 功    能：忙等指定毫秒数
  * 参    数：ms  毫秒数，0 直接返回
  * 返 回 值：无
  * 补    充：72MHz 下 24 位计数上限约 1864ms，超出会被截断
  */
void Delay_Ms(uint16_t ms)
{
    if (ms == 0U)
    {
        return;
    }
    Delay_WaitTicks((uint32_t)ms * (uint32_t)s_facMs);
}
