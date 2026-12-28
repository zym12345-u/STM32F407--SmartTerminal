/* bsp_tick.c
 * TIM1 1ms 系统节拍实现：只累加毫秒计数，不做任何业务处理。
 * 上下文：TIM1_UP_IRQHandler 为中断上下文，只写 s_ms；主循环只读 s_ms。
 * 注意：不要在该中断里调用 I2C/串口/延时，避免拉长中断。
 */
#include "bsp_tick.h"

static volatile uint32_t s_ms = 0UL;

/**
  * 功    能：配置 TIM1 产生 1kHz 更新中断并启动
  * 参    数：无
  * 返 回 值：无
  * 补    充：周期 = (arr+1)*(psc+1)/72MHz = 7200*10/72MHz = 1ms
  */
void Tick_Init(void)
{
    TIM_TimeBaseInitTypeDef tim;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    tim.TIM_Period = 7199U;
    tim.TIM_Prescaler = 9U;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM1, &tim);

    TIM_ClearFlag(TIM1, TIM_FLAG_Update);
    TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    nvic.NVIC_IRQChannel = TIM1_UP_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(TIM1, ENABLE);
}

/**
  * 功    能：TIM1 更新中断：毫秒计数 +1
  * 参    数：无
  * 返 回 值：无
  * 补    充：中断上下文，只清标志并累加
  */
void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
        s_ms++;
    }
}

/**
  * 功    能：读取毫秒计数
  * 参    数：无
  * 返 回 值：当前毫秒计数
  * 补    充：无
  */
uint32_t Tick_Ms(void)
{
    return s_ms;
}
