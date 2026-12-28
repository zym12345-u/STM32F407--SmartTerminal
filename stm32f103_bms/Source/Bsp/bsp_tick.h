/* bsp_tick.h
 * 1ms 系统节拍：TIM1 更新中断累加毫秒计数，主循环用它做非阻塞周期调度。
 * 硬件：TIM1 时钟 72MHz，Prescaler=9、Period=7199 -> 72000000/10/7200 = 1kHz。
 * 上下文：TIM1_UP_IRQHandler 只做计数与清标志；主循环调用 Tick_Ms 读取。
 */
#ifndef __BSP_TICK_H
#define __BSP_TICK_H

#include "stm32f10x.h"

/**
  * 功    能：初始化 TIM1 为 1ms 更新中断并启动计数
  * 参    数：无
  * 返 回 值：无
  * 补    充：在 NVIC 分组配置之后调用；中断抢占优先级 1、子优先级 0
  */
void Tick_Init(void);

/**
  * 功    能：读取上电以来的毫秒计数
  * 参    数：无
  * 返 回 值：毫秒数，32 位自然回绕（约 49.7 天）
  * 补    充：Cortex-M3 读 32 位对齐变量是原子的，主循环可直接读
  */
uint32_t Tick_Ms(void);

#endif /* __BSP_TICK_H */
