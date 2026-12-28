/* bsp_delay.h
 * 阻塞延时：用 SysTick 做微秒/毫秒级忙等，不依赖中断。
 * 注意：Delay_Init 必须在首次调用 Delay_Us / Delay_Ms 之前执行。
 *       本工程不使用 SysTick 中断，TIM1 负责 1ms 系统节拍。
 */
#ifndef __BSP_DELAY_H
#define __BSP_DELAY_H

#include "stm32f10x.h"

/**
  * 功    能：按 SystemCoreClock 计算延时倍率，配置 SysTick 时钟为 HCLK/8
  * 参    数：无
  * 返 回 值：无
  * 补    充：只在 main 开头调用一次；之后 Delay_Us / Delay_Ms 直接使用 SysTick
  */
void Delay_Init(void);

/**
  * 功    能：忙等指定微秒数
  * 参    数：us  微秒数，0 立即返回；受 SysTick 24 位计数上限约束
  * 返 回 值：无
  * 补    充：轮询 COUNTFLAG 等计数到 0；仅在任务上下文调用
  */
void Delay_Us(uint32_t us);

/**
  * 功    能：忙等指定毫秒数
  * 参    数：ms  毫秒数，72MHz 下最大约 1864ms
  * 返 回 值：无
  * 补    充：内部一次装载 SysTick，不拆分；仅用于上电唤醒等长延时
  */
void Delay_Ms(uint16_t ms);

#endif /* __BSP_DELAY_H */
