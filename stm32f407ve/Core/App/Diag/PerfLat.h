/* PerfLat.h
 * 实时性自测：用 DWT 周期计数器测中断响应延迟与任务切换耗时（串口 perf 命令调用）。
 * 上下文：任务上下文调用；内部临时创建一个高优先级探针任务，测完立即删除，不常驻。
 */
#ifndef __PERF_LAT_H
#define __PERF_LAT_H

/**
  * 功    能：运行一次实时性测量并打印 [PERF] 结果（中断响应 + 任务切换）
  * 参    数：无
  * 返 回 值：无
  * 补    充：阻塞时间不到 1ms；依赖 DWT CYCCNT（会按需使能，不清零）；
  *            借用 TIM6_DAC_IRQn 的 NVIC 槽做软件触发中断源，TIM6 外设不使能
  */
void PerfLat_Run(void);

#endif /* __PERF_LAT_H */
