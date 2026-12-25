/* Filter.h
 * 采样滤波：3 点中值 + 一阶低通（α = 1/4，Q8 定点），用于温度等慢变整数通道。
 * 调用方：BmsSim（仿真温度）、BmsProto（真板温度）；纯计算、无锁，任务上下文调用。
 */
#ifndef __FILTER_H
#define __FILTER_H

#include <stdint.h>

/* 3 样本滑动窗口 + Q8 一阶低通（α=1/4：每拍只走剩余误差的四分之一） */
typedef struct
{
    int32_t win[3];     /* 最近 3 次输入，单位同调用方（BMS 温度为 0.1℃） */
    int32_t yQ8;        /* 滤波输出 ×256，保留小数避免小步长被整数截断 */
    uint8_t idx;        /* 窗口下一个写入位置 0~2 */
    uint8_t primed;     /* 1=已初始化；0=首次 Update 直接用首样本装载 */
} MedianIir_t;

/**
  * 功    能：用初始值装载滤波器（3 个窗口样本与滤波输出都等于 initValue）
  * 参    数：f  滤波器实例，NULL 时忽略；initValue  初始值（同调用方单位）
  * 返 回 值：无
  * 补    充：让上电第一拍输出就等于初值，不会出现从 0 爬升的假阶跃
  */
void Filter_Init(MedianIir_t *f, int32_t initValue);

/**
  * 功    能：送入 1 个新样本，返回滤波后的整数结果
  * 参    数：f  滤波器实例（NULL 时原样返回 x）；x  新样本
  * 返 回 值：3 点中值 → 一阶低通后的输出（四舍五入到整数）
  * 补    充：首次调用（未 Init）直接用 x 装载并返回 x；单次尖峰会先被中值挡掉
  */
int32_t Filter_Update(MedianIir_t *f, int32_t x);

#endif /* __FILTER_H */
