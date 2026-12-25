/* Filter.c
 * 3 点中值 + 一阶低通（α=1/4，Q8 定点）。
 * 背景：NTC 单次毛刺先被 3 点中值挡住，再用一阶低通把阶跃平滑；纯整数实现不用浮点。
 * 调用方：BmsSim / BmsProto 的温度通道；单通道状态约 24B，不建任务、不占堆。
 * 上下文：任务上下文调用；无共享状态（结构体由调用方持有），ISR 不调用。
 */
#include "Filter.h"

#include <stddef.h>

/* 3 数取中值：分支树列举 3 种排序关系，避免无用的交换赋值 */
static int32_t Filter_Median3(const int32_t *w)
{
    int32_t a = w[0];
    int32_t b = w[1];
    int32_t c = w[2];

    if (a > b)
    {
        if (b > c)
        {
            return b;                   /* c < b < a */
        }
        return (a > c) ? c : a;         /* b <= c：c 居中或 a 居中 */
    }
    if (a > c)
    {
        return a;                       /* c < a <= b */
    }
    return (b > c) ? c : b;             /* a <= c：c 居中或 b 居中 */
}

void Filter_Init(MedianIir_t *f, int32_t initValue)
{
    if (f == NULL)
    {
        return;
    }
    f->win[0] = initValue;
    f->win[1] = initValue;
    f->win[2] = initValue;
    f->yQ8 = initValue * 256;
    f->idx = 0U;
    f->primed = 1U;
}

int32_t Filter_Update(MedianIir_t *f, int32_t x)
{
    int32_t med;
    int32_t diff;

    if (f == NULL)
    {
        return x;
    }
    if (f->primed == 0U)
    {
        f->win[0] = x;
        f->win[1] = x;
        f->win[2] = x;
        f->yQ8 = x * 256;
        f->idx = 0U;
        f->primed = 1U;
        return x;
    }

    f->win[f->idx] = x;
    f->idx = (uint8_t)((f->idx + 1U) % 3U);
    med = Filter_Median3(f->win);

    /* 一阶低通：y += (x_med - y) / 4；Q8 定点保留小数，除法误差 < 1/256 单位 */
    diff = med * 256 - f->yQ8;
    f->yQ8 += diff / 4;

    if (f->yQ8 >= 0)
    {
        return (f->yQ8 + 128) / 256;
    }
    return (f->yQ8 - 128) / 256;
}
