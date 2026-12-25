/* PerfLat.c
 * 实时性自测（不依赖示波器/逻辑分析仪，纯软件 + DWT）：
 *   1) 中断响应：NVIC 软件挂起 TIM6_DAC_IRQn（优先级 5），handler 第一条语句读 CYCCNT，
 *      与挂起前的时间戳相减；8 次采样取 min/avg/max。TIM6 外设不使能，只借 NVIC 槽与向量名。
 *   2) 任务切换：临时建优先级 42 的探针任务（高于 CommandTask 的 41）等任务通知；
 *      CommandTask 记时 → xTaskNotifyGive → taskYIELD，探针被调度后第一行记 CYCCNT（切出耗时），
 *      随后探针重新阻塞、控制权切回 CommandTask 得往返耗时；测完 osThreadTerminate 删掉探针。
 * 调用方：CommandTask 的 perf 命令。结果填《中断与任务优先级表》与资源预算表。
 * 上下文：任务上下文调用；调试完成后可删除本模块与 perf 命令，不影响业务。
 */
#include "PerfLat.h"

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"

#include "usart.h"

#define PERF_SAMPLES       8U
#define PERF_PROBE_STACK   384U
/* 探针优先级 42 = osPriorityHigh+2：高于 CommandTask(osPriorityHigh1=41)，才能一 yield 就抢占 */
#define PERF_PROBE_PRIO    ((osPriority_t)(osPriorityHigh + 2))

static volatile uint32_t s_isrTrig;
static volatile uint32_t s_isrCycles;
static volatile uint8_t  s_isrDone;

static volatile uint32_t s_swTrig;
static volatile uint32_t s_swOutCycles;

/**
  * 功    能：按需使能 DWT 周期计数器（不清零，避免打乱其他模块/运行统计的时基）
  * 参    数：无
  * 返 回 值：无
  */
static void Perf_EnableDwt(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

/**
  * 功    能：TIM6/DAC 中断入口（只由 perf 的 NVIC 软件挂起触发，外设未使能）
  * 参    数：无
  * 返 回 值：无
  * 补    充：强符号覆盖启动文件的 weak 默认死循环；第一条语句读 CYCCNT 记响应时间
  */
void TIM6_DAC_IRQHandler(void)
{
    s_isrCycles = DWT->CYCCNT - s_isrTrig;
    s_isrDone = 1U;
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
}

/**
  * 功    能：探针任务：阻塞等任务通知，一被唤醒就记下距触发过了多少周期
  * 参    数：argument  未使用
  * 返 回 值：无，不返回（由 PerfLat_Run 的 osThreadTerminate 删除）
  */
static void Perf_ProbeTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        s_swOutCycles = DWT->CYCCNT - s_swTrig;
    }
}

/**
  * 功    能：打印一行统计：cycles 与换算后的纳秒
  * 参    数：name  项目名；minC/avgC/maxC  周期数；n  样本数
  * 返 回 值：无
  */
static void Perf_PrintStat(const char *name, uint32_t minC, uint32_t avgC,
                           uint32_t maxC, uint32_t n)
{
    uint32_t cycPerUs = SystemCoreClock / 1000000UL;

    if (cycPerUs == 0UL)
    {
        cycPerUs = 1UL;
    }
    UART_Printf("[PERF] %s: min=%lu avg=%lu max=%lu cycles (%lu/%lu/%lu ns, %lu samples @ %lu MHz)\r\n",
                name,
                (unsigned long)minC, (unsigned long)avgC, (unsigned long)maxC,
                (unsigned long)((minC * 1000UL) / cycPerUs),
                (unsigned long)((avgC * 1000UL) / cycPerUs),
                (unsigned long)((maxC * 1000UL) / cycPerUs),
                (unsigned long)n,
                (unsigned long)(SystemCoreClock / 1000000UL));
}

void PerfLat_Run(void)
{
    static const osThreadAttr_t probeAttr = {
        .name = "LatProbe",
        .stack_size = PERF_PROBE_STACK,
        .priority = PERF_PROBE_PRIO,
    };
    uint8_t  i;
    uint32_t c;
    uint32_t minC;
    uint32_t maxC;
    uint32_t sumC;
    uint32_t valid = 0U;
    uint32_t outC;
    uint32_t rtC;
    uint32_t rtMin;
    uint32_t rtMax;
    uint32_t rtSum;
    osThreadId_t probe;

    Perf_EnableDwt();

    /* ---- 1. 中断响应：TIM6_DAC_IRQn 软件挂起 ---- */
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    minC = 0xFFFFFFFFUL;
    maxC = 0UL;
    sumC = 0UL;
    for (i = 0U; i < PERF_SAMPLES; i++)
    {
        uint32_t guard = 100000UL;

        s_isrDone = 0U;
        s_isrTrig = DWT->CYCCNT;
        NVIC_SetPendingIRQ(TIM6_DAC_IRQn);
        while ((s_isrDone == 0U) && (guard > 0UL))
        {
            guard--;
        }
        if (s_isrDone != 0U)
        {
            c = s_isrCycles;
            if (c < minC)
            {
                minC = c;
            }
            if (c > maxC)
            {
                maxC = c;
            }
            sumC += c;
            valid++;
        }
    }
    if (valid > 0U)
    {
        Perf_PrintStat("isr latency", minC, sumC / valid, maxC, valid);
    }
    else
    {
        UART_Printf("[PERF] isr latency: TIMEOUT (TIM6_DAC_IRQn not entered)\r\n");
    }
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);

    /* ---- 2. 任务切换：探针任务 + 任务通知 + taskYIELD ---- */
    probe = osThreadNew(Perf_ProbeTask, NULL, &probeAttr);
    if (probe == NULL)
    {
        UART_Printf("[PERF] task switch: probe create FAIL\r\n");
        return;
    }

    rtMin = 0xFFFFFFFFUL;
    rtMax = 0UL;
    rtSum = 0UL;
    minC = 0xFFFFFFFFUL;
    maxC = 0UL;
    sumC = 0UL;
    valid = 0U;
    for (i = 0U; i < PERF_SAMPLES; i++)
    {
        s_swTrig = DWT->CYCCNT;
        (void)xTaskNotifyGive((TaskHandle_t)probe);
        taskYIELD();                        /* 探针优先级更高：立刻切过去，它记完时间再阻塞回来 */
        outC = s_swOutCycles;               /* 高→低任务：从触发到探针拿到 CPU 的周期数 */
        rtC = DWT->CYCCNT - s_swTrig;       /* 往返：切出 + 探针记时 + 切回 */

        if (outC < minC)
        {
            minC = outC;
        }
        if (outC > maxC)
        {
            maxC = outC;
        }
        sumC += outC;
        if (rtC < rtMin)
        {
            rtMin = rtC;
        }
        if (rtC > rtMax)
        {
            rtMax = rtC;
        }
        rtSum += rtC;
        valid++;
    }
    (void)osThreadTerminate(probe);

    if (valid > 0U)
    {
        Perf_PrintStat("task switch (yield->run)", minC, sumC / valid, maxC, valid);
        Perf_PrintStat("task switch roundtrip", rtMin, rtSum / valid, rtMax, valid);
    }
    else
    {
        UART_Printf("[PERF] task switch: no samples\r\n");
    }
}
