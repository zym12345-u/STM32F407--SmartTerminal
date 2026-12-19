/* 主机侧单测桩：osDelay / osKernelGetState 由测试实现 */
#ifndef STUB_24C02_CMSIS_OS2_H
#define STUB_24C02_CMSIS_OS2_H

#include <stdint.h>

typedef enum
{
    osKernelInactive = 0,
    osKernelReady,
    osKernelRunning
} osKernelState_t;

osKernelState_t osKernelGetState(void);
int osDelay(uint32_t ticks);

#endif
