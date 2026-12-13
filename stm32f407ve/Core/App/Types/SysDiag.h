/* SysDiag.h
 * 系统级诊断数据的共享契约：上电复位原因。
 *
 * 写者：freertos.c 的 MX_FREERTOS_Init()，读 RCC->CSR 后写一次，随即清标志；
 * 读者：GUI 诊断页（GuiDiagScreen）等。单写（仅启动阶段）多读，volatile 足够，不需要锁。
 *
 * 为什么不在 GUI 里直接读 RCC 标志：MX_FREERTOS_Init 读完就 __HAL_RCC_CLEAR_RESET_FLAGS()，
 * 之后 RCC->CSR 全为 0，再读只会得到"上电复位"这个假答案。所以必须在清标志前落到变量里。
 */
#ifndef __SYS_DIAG_H
#define __SYS_DIAG_H

#include <stdint.h>

/* 复位原因编码，一一对应 RCC->CSR 的五个标志位（判断优先级 IWDG > WWDG > SFTRST > LPWR） */
typedef enum
{
    SYS_RST_POR = 0,   /* 上电复位 / NRST 引脚复位 */
    SYS_RST_IWDG,      /* 独立看门狗复位 */
    SYS_RST_WWDG,      /* 窗口看门狗复位 */
    SYS_RST_SOFT,      /* 软件复位（Keil 烧录、NVIC_SystemReset） */
    SYS_RST_LPWR       /* 低功耗管理复位 */
} SysResetCause_t;

extern volatile uint8_t g_sysResetCause;   /* SysResetCause_t 值；定义在 freertos.c */

#endif /* __SYS_DIAG_H */
