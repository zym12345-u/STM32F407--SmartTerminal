/* MonitorTask.c
 * 系统监控：每 500ms 检查全部任务心跳，全部在 3s 内更新才喂 IWDG，
 * 有任务卡死则打印最后心跳并停止喂狗，约 1s 后复位。
 */
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include <stdio.h>

#include "bsp_IWDG.h"
#include "bsp_bootflag.h"   /*OTA-2：系统健康跑起来后向 BootLoader 确认*/
#include "AlarmMgr.h"       /*报警判定：500ms 一次，与监控同周期*/
#include "usart.h"   /* UART_Printf */

#define MONITOR_INTERVAL_MS     500U    /*监控周期，单位 ms，本任务读*/
#define BOOT_CONFIRM_DELAY_MS   3000U   /*启动后健康运行 3s 才确认，避免刚初始化就盖章*/
#define BOOT_CONFIRM_RETRY_MAX  3U      /*EEPROM 写失败最多重试 3 次*/

/*启动确认状态：放静态区，MonitorTask 栈只有 1KB*/
static uint16_t s_bootElapsedMs;
static uint8_t  s_bootConfirmed;
static uint8_t  s_confirmRetry;

/**
  * 功    能：系统监控任务：每 500ms 查一遍所有任务的心跳，全部在 3s 内上报过才喂狗
  * 参    数：argument  未使用，任务参数
  * 返 回 值：无
  * 补    充：只要有任务卡住就不喂，让独立看门狗把整机复位
  *            它不检查自己 —— 自己都挂了就没人喂狗，正好由 IWDG 兜底
  */
void StartMonitorTask(void *argument)
{
    (void)argument;

    /*IWDG 超时约 1s，启动后无法关闭*/
    IWDG_Init();
    Alarm_Init();       /*报警状态清零；首帧 BMS 数据到达前按"链路离线"处理*/
    UART_Printf("[MON] IWDG started (timeout ~1s)\r\n");

    for (;;)
    {
        /*本任务不检查自己，自身卡死时没人喂狗，由 IWDG 复位*/
        Watchdog_Heartbeat(WDT_TASK_MONITOR);
        Alarm_Poll();       /*报警判定：链路/传感器/BMS 数值，周期与监控一致（500ms）*/

        if (Watchdog_CheckAllAlive())
        {
            /*OTA-2 启动确认：任务全部健康存活满 3s，才告诉 BootLoader“新固件能用”。
             * 确认失败只重试 3 次，避免 EEPROM 异常时每 500ms 无休止写*/
            if (s_bootConfirmed == 0U)
            {
                /*计时只在"所有任务都还在报心跳"的分支里累加：
                 *如果某个任务已经死了，说明这版固件本来就不健康，
                 *不能在这种状态下给 BootLoader 盖章，否则回滚机制等于失效*/
                if (s_bootElapsedMs < BOOT_CONFIRM_DELAY_MS)
                {
                    s_bootElapsedMs = (uint16_t)(s_bootElapsedMs + MONITOR_INTERVAL_MS);
                }
                /*满 3 秒才确认，且最多重试 3 次：
                 *3 秒是为了跳过"外设初始化阶段"——刚上电时 I2C/SPI/屏还没配好，
                 *这时候能跑不代表功能正常；3 次重试是防 EEPROM 偶发写失败时
                 *每 500ms 无休止地写（24C02 的寿命经不起这么磨）*/
                if ((s_bootElapsedMs >= BOOT_CONFIRM_DELAY_MS) &&
                    (s_confirmRetry < BOOT_CONFIRM_RETRY_MAX))
                {
                    uint8_t r = BootFlag_ConfirmBoot();

                    /*返回值三态：0=读写失败(要重试)、1=没有待确认状态(普通启动)、
                     *2=确认成功。1 和 2 都算"这件事结束了"，不能只认 2——
                     *否则普通启动（绝大多数）会一直重试到上限，白白多读几次 EEPROM*/
                    if (r != 0U)
                    {
                        s_bootConfirmed = 1U;
                        if (r == 2U)
                        {
                            UART_Printf("[MON] boot confirmed\r\n");
                        }
                    }
                    else
                    {
                        s_confirmRetry++;
                    }
                }
            }

            IWDG_Refresh();                /*全部存活才喂狗*/
        }
        else
        {
            /*有任务卡死：打印诊断，不喂狗，等 IWDG 复位*/
            /*报告先拼进缓冲再一次发出，避免多任务日志穿插打散*/
            uint8_t i;
            char    beats[320] = {0};
            int     p = 0;
            /*snprintf 返回应写长度，p 可能超出缓冲；循环须卡剩余空间，否则无符号下溢写爆栈*/
            for (i = 0U; (i < WDT_TASK_MAX) && (p < (int)sizeof(beats) - 28); i++)
            {
                p += snprintf(&beats[p], sizeof(beats) - (size_t)p,
                              "  task[%u]=%lu\r\n", (unsigned)i,
                              (unsigned long)Watchdog_GetLastBeat((WDT_TaskId_t)i));
            }
            UART_Printf("[MON] task stuck! last beats:\r\n%s", beats);
            /*不喂狗，约 1s 后复位*/
        }

        (void)osDelay(MONITOR_INTERVAL_MS);
    }
}

/**
  * 功    能：创建系统监控任务，由 freertos.c 启动时调一次。句柄不保存
  * 参    数：无
  * 返 回 值：无，句柄不保存
  */
void MonitorTask_Create(void)
{
    const osThreadAttr_t attr = {
        .name       = "MonitorTask",
        .stack_size = 224 * 4,   /*[2026-11-27 实测] 1024→896 字节，最低水位 125 字(500B 空闲)，beats[320] 在栈上*/
        .priority   = (osPriority_t)osPriorityHigh,   /*高优先级，保证监控及时*/
    };
    (void)osThreadNew(StartMonitorTask, NULL, &attr);
}
