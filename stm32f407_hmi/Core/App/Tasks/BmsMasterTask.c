/* BmsMasterTask.c
 * 功    能：F407 作为 SLMC607 电池管理板（BMS）的 RS485 **主站**，周期读电池数据。
 *
 * 模块定位：Tasks 层只做**传输编排**，四件事——发请求、等一帧、取字节、交解析。
 *           协议字段布局/校验/单位换算全在 Bms/BmsProto.c（Bms_OnFrame）；
 *           换 BMS 型号或改协议只动那一个文件，本任务不动。
 *
 * 数据流  ：RS485_Send(6 字节请求) → SLMC607 回 51 字节 → IDLE 中断唤醒本任务
 *           → 取走整帧 → Bms_OnFrame() 校验+解析+写 g_bmsData
 *           → GUI 电池页 / Modbus 寄存器 / MQTT 遥测 / 诊断页读同一份快照。
 *
 * 术    语：IDLE 中断=串口空闲中断，一帧发完线路静默即触发，用它一次取走整帧，
 *           比「按字节收+超时判断帧尾」可靠。
 *
 * 调用约束：本任务与 ModbusTask 共用 USART3（RS485 总线），**二者只能二选一**，
 *           由 bsp_RS485.h 的 BMS_SOURCE_RS485 编译开关决定，绝不能同时建两个任务——
 *           同一总线上主从同时发会撞车。任务栈 1280B，帧缓冲放 static 不占栈。
 *
 * [2026-12-09] 协议解析搬去 Bms/BmsProto.c 时顺带修了一个隐藏 bug：
 *              原来 BmsMaster_PrintFrame 被 printNow 1/5 抽稀，而"发布 g_bmsData"写在
 *              它里面，等于数据也只按 1Hz 更新。现在 Bms_OnFrame 每帧都调，
 *              verbose 只控打印，数据按轮询节奏（5Hz）刷新。
 */
#include "bsp_RS485.h"

#if BMS_SOURCE_RS485

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "usart.h"
#include "bsp_IWDG.h"
#include "BmsProto.h"        /*协议契约：请求帧 + Bms_OnFrame*/
#include "comm_log.h"        /*485 通道登记：诊断页的链路健康与原始帧都靠它*/

/*接收帧缓冲放 static，不占任务栈*/
static uint8_t s_bmsFrame[BMS_PROTO_BUF_MAX];

/**
  * 功    能：主站任务主体：发请求 -> 等 IDLE -> 取帧 -> 交 Bms_OnFrame
  * 参    数：argument  未使用
  * 返 回 值：无
  * 补    充：轮询周期 200ms，串口打印每 5 次轮询一次（1 秒 1 行）；
  *            每次循环喂 WDT_TASK_MODBUS 心跳，替代 ModbusTask
  */
static void StartBmsMasterTask(void *argument)
{
    uint8_t printDiv = 0U;   /* 0=本次打印；1~4=跳过。200ms 轮询，5 次打印 1 次即 1 秒 1 行 */

    (void)argument;

    RS485_Init();
    RS485_SetNotifyTask(xTaskGetCurrentTaskHandle());
    RS485_EnableIdleIT();

    UART_Printf("[BMS] RS485 master ok (USART3 PB10/PB11, %u-8-N-1)\r\n",
                (unsigned)RS485_BAUDRATE);

    for (;;)
    {
        uint16_t cnt = 0U;
        uint16_t i;
        uint8_t  printNow = (printDiv == 0U) ? 1U : 0U;
        uint8_t  gotFrame = 0U;
        TickType_t tStart;

        /* 清掉上一轮残留的 IDLE 通知，避免睡眠期间到达的回包把本轮提前唤醒 */
        (void)xTaskNotifyWait(0U, 0U, NULL, 0U);

        RS485_Send(g_bmsReqFrame, BMS_PROTO_REQ_LEN);
        CommLog_PushHex(1U, g_bmsReqFrame, BMS_PROTO_REQ_LEN);   /*发方向入环：诊断页 485 tab 有帧可看*/
        tStart = xTaskGetTickCount();

        /* 150ms 窗口内等到完整 51 字节：空通知（自发 IDLE）继续等，避免提前醒来丢弃稍后的回包 */
        for (;;)
        {
            uint32_t elapsedMs;
            uint32_t waitMs;

            cnt = RS485_RxCount();
            if ((cnt >= BMS_PROTO_RESP_LEN) && (cnt <= BMS_PROTO_BUF_MAX))
            {
                for (i = 0U; i < cnt; i++)
                {
                    (void)RS485_ReadByte(&s_bmsFrame[i]);
                }
                /*收方向入环：CommLog_RxSeq 靠它统计"有没有回包"，拔线时诊断页
                 *会看到 rx 0/s + idle 递增，而不是像只看总流量那样一直是 1/s*/
                CommLog_PushHex(0U, s_bmsFrame, cnt);

                /*每帧都解析并发布；printNow 只决定要不要打串口，不影响数据刷新*/
                (void)Bms_OnFrame(s_bmsFrame, cnt, printNow);
                gotFrame = 1U;
                break;
            }
            if (cnt > BMS_PROTO_BUF_MAX)
            {
                break;      /*超过接收缓冲上限，按噪声整帧丢弃*/
            }

            elapsedMs = (uint32_t)(xTaskGetTickCount() - tStart);
            if (elapsedMs >= (uint32_t)pdMS_TO_TICKS(150U))
            {
                break;
            }
            waitMs = (uint32_t)pdMS_TO_TICKS(150U) - elapsedMs;
            (void)xTaskNotifyWait(0U, 0U, NULL, (TickType_t)waitMs);
        }

        if (gotFrame == 0U)
        {
            if (printNow != 0U)
            {
                if (cnt > 0U)
                {
                    UART_Printf("[BMS] rx len=%u, drop\r\n", (unsigned)cnt);
                }
                else
                {
                    UART_Printf("[BMS] timeout\r\n");
                }
            }
            RS485_RxFlush();
        }

        printDiv = (uint8_t)((printDiv + 1U) % 5U);
        Watchdog_Heartbeat(WDT_TASK_MODBUS);
        osDelay(pdMS_TO_TICKS(200U));
    }
}

/**
  * 功    能：创建 BMS RS485 主站任务
  * 参    数：无
  * 返 回 值：无
  */
void BmsMasterTask_Create(void)
{
    const osThreadAttr_t attr = {
        .name = "BmsMasterTask",
        .stack_size = 1280U,          /* 字节；帧缓冲 static，栈只用局部变量 */
        .priority = (osPriority_t)osPriorityNormal,
    };
    (void)osThreadNew(StartBmsMasterTask, NULL, &attr);
}

#endif /* BMS_SOURCE_RS485 */
