/* BmsMasterTask.c
 * 功    能：F407 作为 SLMC607 电池管理板（BMS）的 RS485 **主站**，周期读电池数据，并按需下发控制。
 *
 * 模块定位：Tasks 层只做**传输编排**，四件事——发请求、等一帧、取字节、交解析。
 *           协议字段布局/校验/单位换算全在 Bms/BmsProto.c（Bms_OnFrame / Bms_OnRegsFrame）；
 *           换 BMS 型号或改协议只动那一个文件，本任务不动。
 *
 * 数据流  ：RS485_Send(6 字节请求) → SLMC607 回 51 字节 → IDLE 中断唤醒本任务
 *           → 取走整帧 → Bms_OnFrame() 校验+解析+写 g_bmsData
 *           → GUI 电池页 / Modbus 寄存器 / MQTT 遥测 / 诊断页读同一份快照。
 *
 * 控制流  ：CommandTask 把 FUN=04 子命令投进 s_ctrlQueue → 本任务串行发送（BMS 无应答）
 *           → 30ms 后读 FUN=03 寄存器块确认 SYS_CTRL2 的 CHG_ON/DSG_ON → 写回 g_bmsData。
 *           另外每 25 轮（约 5s）也读一次 FUN=03，保持 MOS 状态与 BMS 实际一致。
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
#include "BmsProto.h"        /*协议契约：请求帧 + Bms_OnFrame/Bms_OnRegsFrame*/
#include "BmsMaster.h"       /*控制入口：BmsMaster_PostCtrl 投递 FUN=04 子命令*/
#include "comm_log.h"        /*485 通道登记：诊断页的链路健康与原始帧都靠它*/

#define BMS_MASTER_CTRL_Q_DEPTH   4U     /*控制队列深度：命令低频，4 条足够*/
#define BMS_MASTER_REGS_EVERY     25U    /*每 25 轮(约 5s)读一次 FUN=03 同步 MOS 状态*/
#define BMS_MASTER_CTRL_GAP_MS    30U    /*FUN=04 后留给 BMS 主循环执行的时间*/

/*接收帧缓冲放 static，不占任务栈*/
static uint8_t s_bmsFrame[BMS_PROTO_BUF_MAX];
/*控制命令队列：CommandTask 投、本任务取，保证 USART3 只有本任务收发*/
static osMessageQueueId_t s_ctrlQueue;

/**
  * 功    能：一次完整的「发请求 → 等完整帧 → 取字节入 s_bmsFrame」
  * 参    数：req        6 字节请求帧
  *            outLen     输出实际取到的字节数（超时或超出缓冲时用于打印排障）
  *            expectLen  期望的最小应答长度（FUN=02 为 51，FUN=03 为 17）
  *            timeoutMs  等待超时毫秒
  * 返 回 值：1=收到完整帧；0=超时或长度超过缓冲上限
  * 补    充：发送前清一次残留通知，避免上一轮迟到的 IDLE 提前唤醒本轮；
  *           空通知（自发 IDLE）继续等，不丢稍后到达的回包
  */
static uint8_t BmsMaster_Transact(const uint8_t *req, uint16_t *outLen,
                                  uint16_t expectLen, uint32_t timeoutMs)
{
    uint16_t cnt = 0U;
    uint16_t i;
    TickType_t tStart;
    TickType_t timeout;

    (void)xTaskNotifyWait(0U, 0U, NULL, 0U);
    RS485_Send(req, BMS_PROTO_REQ_LEN);
    CommLog_PushHex(1U, req, BMS_PROTO_REQ_LEN);   /*发方向入环：诊断页 485 tab 有帧可看*/
    tStart = xTaskGetTickCount();
    timeout = (TickType_t)pdMS_TO_TICKS(timeoutMs);

    for (;;)
    {
        TickType_t elapsed;

        cnt = RS485_RxCount();
        if ((cnt >= expectLen) && (cnt <= BMS_PROTO_BUF_MAX))
        {
            for (i = 0U; i < cnt; i++)
            {
                (void)RS485_ReadByte(&s_bmsFrame[i]);
            }
            /*收方向入环：CommLog_RxSeq 靠它统计"有没有回包"，拔线时诊断页
             *会看到 rx 0/s + idle 递增，而不是像只看总流量那样一直是 1/s*/
            CommLog_PushHex(0U, s_bmsFrame, cnt);
            *outLen = cnt;
            return 1U;
        }
        if (cnt > BMS_PROTO_BUF_MAX)
        {
            *outLen = cnt;
            return 0U;
        }

        elapsed = (TickType_t)(xTaskGetTickCount() - tStart);
        if (elapsed >= timeout)
        {
            break;
        }
        (void)xTaskNotifyWait(0U, 0U, NULL, (TickType_t)(timeout - elapsed));
    }

    *outLen = cnt;
    return 0U;
}

/**
  * 功    能：发送一条 FUN=04 控制命令并立即读 FUN=03 确认结果
  * 参    数：cmd  BMS_CTRL_* 子命令
  * 返 回 值：无
  * 补    充：FUN=04 协议本身无应答，只能靠 30ms 后回读 SYS_CTRL2 的 CHG_ON/DSG_ON
  *           判断命令是否生效；回读失败只打印，不影响下一轮轮询
  */
static void BmsMaster_HandleCtrl(uint8_t cmd)
{
    uint8_t  ctrlFrame[BMS_PROTO_REQ_LEN];
    uint16_t rxLen = 0U;

    BmsProto_BuildCtrlFrame(cmd, ctrlFrame);
    RS485_RxFlush();
    (void)xTaskNotifyWait(0U, 0U, NULL, 0U);
    RS485_Send(ctrlFrame, BMS_PROTO_REQ_LEN);
    CommLog_PushHex(1U, ctrlFrame, BMS_PROTO_REQ_LEN);
    UART_Printf("[BMS] ctrl=0x%02X sent\r\n", (unsigned)cmd);

    osDelay(pdMS_TO_TICKS(BMS_MASTER_CTRL_GAP_MS));
    if (cmd == BMS_CTRL_ENTER_SHIP)
    {
        /*船运命令会让 BMS 断电，回读必然超时，直接跳过避免误报"regs read fail"*/
        UART_Printf("[BMS] ship sent, skip regs readback (BMS powers off)\r\n");
        return;
    }
    if (BmsMaster_Transact(g_bmsRegsReqFrame, &rxLen, BMS_PROTO_REGS_RESP_LEN, 150UL) != 0U)
    {
        (void)Bms_OnRegsFrame(s_bmsFrame, rxLen, 1U);
    }
    else
    {
        UART_Printf("[BMS] regs read fail after ctrl, len=%u\r\n", (unsigned)rxLen);
        RS485_RxFlush();
    }
}

/**
  * 功    能：主站任务主体：控制命令优先 → 周期回读寄存器 → 轮询 FUN=02 数据
  * 参    数：argument  未使用
  * 返 回 值：无
  * 补    充：轮询周期 200ms，串口打印每 5 次轮询一次（1 秒 1 行）；
  *            FUN=04 控制命令优先于常规轮询，约每 5s 读一次 FUN=03 同步 MOS 状态；
  *            每次循环喂 WDT_TASK_MODBUS 心跳，替代 ModbusTask
  */
static void StartBmsMasterTask(void *argument)
{
    uint8_t printDiv = 0U;   /* 0=本次打印；1~4=跳过。200ms 轮询，5 次打印 1 次即 1 秒 1 行 */
    uint8_t regsDiv = 0U;    /* 0=本轮回读 FUN=03；其余递减，归零后再读 */

    (void)argument;

    RS485_Init();
    RS485_SetNotifyTask(xTaskGetCurrentTaskHandle());
    RS485_EnableIdleIT();

    UART_Printf("[BMS] RS485 master ok (USART3 PB10/PB11, %u-8-N-1)\r\n",
                (unsigned)RS485_BAUDRATE);

    for (;;)
    {
        uint8_t  cmd;
        uint16_t rxLen = 0U;
        uint8_t  printNow = (printDiv == 0U) ? 1U : 0U;
        uint8_t  gotFrame = 0U;

        /* 有待发控制命令：先发 FUN=04 并回读确认，再继续常规轮询 */
        if ((s_ctrlQueue != NULL)
            && (osMessageQueueGet(s_ctrlQueue, &cmd, NULL, 0U) == osOK))
        {
            BmsMaster_HandleCtrl(cmd);
            printNow = 1U;      /*控制后的下一帧数据打印一次，方便串口核对*/
        }

        /* 周期读 FUN=03 同步 MOS 状态：首轮立即读，之后约每 5s 一次 */
        if (regsDiv == 0U)
        {
            if (BmsMaster_Transact(g_bmsRegsReqFrame, &rxLen,
                                   BMS_PROTO_REGS_RESP_LEN, 150UL) != 0U)
            {
                (void)Bms_OnRegsFrame(s_bmsFrame, rxLen, printNow);
            }
            else
            {
                RS485_RxFlush();
            }
            regsDiv = BMS_MASTER_REGS_EVERY;
        }
        else
        {
            regsDiv--;
        }

        /* 常规轮询：读 FUN=02 全量数据 */
        gotFrame = BmsMaster_Transact(g_bmsReqFrame, &rxLen, BMS_PROTO_RESP_LEN, 150UL);
        if (gotFrame != 0U)
        {
            /*每帧都解析并发布；printNow 只决定要不要打串口，不影响数据刷新*/
            (void)Bms_OnFrame(s_bmsFrame, rxLen, printNow);
        }
        else
        {
            if (printNow != 0U)
            {
                if (rxLen > 0U)
                {
                    UART_Printf("[BMS] rx len=%u, drop\r\n", (unsigned)rxLen);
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
  * 功    能：投递一条 BMS FUN=04 控制命令（异步入队，不阻塞调用方）
  * 参    数：ctrlCmd  BMS_CTRL_* 子命令
  * 返 回 值：0=已入队；1=队列未创建或已满
  * 补    充：只允许 CommandTask 调用；USART3 仍由 BmsMasterTask 独占
  */
uint8_t BmsMaster_PostCtrl(uint8_t ctrlCmd)
{
    if (s_ctrlQueue == NULL)
    {
        return 1U;
    }
    return (osMessageQueuePut(s_ctrlQueue, &ctrlCmd, 0U, 0U) == osOK) ? 0U : 1U;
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

    if (s_ctrlQueue == NULL)
    {
        s_ctrlQueue = osMessageQueueNew(BMS_MASTER_CTRL_Q_DEPTH, sizeof(uint8_t), NULL);
    }
    (void)osThreadNew(StartBmsMasterTask, NULL, &attr);
}

#endif /* BMS_SOURCE_RS485 */
