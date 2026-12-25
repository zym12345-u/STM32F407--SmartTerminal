/* AlarmEvent.c
 * 报警事件落盘实现：把置位(SET)/清除(CLR)/确认(ACK)事件写成 0:/ALM.CSV。
 *
 * 设计取舍（与 bsp_History / bsp_LogFile 同一套路）：
 *   1. 事件源在 MonitorTask（置位/清除）和 GUI/Modbus（确认），写卡只能在 SdCardTask，
 *      中间用 16 深队列串起来：投递方只做一次内存拷贝，绝不阻塞。
 *   2. 队列满或未初始化就丢弃并计数，不反压报警逻辑；报警本身仍经 UART_Printf 落 LOG.TXT。
 *   3. 每条事件写后立即 flush：报警事件是低频事件（500ms 轮询才可能产生），
 *      掉电不丢比省磨损更重要。
 *   4. 文件到 64KB 滚动到 ALM.OLD，只保留一份备份。
 *   5. 无卡时降级到黑洞后端（与 History/LogFile 一致），串口明确说明事件被丢弃。
 *
 * CSV 列：time（已对时写日期时间，未对时写 "-"）、up_s、event、code、active、unack、lv、dtc
 *   code   本次事件受影响的报警位掩码（SET/CLR/ACK 都可能是多位）
 *   active 事件提交后的活动报警位图
 *   unack  事件提交后的未确认位图
 *   lv     事件提交后的最高等级（0=无 1=告警 2=严重）
 *   dtc    事件提交后主 DTC（Alarm_PrimaryDtc(active)，0=无）
 */
#include "AlarmEvent.h"

#include "ff.h"
#include "StorSink_Sd.h"
#include "StorSink_Null.h"
#include "bsp_SDCard.h"
#include "AlarmMgr.h"
#include "ClockData.h"
#include "cmsis_os2.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

#define AEVT_PATH         "0:/ALM.CSV"
#define AEVT_OLD_PATH     "0:/ALM.OLD"
#define AEVT_MAX_BYTES    65536UL
#define AEVT_QUEUE_LEN    16U       /* 16 条可吸收约 8s 突发，写卡 20ms 一轮足够排空 */
#define AEVT_LINE_MAX     128U
#define AEVT_BATCH_MAX    8U        /* 单次 TaskRun 最多写 8 条，别长时间占住 SdCardTask */

typedef struct
{
    uint8_t  evt;       /* ALM_EVT_* */
    uint8_t  lv;        /* AlarmLevel_t */
    uint16_t code;      /* 受影响的报警位掩码 */
    uint16_t active;    /* 事件后的活动报警 */
    uint16_t unack;     /* 事件后的未确认报警 */
    uint32_t upMs;      /* 事件发生时的 uptime 毫秒 */
} AlarmEvtItem_t;

static osMessageQueueId_t s_queue;
static StorSinkSd_t   s_sd;         /* SD 记录后端实例；FIL 随实例常驻，不能放栈 */
static StorSinkNull_t s_null;       /* 无卡降级实例；只计数，不缓存 */
static uint8_t  s_nullActive;
static uint8_t  s_sinkReady;
static uint8_t  s_open;
static uint32_t s_dropCount;

static const char AEVT_HEADER[] = "time,up_s,event,code,active,unack,lv,dtc\r\n";

/**
  * 功    能：事件类型转 CSV 里的短名
  * 参    数：evt  ALM_EVT_*
  * 返 回 值：静态字符串，未知类型返回 "?"
  */
static const char *AlarmEvent_Name(uint8_t evt)
{
    switch (evt)
    {
        case ALM_EVT_SET: return "SET";
        case ALM_EVT_CLR: return "CLR";
        case ALM_EVT_ACK: return "ACK";
        default:          return "?";
    }
}

/**
  * 功    能：初始化 SD 后端实例并绑定 EVT 角色
  * 参    数：无
  * 返 回 值：无
  * 补    充：只执行一次；与 LOG/HIST 各持一个实例，三个文件才能同时打开
  */
static void AlarmEvent_SinkInit(void)
{
    if (s_sinkReady != 0U)
    {
        return;
    }
    StorSinkSd_Init(&s_sd, "sd");
    Storage_Bind(STOR_ROLE_EVENT, &s_sd.sink);
    s_sinkReady = 1U;
}

/**
  * 功    能：把 EVT 角色降级到黑洞后端
  * 参    数：无
  * 返 回 值：无
  * 补    充：只在初始化阶段调用；运行期不切换，避免和写任务抢句柄
  */
static void AlarmEvent_DegradeToNull(void)
{
    if (s_nullActive != 0U)
    {
        return;
    }
    StorSinkNull_Init(&s_null, "null");
    Storage_Bind(STOR_ROLE_EVENT, &s_null.sink);
    s_nullActive = 1U;
}

/**
  * 功    能：打开 CSV，文件为空时先写表头，并把写指针移到末尾
  * 参    数：无
  * 返 回 值：1=成功，0=失败
  */
static uint8_t AlarmEvent_Open(void)
{
    const StorSink_t *sink = Storage_Get(STOR_ROLE_EVENT);

    if (sink == NULL)
    {
        return 0U;
    }

    /* append=1：打开后适配器已经定位到末尾，不用再手动 lseek */
    if (sink->open(sink, AEVT_PATH, 1U) != STOR_OK)
    {
        return 0U;
    }

    if (sink->size(sink) == 0U)
    {
        if (sink->write(sink, AEVT_HEADER, (uint32_t)strlen(AEVT_HEADER)) != STOR_OK)
        {
            (void)sink->close(sink);
            return 0U;
        }
        (void)sink->flush(sink);
    }

    s_open = 1U;
    return 1U;
}

/**
  * 功    能：文件到上限后滚动：旧 ALM.OLD 删除，当前改名，重建新文件
  * 参    数：无
  * 返 回 值：1=成功，0=失败
  */
static uint8_t AlarmEvent_Rotate(void)
{
    const StorSink_t *sink = Storage_Get(STOR_ROLE_EVENT);

    if (s_nullActive != 0U)
    {
        return 0U;   /* 黑洞后端没有目录操作，也不该滚动 */
    }

    if (sink != NULL)
    {
        (void)sink->close(sink);
    }
    s_open = 0U;

    (void)f_unlink(AEVT_OLD_PATH);
    (void)f_rename(AEVT_PATH, AEVT_OLD_PATH);

    return AlarmEvent_Open();
}

/**
  * 功    能：创建事件队列（幂等）；启动阶段由 freertos.c 调用
  * 参    数：无
  * 返 回 值：无
  */
void AlarmEvent_Init(void)
{
    if (s_queue != NULL)
    {
        return;
    }
    s_queue = osMessageQueueNew(AEVT_QUEUE_LEN, sizeof(AlarmEvtItem_t), NULL);
}

/**
  * 功    能：绑定 EVT 角色并打开 ALM.CSV；SdCardTask 在 SD 初始化后调用
  * 参    数：无
  * 返 回 值：1=就绪，0=无卡/打开失败（已降级黑洞）
  * 补    充：无卡时不重试挂载，直接降级，避免 SdCardTask 再等一轮 SDIO 超时
  */
uint8_t AlarmEvent_Start(void)
{
    AlarmEvent_SinkInit();

    if (SDCard_IsReady() == 0U)
    {
        AlarmEvent_DegradeToNull();
        if (AlarmEvent_Open() != 0U)
        {
            UART_Printf("[AEVT] no media, null sink active (events discarded)\r\n");
        }
        return 0U;
    }

    if (AlarmEvent_Open() != 0U)
    {
        const StorSink_t *sink = Storage_Get(STOR_ROLE_EVENT);

        UART_Printf("[AEVT] csv ready %s size=%lu\r\n",
                    AEVT_PATH,
                    (unsigned long)((sink != NULL) ? sink->size(sink) : 0U));
        return 1U;
    }

    UART_Printf("[AEVT] sd open failed, degrade to null sink\r\n");
    AlarmEvent_DegradeToNull();
    (void)AlarmEvent_Open();
    return 0U;
}

/**
  * 功    能：投递一条报警事件（非阻塞）；任意任务可调
  * 参    数：evt 事件类型；code 受影响报警位掩码；active/unack/lv 事件后快照
  * 返 回 值：无
  * 补    充：队列未初始化或满时丢弃并计数，绝不阻塞调用方
  */
void AlarmEvent_Push(uint8_t evt, uint16_t code, uint16_t active, uint16_t unack, uint8_t lv)
{
    AlarmEvtItem_t item;

    if (s_queue == NULL)
    {
        return;
    }

    item.evt    = evt;
    item.lv     = lv;
    item.code   = code;
    item.active = active;
    item.unack  = unack;
    item.upMs   = (uint32_t)osKernelGetTickCount();

    if (osMessageQueuePut(s_queue, &item, 0U, 0U) != osOK)
    {
        s_dropCount++;
    }
}

/**
  * 功    能：消费队列并写 ALM.CSV；SdCardTask 周期调用
  * 参    数：无
  * 返 回 值：无
  * 补    充：每批最多写 AEVT_BATCH_MAX 条；每条写完立即 flush，掉电不丢事件
  */
void AlarmEvent_TaskRun(void)
{
    const StorSink_t *sink;
    AlarmEvtItem_t item;
    uint8_t n = 0U;

    if ((s_queue == NULL) || (s_open == 0U))
    {
        return;
    }
    sink = Storage_Get(STOR_ROLE_EVENT);
    if (sink == NULL)
    {
        return;
    }

    while (n < AEVT_BATCH_MAX)
    {
        char        line[AEVT_LINE_MAX];
        char        tbuf[24];
        ClockData_t c;
        int         len;

        if (osMessageQueueGet(s_queue, &item, NULL, 0U) != osOK)
        {
            break;
        }
        n++;

        if (sink->size(sink) >= AEVT_MAX_BYTES)
        {
            if (AlarmEvent_Rotate() == 0U)
            {
                s_open = 0U;
                break;
            }
        }

        ClockData_Get(&c);
        if (c.synced != 0U)
        {
            (void)snprintf(tbuf, sizeof(tbuf), "%04u-%02u-%02u %02u:%02u:%02u",
                           (unsigned)c.year, (unsigned)c.month, (unsigned)c.day,
                           (unsigned)c.hour, (unsigned)c.min, (unsigned)c.sec);
        }
        else
        {
            (void)snprintf(tbuf, sizeof(tbuf), "-");
        }

        len = snprintf(line, sizeof(line),
                       "%s,%lu,%s,0x%04X,0x%04X,0x%04X,%u,0x%04X\r\n",
                       tbuf, (unsigned long)(item.upMs / 1000U),
                       AlarmEvent_Name(item.evt),
                       (unsigned)item.code, (unsigned)item.active,
                       (unsigned)item.unack, (unsigned)item.lv,
                       (unsigned)Alarm_PrimaryDtc(item.active));
        if ((len <= 0) || (len >= (int)sizeof(line)))
        {
            continue;
        }

        if (sink->write(sink, line, (uint32_t)len) != STOR_OK)
        {
            UART_Printf("[AEVT] write fail fr=%u\r\n", (unsigned)s_sd.lastFr);
            (void)sink->close(sink);
            s_open = 0U;
            break;
        }
        (void)sink->flush(sink);
    }
}

/**
  * 功    能：取因队列满/未初始化丢弃的事件条数
  * 参    数：无
  * 返 回 值：累计丢弃条数
  */
uint32_t AlarmEvent_GetDropCount(void)
{
    return s_dropCount;
}
