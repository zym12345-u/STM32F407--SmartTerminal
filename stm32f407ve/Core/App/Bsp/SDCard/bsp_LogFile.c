/* bsp_LogFile.c
 * 串口日志异步落盘实现。
 *
 * 为什么用队列而不是在 UART_Printf 里直接 f_write：
 *   f_write 走 FatFS → SDIO 轮询，单次可能几百微秒到几毫秒；
 *   UART_Printf 持有打印互斥锁，直接写卡会把所有打印调用方一起拖慢，
 *   高优先级任务（GUI/WiFi）也会被牵连。改成"投递 + 异步消费"后，
 *   打印方只付一次内存拷贝的代价。
 *
 * 为什么每 4 条才 f_sync 一次：
 *   每条都同步会把 TF 卡写成"每次一个扇区"，既慢又伤卡；
 *   定时批量同步的代价是掉电可能丢最后几条（学习项目可接受）。
 */
#include "bsp_LogFile.h"

#include "ff.h"
#include "StorSink_Sd.h"   /*SD 记录后端：FIL/打开状态收进适配器实例*/
#include "StorSink_Null.h" /*无卡降级：黑洞后端，数据丢弃但状态明确*/
#include "bsp_SDCard.h"    /*SDCard_RetryMount / SDCard_IsReady*/
#include "cmsis_os2.h"
#include "usart.h"     /*UART_Printf，用于把日志回传到串口*/
#include <string.h>

#define LOG_ITEM_SIZE     64U    /*单条最大字节数，超长自动分片*/
#define LOG_QUEUE_LEN     16U    /*约 16×68B，共 1KB 左右*/
#define LOG_SYNC_EVERY    4U     /*每写 4 条同步一次*/
#define LOG_PATH          "0:/LOG.TXT"   /*FatFS 未开长文件名，必须 8.3 格式*/
#define LOG_OLD_PATH      "0:/LOG.OLD"   /*滚动后的上一份日志*/
#define LOG_MAX_BYTES     65536UL        /*单文件上限 64KB，加备份最多占 128KB*/

typedef struct
{
    uint16_t len;                    /*本条有效字节数*/
    char     data[LOG_ITEM_SIZE];    /*文本内容，不保证以 '\0' 结尾*/
} LogItem_t;

static osMessageQueueId_t s_queue;
static StorSinkSd_t s_sd;              /*SD 记录后端实例；FIL 随实例常驻，不能放栈*/
static StorSinkNull_t s_null;          /*无卡降级实例；只计数，不缓存*/
static uint8_t  s_nullActive;          /*1 = 当前绑定的是黑洞后端*/
static uint8_t  s_sinkReady;
static uint8_t  s_fileOpen;
static uint8_t  s_syncPending;
static uint32_t s_dropCount;
static volatile uint8_t s_dumpReq;      /*串口请求回传日志*/
static volatile uint8_t s_dumpActive;   /*回传进行中：暂停入队，防回环*/

/**
  * 功    能：初始化 SD 后端实例并绑定 LOG 角色
  * 参    数：无
  * 返 回 值：无
  * 补    充：只执行一次；绑定发生在打开文件之前，打开失败也不影响角色指向
  */
static void LogFile_SinkInit(void)
{
    if (s_sinkReady != 0U)
    {
        return;
    }
    StorSinkSd_Init(&s_sd, "sd");
    Storage_Bind(STOR_ROLE_LOG, &s_sd.sink);
    s_sinkReady = 1U;
}

/**
  * 功    能：把 LOG 角色降级到黑洞后端
  * 参    数：无
  * 返 回 值：无
  * 补    充：只在初始化阶段调用；运行期不切换，避免和写任务抢句柄
  */
static void LogFile_DegradeToNull(void)
{
    if (s_nullActive != 0U)
    {
        return;
    }

    StorSinkNull_Init(&s_null, "null");
    Storage_Bind(STOR_ROLE_LOG, &s_null.sink);
    s_nullActive = 1U;
}

/**
  * 功    能：创建日志队列并打开日志文件，定位到末尾准备追加
  * 参    数：无
  * 返 回 值：LOGFILE_OK / LOGFILE_ERR
  */
uint8_t LogFile_Init(void)
{
    const StorSink_t *sink;
    StorRet_t ret = STOR_ERR;
    uint8_t attempt;

    LogFile_SinkInit();

    /*业务只认角色：以后换 Null/W25Q 后端，这里不用改*/
    sink = Storage_Get(STOR_ROLE_LOG);
    if (sink == NULL)
    {
        return LOGFILE_ERR;
    }

    if (s_fileOpen != 0U)
    {
        return LOGFILE_OK;
    }

    if (s_queue == NULL)
    {
        s_queue = osMessageQueueNew(LOG_QUEUE_LEN, sizeof(LogItem_t), NULL);
        if (s_queue == NULL)
        {
            return LOGFILE_ERR;
        }
    }

    /*无卡时不重试挂载：直接降级，避免 SdCardTask 在启动阶段再等一轮 SDIO 超时*/
    if (SDCard_IsReady() == 0U)
    {
        LogFile_DegradeToNull();
        sink = Storage_Get(STOR_ROLE_LOG);
        if ((sink == NULL) || (sink->open(sink, LOG_PATH, 1U) != STOR_OK))
        {
            return LOGFILE_ERR;
        }
        UART_Printf("[LOG] no media, null sink active (data discarded)\r\n");
        s_fileOpen = 1U;
        s_syncPending = 0U;
        return LOGFILE_OK;
    }

    /*append=1：文件不存在就新建，存在就定位到末尾，便于多次上电追加。
     *打开失败要"说出来"：启动日志只有 ready=1 而没有 file logging started 时，
     *必须能看到 lastFr 是没格式化(FR_NO_FILESYSTEM)还是写保护等，别让排障靠猜。
     *偶发失败（挂载后时序未稳）重试一次：重新 f_mount 再打开*/
    for (attempt = 0U; attempt < 2U; attempt++)
    {
        if (attempt != 0U)
        {
            (void)SDCard_RetryMount();
        }
        ret = sink->open(sink, LOG_PATH, 1U);
        if (ret == STOR_OK)
        {
            break;
        }
        UART_Printf("[LOG] open fail ret=%u fr=%u path=%s\r\n",
                    (unsigned)ret, (unsigned)s_sd.lastFr, LOG_PATH);
    }
    if (ret != STOR_OK)
    {
        /*卡在但文件打不开（未格式化/写保护）也降级：业务继续跑，串口明确说明*/
        UART_Printf("[LOG] sd open failed, degrade to null sink\r\n");
        LogFile_DegradeToNull();
        sink = Storage_Get(STOR_ROLE_LOG);
        if ((sink == NULL) || (sink->open(sink, LOG_PATH, 1U) != STOR_OK))
        {
            return LOGFILE_ERR;
        }
        UART_Printf("[LOG] null sink active (data discarded)\r\n");
    }

    s_fileOpen = 1U;
    s_syncPending = 0U;
    return LOGFILE_OK;
}

/**
  * 功    能：投递日志（非阻塞），超长分片，队列满则丢弃
  * 参    数：data  文本首地址；len  字节数
  * 返 回 值：无
  */
void LogFile_Push(const char *data, uint16_t len)
{
    uint16_t off = 0U;

    if ((s_queue == NULL) || (s_fileOpen == 0U) || (data == NULL) || (len == 0U))
    {
        return;
    }

    /*回传期间不能入队：dump 的内容本身就是从日志文件读出来的，
     *再写回去会越滚越大，形成回环*/
    if (s_dumpActive != 0U)
    {
        return;
    }

    while (off < len)
    {
        LogItem_t item;
        uint16_t  chunk = (uint16_t)(len - off);

        if (chunk > LOG_ITEM_SIZE)
        {
            chunk = LOG_ITEM_SIZE;
        }

        item.len = chunk;
        (void)memcpy(item.data, &data[off], chunk);

        /*超时 0：队列满立刻返回，绝不反压业务任务*/
        if (osMessageQueuePut(s_queue, &item, 0U, 0U) != osOK)
        {
            s_dropCount++;
            return;
        }

        off = (uint16_t)(off + chunk);
    }
}

/**
  * 功    能：日志文件超限后滚动：当前文件改名为 LOG.OLD，新建空 LOG.TXT
  * 参    数：无
  * 返 回 值：无
  * 补    充：只保留一份备份，占用上限约为阈值的 2 倍；
  *            滚动失败时 s_fileOpen 保持 0，调用方应停止本轮写入
  */
static void LogFile_Rollover(void)
{
    const StorSink_t *sink = Storage_Get(STOR_ROLE_LOG);
    const char *mark = "[LOG] --- rotated ---\r\n";

    if (s_nullActive != 0U)
    {
        return;   /*黑洞后端没有目录操作，也不该滚动*/
    }

    if (sink == NULL)
    {
        s_fileOpen = 0U;
        return;
    }

    (void)sink->close(sink);
    s_fileOpen = 0U;
    s_syncPending = 0U;

    /*改名/删除属于目录操作，记录后端接口不提供，这里仍直接走 FatFS*/
    /*旧备份先删：f_rename 不覆盖已存在的目标文件*/
    (void)f_unlink(LOG_OLD_PATH);
    (void)f_rename(LOG_PATH, LOG_OLD_PATH);

    if (sink->open(sink, LOG_PATH, 0U) == STOR_OK)
    {
        s_fileOpen = 1U;
        /*新文件首行留个标记，回看时能区分"从哪开始是新一段"*/
        (void)sink->write(sink, mark, (uint32_t)strlen(mark));
        (void)sink->flush(sink);
    }
}

/**
  * 功    能：把日志文件内容分块读到串口
  * 参    数：无
  * 返 回 值：无
  * 补    充：只在 SdCardTask 里调用；回传前先 flush，避免看到旧内容；
  *            回传期间置 s_dumpActive，LogFile_Push 直接丢弃，防止内容被写回去
  */
static void LogFile_Dump(void)
{
    const StorSink_t *sink = Storage_Get(STOR_ROLE_LOG);
    FIL     f;
    UINT    br = 0U;
    FRESULT fr;
    uint32_t total = 0U;
    uint32_t fsize = 0U;
    uint8_t  readFail = 0U;
    static char buf[128];   /*静态：SdCardTask 栈只有 2KB，别放大缓冲*/

    if (sink == NULL)
    {
        return;
    }

    if (s_nullActive != 0U)
    {
        UART_Printf("[LOG] no media, dump skipped\r\n");
        return;
    }

    /*先把仍留在 FatFS 缓冲里的内容刷到卡上，否则回传的是旧快照*/
    (void)sink->flush(sink);
    s_dumpActive = 1U;

    /*FatFS 开了 _FS_LOCK：同一个文件不能同时存在两个已打开对象。
     *写对象还开着时再 f_open 读会返回 FR_LOCKED(16)，
     *所以先关写对象，读完再重新打开继续追加*/
    (void)sink->close(sink);
    s_fileOpen = 0U;

    fr = f_open(&f, LOG_PATH, FA_READ);
    if (fr != FR_OK)
    {
        /*打开失败也要把写对象恢复回来，否则日志从此不再落盘*/
        if (sink->open(sink, LOG_PATH, 1U) == STOR_OK)
        {
            s_fileOpen = 1U;
        }
        s_dumpActive = 0U;
        UART_Printf("[LOG] dump open fail fr=%u\r\n", (unsigned)fr);
        return;
    }

    fsize = (uint32_t)f_size(&f);
    UART_Printf("[LOG] dump start size=%lu\r\n", (unsigned long)fsize);

    for (;;)
    {
        fr = f_read(&f, buf, sizeof(buf) - 1U, &br);
        if (fr != FR_OK)
        {
            /*SDIO 偶发读错先重试一次；仍失败就中止本次回传——
             *绝不能把读错误当"读到文件尾"，否则半截日志会被当成完整日志*/
            fr = f_read(&f, buf, sizeof(buf) - 1U, &br);
            if (fr != FR_OK)
            {
                readFail = 1U;
                break;
            }
        }
        if (br == 0U)
        {
            break;
        }
        buf[br] = '\0';
        UART_Printf("%s", buf);
        total += br;
    }

    (void)f_close(&f);

    if (readFail != 0U)
    {
        UART_Printf("\r\n[LOG] dump read fail fr=%d off=%lu\r\n",
                    (int)fr, (unsigned long)total);
        /*恢复写对象：重新打开并定位到末尾，后续日志继续追加*/
        if (sink->open(sink, LOG_PATH, 1U) == STOR_OK)
        {
            s_fileOpen = 1U;
        }
        s_dumpActive = 0U;
        return;
    }

    UART_Printf("\r\n[LOG] dump end sent=%lu size=%lu\r\n",
                (unsigned long)total, (unsigned long)fsize);

    /*恢复写对象：重新打开并定位到末尾，后续日志继续追加*/
    if (sink->open(sink, LOG_PATH, 1U) == STOR_OK)
    {
        s_fileOpen = 1U;
    }

    s_dumpActive = 0U;
}

/**
  * 功    能：请求回传日志（只置标志，实际读文件在 SdCardTask 里执行）
  * 参    数：无
  * 返 回 值：1 = 已排队；0 = 日志文件未打开，本次拒绝
  */
uint8_t LogFile_RequestDump(void)
{
    if (s_nullActive != 0U)
    {
        UART_Printf("[LOG] no media\r\n");
        return 0U;
    }
    if (s_fileOpen == 0U)
    {
        return 0U;   /*未打开就明确拒绝，不再静默——调用方要给用户一句话*/
    }
    s_dumpReq = 1U;
    return 1U;
}

/**
  * 功    能：取一条日志写入文件，累计若干条后同步一次
  * 参    数：无
  * 返 回 值：无
  */
void LogFile_TaskRun(void)
{
    LogItem_t item;
    const StorSink_t *sink = Storage_Get(STOR_ROLE_LOG);

    if ((s_fileOpen == 0U) || (s_queue == NULL) || (sink == NULL))
    {
        return;
    }

    /*有回传请求就先处理：先把已写内容刷盘，再读出来打印*/
    if (s_dumpReq != 0U)
    {
        s_dumpReq = 0U;
        LogFile_Dump();
        return;
    }

    /*写之前看文件是否到上限：size 只读 FIL 字段，不访问卡，开销可忽略*/
    if (sink->size(sink) >= LOG_MAX_BYTES)
    {
        LogFile_Rollover();
        if (s_fileOpen == 0U)
        {
            return;   /*滚动失败，本轮丢弃，避免往已关闭对象写*/
        }
    }

    if (osMessageQueueGet(s_queue, &item, 0U, 0U) != osOK)
    {
        /*队列已空：立刻把还没落盘的写下去。
         *批量同步是为了少写盘，但空闲时不同步，掉电会丢最后几条——
         *而"最后几条"往往正是死机/复位前最关键的现场*/
        if (s_syncPending > 0U)
        {
            (void)sink->flush(sink);
            s_syncPending = 0U;
        }
        return;
    }

    if (sink->write(sink, item.data, item.len) != STOR_OK)
    {
        return;
    }

    s_syncPending++;
    if (s_syncPending >= LOG_SYNC_EVERY)
    {
        (void)sink->flush(sink);
        s_syncPending = 0U;
    }
}

/**
  * 功    能：取累计丢弃条数
  * 参    数：无
  * 返 回 值：丢弃条数
  */
uint32_t LogFile_GetDropCount(void)
{
    return s_dropCount;
}
