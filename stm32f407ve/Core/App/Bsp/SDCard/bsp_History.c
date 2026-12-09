/* bsp_History.c
 * 历史数据 CSV 记录实现。
 *
 * 设计取舍：
 *   1. 10s 一行，128KB 滚动：一天约 8640 行，够回溯几小时，PC 直接画曲线。
 *   2. 每 6 行 f_sync 一次：减少磨损，掉电最多丢 1 分钟数据（学习项目可接受）。
 *   3. 全 ASCII 数值列，不写单位，方便 Excel/Python 直接读。
 *   4. 文件名用 8.3（HIST.CSV / HIST.OLD），因为 FatFS 未开长文件名。
 *   5. 与 LogFile 在同一任务里串行执行，天然互斥，不需要额外锁。
 */
#include "bsp_History.h"

#include "ff.h"
#include "StorSink_Sd.h"   /*SD 记录后端：FIL/打开状态收进适配器实例*/
#include "StorSink_Null.h" /*无卡降级：黑洞后端，数据丢弃但状态明确*/
#include "bsp_SDCard.h"    /*SDCard_IsReady*/
#include "cmsis_os2.h"
#include "usart.h"
#include "BmsSim.h"
#include "BmsData.h"
#include "SensorData.h"
#include "ClockData.h"
#include <stdio.h>
#include <string.h>

#define HISTORY_PATH        "0:/HIST.CSV"
#define HISTORY_OLD_PATH    "0:/HIST.OLD"
#define HISTORY_MAX_BYTES   (128UL * 1024UL)   /*单文件上限，超出滚动到 .OLD*/
#define HISTORY_PERIOD_MS   10000U             /*10s 一条*/
#define HISTORY_SYNC_ROWS   6U                 /*每 6 条同步一次*/
#define HISTORY_LINE_MAX    192U
#define HISTORY_RETRY_MS    30000U

/* 列名与写入顺序必须一致，改一处就要改另一处 */
static const char HISTORY_HEADER[] =
    "time,up_s,temp10,humi10,light,pack_mv,cur_ma,soc,soh,"
    "max_mv,min_mv,delta_mv,t1_c10,t2_c10,state,pf,chg,dsg\r\n";

static StorSinkSd_t s_sd;      /*SD 记录后端实例；FIL 随实例常驻，不能放栈*/
static StorSinkNull_t s_null;  /*无卡降级实例；只计数，不缓存*/
static uint8_t  s_nullActive;  /*1 = 当前绑定的是黑洞后端*/
static uint8_t  s_sinkReady;
static uint8_t  s_open;
static uint8_t  s_rows;
static uint32_t s_lastMs;
static uint32_t s_retryMs;

/*[2026-11-29] 串口导出请求：HIST.CSV 常年开着（FatFs 锁表占用），
 * 外部再 f_open 会拿到 FR_LOCKED(16)。所以不能"另开一个句柄读"，
 * 只能借实例里已有的 file：flush → 定位到 0 读 → 读完整回末尾。*/
static volatile uint8_t s_dumpReq;
static FRESULT  s_lastFr;      /*最近一次 History_Open 的失败码，串口导出时打出来定位*/

/*前置声明：导出函数在打开函数之前定义，需要先声明*/
static uint8_t History_Open(void);

/**
  * 功    能：初始化 SD 后端实例并绑定 HIST 角色
  * 参    数：无
  * 返 回 值：无
  * 补    充：只执行一次；与 LOG 各持一个实例，两个文件才能同时打开
  */
static void History_SinkInit(void)
{
    if (s_sinkReady != 0U)
    {
        return;
    }
    StorSinkSd_Init(&s_sd, "sd");
    Storage_Bind(STOR_ROLE_HISTORY, &s_sd.sink);
    s_sinkReady = 1U;
}

/**
  * 功    能：把 HIST 角色降级到黑洞后端
  * 参    数：无
  * 返 回 值：无
  * 补    充：只在初始化阶段调用；运行期不切换，避免和写任务抢句柄
  */
static void History_DegradeToNull(void)
{
    if (s_nullActive != 0U)
    {
        return;
    }

    StorSinkNull_Init(&s_null, "null");
    Storage_Bind(STOR_ROLE_HISTORY, &s_null.sink);
    s_nullActive = 1U;
}

/* 无符号时间比较：now 是否已到达 target（处理 32 位回绕） */
static uint8_t TimeReached(uint32_t now, uint32_t target)
{
    return ((int32_t)(now - target) >= 0) ? 1U : 0U;
}

/**
  * 功    能：把整份 HIST.CSV 原样吐到串口（供 PC 端录制保存）
  * 参    数：无
  * 返 回 值：无
  * 补    充：借用已打开的 s_sd.file，读完必须把写指针放回末尾——否则 History_TaskRun
  *            下一条记录会从第 0 字节开始覆盖，整份历史直接报废。
  *            导出期间静音 UART_Printf，避免别的日志插进字节流。
  */
static void History_DumpToUart(void)
{
    const StorSink_t *sink = Storage_Get(STOR_ROLE_HISTORY);
    static uint8_t buf[512];
    uint32_t total = 0U;
    UINT     br;
    FRESULT  fr;

    if (s_open == 0U)
    {
        if (History_Open() == 0U)
        {
            UART_Printf("[FILE] HIST not ready (fr=%u)\r\n", (unsigned)s_lastFr);
            return;
        }
    }

    if (sink == NULL)
    {
        return;
    }

    if (s_nullActive != 0U)
    {
        UART_Printf("[FILE] HIST no media\r\n");
        return;
    }

    (void)sink->flush(sink);
    fr = f_lseek(&s_sd.file, 0U);
    if (fr != FR_OK)
    {
        UART_Printf("[FILE] hist seek fail (%u)\r\n", (unsigned)fr);
        (void)f_lseek(&s_sd.file, f_size(&s_sd.file));
        return;
    }

    UART_Printf("[FILE] BEGIN HIST.CSV %lu\r\n", (unsigned long)f_size(&s_sd.file));
    UART_SetQuiet(1U);
    for (;;)
    {
        uint8_t tries = 0U;

        /*[2026-11-29] 实测：连续读这张卡偶发 FR_DISK_ERR（读 33KB 左右就断）。
         * 每次失败回到本块起点重试 3 次，小卡偶发读错多半能过；
         * 仍失败就带着已读字节数退出，用户至少能拿到前半段。*/
        do
        {
            fr = f_read(&s_sd.file, buf, (UINT)sizeof(buf), &br);
            if (fr == FR_OK) { break; }
            tries++;
            HAL_Delay(10U);
            (void)f_lseek(&s_sd.file, (FSIZE_t)total);
        } while (tries < 3U);

        if ((fr != FR_OK) || (br == 0U)) { break; }
        UART_WriteRaw(buf, (uint16_t)br);
        total += br;
        HAL_Delay(2U);   /*[2026-11-29] 块间让出 2ms：连续满速读这张卡会随机 FR_DISK_ERR*/
    }
    UART_SetQuiet(0U);

    /*写指针回到末尾：这一步漏了就是"导出一次，历史数据被从头覆盖"*/
    (void)f_lseek(&s_sd.file, f_size(&s_sd.file));

    UART_Printf("[FILE] END HIST.CSV %lu bytes fr=%u\r\n",
                (unsigned long)total, (unsigned)fr);
}

/**
  * 功    能：请求导出 HIST.CSV（非阻塞，真正的读卡在 History_TaskRun 里）
  * 参    数：无
  * 返 回 值：1=已受理
  */
uint8_t History_RequestDump(void)
{
    s_dumpReq = 1U;
    return 1U;
}
/**
  * 功    能：打开 CSV，文件为空时先写表头，并把写指针移到末尾
  * 参    数：无
  * 返 回 值：1=成功，0=失败
  */
static uint8_t History_Open(void)
{
    const StorSink_t *sink = Storage_Get(STOR_ROLE_HISTORY);

    if (sink == NULL)
    {
        return 0U;
    }

    /*append=1：打开后适配器已经定位到末尾，不用再手动 lseek*/
    if (sink->open(sink, HISTORY_PATH, 1U) != STOR_OK)
    {
        s_lastFr = s_sd.lastFr;
        return 0U;
    }

    if (sink->size(sink) == 0U)
    {
        if (sink->write(sink, HISTORY_HEADER,
                        (uint32_t)strlen(HISTORY_HEADER)) != STOR_OK)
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
  * 功    能：文件到上限后滚动：旧 HIST.OLD 删除，当前改名，重建新文件
  * 参    数：无
  * 返 回 值：1=成功，0=失败
  */
static uint8_t History_Rotate(void)
{
    const StorSink_t *sink = Storage_Get(STOR_ROLE_HISTORY);

    if (s_nullActive != 0U)
    {
        return 0U;   /*黑洞后端没有目录操作，也不该滚动*/
    }

    if (sink != NULL)
    {
        (void)sink->close(sink);
    }
    s_open = 0U;

    (void)f_unlink(HISTORY_OLD_PATH);
    (void)f_rename(HISTORY_PATH, HISTORY_OLD_PATH);

    return History_Open();
}

/**
  * 功    能：初始化并打开 CSV；失败只打印，靠 TaskRun 里的重试继续尝试
  * 参    数：无
  * 返 回 值：HISTORY_OK / HISTORY_FAIL
  */
uint8_t History_Init(void)
{
    uint32_t now = (uint32_t)osKernelGetTickCount();

    History_SinkInit();

    s_open    = 0U;
    s_rows    = 0U;
    s_lastMs  = now;
    s_retryMs = now;

    /*无卡时不重试挂载：直接降级，避免 SdCardTask 在启动阶段再等一轮 SDIO 超时*/
    if (SDCard_IsReady() == 0U)
    {
        History_DegradeToNull();
        if (History_Open() == 0U)
        {
            UART_Printf("[HIST] null sink open failed\r\n");
            s_retryMs = now + HISTORY_RETRY_MS;
            return HISTORY_FAIL;
        }
        UART_Printf("[HIST] no media, null sink active (data discarded)\r\n");
        return HISTORY_OK;
    }

    if (History_Open() != 0U)
    {
        const StorSink_t *sink = Storage_Get(STOR_ROLE_HISTORY);

        UART_Printf("[HIST] csv ready %s size=%lu\r\n",
                    HISTORY_PATH,
                    (unsigned long)((sink != NULL) ? sink->size(sink) : 0U));
        return HISTORY_OK;
    }

    /*卡在但文件打不开（未格式化/写保护）也降级：业务继续跑，串口明确说明*/
    UART_Printf("[HIST] sd open failed, degrade to null sink\r\n");
    History_DegradeToNull();
    if (History_Open() == 0U)
    {
        UART_Printf("[HIST] null sink open failed\r\n");
        s_retryMs = now + HISTORY_RETRY_MS;
        return HISTORY_FAIL;
    }
    UART_Printf("[HIST] null sink active (data discarded)\r\n");
    return HISTORY_OK;
}

/**
  * 功    能：周期采样：时间到就拼一行写卡；未打开时按 30s 间隔重试
  * 参    数：无
  * 返 回 值：无
  */
void History_TaskRun(void)
{
    uint32_t     now = (uint32_t)osKernelGetTickCount();
    SensorData_t s;
    BmsData_t    b;
    ClockData_t  c;
    char         line[HISTORY_LINE_MAX];
    char         tbuf[8];
    char         hbuf[8];
    char         lbuf[8];
    int          n;
    StorRet_t    ret;
    const StorSink_t *sink = Storage_Get(STOR_ROLE_HISTORY);

    if (sink == NULL)
    {
        return;
    }

    /*串口导出优先：同一任务里做完再继续正常采样，不会和下面的写抢句柄*/
    if (s_dumpReq != 0U)
    {
        s_dumpReq = 0U;
        History_DumpToUart();
    }

    if (s_open == 0U)
    {
        if (TimeReached(now, s_retryMs) == 0U)
        {
            return;
        }
        s_retryMs = now + HISTORY_RETRY_MS;
        if (History_Open() == 0U)
        {
            return;
        }
        s_lastMs = now;
        return;
    }

    if ((uint32_t)(now - s_lastMs) < HISTORY_PERIOD_MS)
    {
        return;
    }
    s_lastMs = now;

    if (sink->size(sink) >= HISTORY_MAX_BYTES)
    {
        if (History_Rotate() == 0U)
        {
            UART_Printf("[HIST] rotate failed\r\n");
            s_retryMs = now + HISTORY_RETRY_MS;
            return;
        }
    }

    /* 三个数据源都是单写多读，拷贝一份快照即可，不需要长时间持锁 */
    s = g_sensorData;
    Bms_GetSnapshot(&b);
    ClockData_Get(&c);

    /* 无效值写成空字段，CSV 仍合法，PC 端按缺失处理 */
    tbuf[0] = '\0';
    hbuf[0] = '\0';
    lbuf[0] = '\0';
    if (s.temp_valid != 0U)
    {
        (void)snprintf(tbuf, sizeof(tbuf), "%d", (int)(s.temperature * 10.0f));
        (void)snprintf(hbuf, sizeof(hbuf), "%d", (int)(s.humidity * 10.0f));
    }
    if (s.light_valid != 0U)
    {
        (void)snprintf(lbuf, sizeof(lbuf), "%d", (int)s.light);
    }

    /* 时间列：已对时写完整日期，未对时写 "-"，第二列永远有 uptime 秒数 */
    if (c.synced != 0U)
    {
        n = snprintf(line, sizeof(line), "%04u-%02u-%02u %02u:%02u:%02u,",
                     (unsigned)c.year, (unsigned)c.month, (unsigned)c.day,
                     (unsigned)c.hour, (unsigned)c.min, (unsigned)c.sec);
    }
    else
    {
        n = snprintf(line, sizeof(line), "-,");
    }

    if ((n <= 0) || (n >= (int)sizeof(line)))
    {
        return;
    }

    n += snprintf(&line[n], sizeof(line) - (size_t)n,
                  "%lu,%s,%s,%s,%u,%ld,%u,%u,%u,%u,%u,%d,%d,%u,0x%04X,%u,%u\r\n",
                  (unsigned long)(now / 1000U),
                  tbuf, hbuf, lbuf,
                  (unsigned)b.packMv,
                  (long)b.currentMa,
                  (unsigned)b.soc,
                  (unsigned)b.soh,
                  (unsigned)b.maxCellMv,
                  (unsigned)b.minCellMv,
                  (unsigned)b.deltaMv,
                  (int)b.tempC10[0],
                  (int)b.tempC10[1],
                  (unsigned)b.state,
                  (unsigned)b.protectFlags,
                  (unsigned)b.mosChg,
                  (unsigned)b.mosDsg);

    if ((n <= 0) || (n >= (int)sizeof(line)))
    {
        return;
    }

    ret = sink->write(sink, line, (uint32_t)n);
    if (ret != STOR_OK)
    {
        UART_Printf("[HIST] write fail ret=%u fr=%u\r\n",
                    (unsigned)ret, (unsigned)s_sd.lastFr);
        (void)sink->close(sink);
        s_open    = 0U;
        s_retryMs = now + HISTORY_RETRY_MS;
        return;
    }

    if (++s_rows >= HISTORY_SYNC_ROWS)
    {
        s_rows = 0U;
        (void)sink->flush(sink);
    }
}
