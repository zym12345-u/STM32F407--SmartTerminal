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

static FIL      s_file;
static uint8_t  s_open;
static uint8_t  s_rows;
static uint32_t s_lastMs;
static uint32_t s_retryMs;

/*[2026-11-29] 串口导出请求：HIST.CSV 常年开着（FatFs 锁表占用），
 * 外部再 f_open 会拿到 FR_LOCKED(16)。所以不能"另开一个句柄读"，
 * 只能借这里已有的 s_file：f_sync → 定位到 0 读 → 读完整回末尾。*/
static volatile uint8_t s_dumpReq;
static FRESULT  s_lastFr;      /*最近一次 History_Open 的失败码，串口导出时打出来定位*/

/*前置声明：导出函数在打开函数之前定义，需要先声明*/
static uint8_t History_Open(void);

/* 无符号时间比较：now 是否已到达 target（处理 32 位回绕） */
static uint8_t TimeReached(uint32_t now, uint32_t target)
{
    return ((int32_t)(now - target) >= 0) ? 1U : 0U;
}

/**
  * 功    能：把整份 HIST.CSV 原样吐到串口（供 PC 端录制保存）
  * 参    数：无
  * 返 回 值：无
  * 补    充：借用已打开的 s_file，读完必须把写指针放回末尾——否则 History_TaskRun
  *            下一条记录会从第 0 字节开始覆盖，整份历史直接报废。
  *            导出期间静音 UART_Printf，避免别的日志插进字节流。
  */
static void History_DumpToUart(void)
{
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

    (void)f_sync(&s_file);
    fr = f_lseek(&s_file, 0U);
    if (fr != FR_OK)
    {
        UART_Printf("[FILE] hist seek fail (%u)\r\n", (unsigned)fr);
        (void)f_lseek(&s_file, f_size(&s_file));
        return;
    }

    UART_Printf("[FILE] BEGIN HIST.CSV %lu\r\n", (unsigned long)f_size(&s_file));
    UART_SetQuiet(1U);
    for (;;)
    {
        uint8_t tries = 0U;

        /*[2026-11-29] 实测：连续读这张卡偶发 FR_DISK_ERR（读 33KB 左右就断）。
         * 每次失败回到本块起点重试 3 次，小卡偶发读错多半能过；
         * 仍失败就带着已读字节数退出，用户至少能拿到前半段。*/
        do
        {
            fr = f_read(&s_file, buf, (UINT)sizeof(buf), &br);
            if (fr == FR_OK) { break; }
            tries++;
            HAL_Delay(10U);
            (void)f_lseek(&s_file, (FSIZE_t)total);
        } while (tries < 3U);

        if ((fr != FR_OK) || (br == 0U)) { break; }
        UART_WriteRaw(buf, (uint16_t)br);
        total += br;
        HAL_Delay(2U);   /*[2026-11-29] 块间让出 2ms：连续满速读这张卡会随机 FR_DISK_ERR*/
    }
    UART_SetQuiet(0U);

    /*写指针回到末尾：这一步漏了就是"导出一次，历史数据被从头覆盖"*/
    (void)f_lseek(&s_file, f_size(&s_file));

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
    FRESULT fr;
    UINT    bw = 0U;

    fr = f_open(&s_file, HISTORY_PATH, FA_OPEN_ALWAYS | FA_READ | FA_WRITE);
    if (fr != FR_OK)
    {
        s_lastFr = fr;
        return 0U;
    }

    if (f_size(&s_file) == 0U)
    {
        fr = f_write(&s_file, HISTORY_HEADER, (UINT)strlen(HISTORY_HEADER), &bw);
        if ((fr != FR_OK) || (bw != (UINT)strlen(HISTORY_HEADER)))
        {
            (void)f_close(&s_file);
            return 0U;
        }
        (void)f_sync(&s_file);
    }

    if (f_lseek(&s_file, f_size(&s_file)) != FR_OK)
    {
        (void)f_close(&s_file);
        return 0U;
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
    (void)f_close(&s_file);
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

    s_open    = 0U;
    s_rows    = 0U;
    s_lastMs  = now;
    s_retryMs = now;

    if (History_Open() != 0U)
    {
        UART_Printf("[HIST] csv ready %s size=%lu\r\n",
                    HISTORY_PATH, (unsigned long)f_size(&s_file));
        return HISTORY_OK;
    }

    UART_Printf("[HIST] open csv failed, retry in %lums\r\n",
                (unsigned long)HISTORY_RETRY_MS);
    s_retryMs = now + HISTORY_RETRY_MS;
    return HISTORY_FAIL;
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
    UINT         bw = 0U;
    FRESULT      fr;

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

    if (f_size(&s_file) >= (FSIZE_t)HISTORY_MAX_BYTES)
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

    fr = f_write(&s_file, line, (UINT)n, &bw);
    if ((fr != FR_OK) || (bw != (UINT)n))
    {
        UART_Printf("[HIST] write fail fr=%u\r\n", (unsigned)fr);
        (void)f_close(&s_file);
        s_open    = 0U;
        s_retryMs = now + HISTORY_RETRY_MS;
        return;
    }

    if (++s_rows >= HISTORY_SYNC_ROWS)
    {
        s_rows = 0U;
        (void)f_sync(&s_file);
    }
}
