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

/* 无符号时间比较：now 是否已到达 target（处理 32 位回绕） */
static uint8_t TimeReached(uint32_t now, uint32_t target)
{
    return ((int32_t)(now - target) >= 0) ? 1U : 0U;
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
