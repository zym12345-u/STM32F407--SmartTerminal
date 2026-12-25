/* comm_log.c
 * 通信日志环形缓冲实现。三通道各自 head/seq/drop，写入方为对应通信任务
 * （CanTask / ModbusTask / BmsMasterTask / WifiMqtt），读取方只有 GuiTask 的诊断页。
 *
 * 并发口径：Push/Snapshot 都用 taskENTER_CRITICAL 短临界区（Push 只 memcpy 一条 38B；
 * Snapshot 拷整环，CAN 满环 32 条约 1.2KB，仍在几十 us 量级，且只在有新帧时调用）；
 * 格式化（snprintf 拼 hex）在临界区外做，不拖长关中断时间。
 * 上下文限制：[2026-11-28] 本模块用 taskENTER_CRITICAL，**只允许任务上下文调用**；
 * ISR 里要登记请另走队列投递，禁止在中断里直接调 Push*。
 * 内存口径 [2026-11-27 规约]：纯静态数组，无堆操作。
 */

#include "comm_log.h"
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "ff.h"
#include "bsp_SDCard.h"
#include "ClockData.h"
#include "usart.h"

/*单通道环形：seq 累计入环总数（含被挤掉的），head 指向下一个写入槽。
 *[2026-11-30] 深度改为按通道分档（CAN 32 / 485 16 / MQTT 12），条目区不再放进结构体，
 *由三块定长静态数组各自供应，结构体只记指针与深度（省掉"都按最大档开"的浪费）*/
typedef struct
{
    CommLogItem *item;    /*本通道条目区（长度 = depth）*/
    uint16_t    depth;    /*本通道环形深度，下标一律对 depth 取模*/
    uint16_t    head;     /*下一个写入槽下标 0~depth-1*/
    uint16_t    seq;      /*累计入环条数（回绕安全：只比差值）*/
    uint16_t    rxSeq;    /*累计"收方向"条数（tx=0），诊断页判链路有没有回包用*/
    uint16_t    readSeq;  /*GUI 上次整体拷走时的 seq（判"覆盖了未读的"用）*/
    uint16_t    drop;     /*累计被挤掉且没被 GUI 读走的条数*/
} CommLogRing;

static CommLogItem s_itemCan[COMMLOG_DEPTH_CAN];
static CommLogItem s_item485[COMMLOG_DEPTH_485];
static CommLogItem s_itemMqtt[COMMLOG_DEPTH_MQTT];

static CommLogRing s_ring[COMMLOG_CH_N] =
{
    { s_itemCan,  COMMLOG_DEPTH_CAN,  0U, 0U, 0U, 0U, 0U },
    { s_item485,  COMMLOG_DEPTH_485,  0U, 0U, 0U, 0U, 0U },
    { s_itemMqtt, COMMLOG_DEPTH_MQTT, 0U, 0U, 0U, 0U, 0U },
};

/**
  * 功    能：把已格式化的一行放进指定通道环形（临界区内只做拷贝）
  * 参    数：ch  通道号；tx 方向；text 已含收尾 0 的正文
  * 返 回 值：无
  * 补    充：[2026-11-28 修复] 原实现只有 head/seq 推进，drop 从未累加，屏上 drop 恒为 0。
  *            现在按"覆盖了还没被 GUI 读走的条目"计数：未读条数 = seq - readSeq，
  *            只要未读已经堆满一环，本次写入挤掉的就是未读条目，drop++。
  */
static void Ring_Put(uint8_t ch, uint8_t tx, const char *text)
{
    CommLogRing *r = &s_ring[ch];

    taskENTER_CRITICAL();
    if ((uint16_t)(r->seq - r->readSeq) >= r->depth)
    {
        r->drop++;                              /*挤掉的是未读条目，用户确实漏看了*/
    }
    r->item[r->head].tx = tx;
    r->item[r->head].tick10 = (uint16_t)((xTaskGetTickCount() * portTICK_PERIOD_MS) / 10U);
    strncpy(r->item[r->head].text, text, COMMLOG_LEN - 1U);
    r->item[r->head].text[COMMLOG_LEN - 1U] = '\0';
    r->head = (uint16_t)((r->head + 1U) % r->depth);
    r->seq++;
    if (tx == 0U)
    {
        r->rxSeq++;                             /*只统计对方发来的帧，诊断页判断链用*/
    }
    taskEXIT_CRITICAL();
}

/**
  * 功    能：登记一条 CAN 帧："T351|A4010203..."（T/R + 3 位 hex ID + 数据 hex 无空格）
  * 参    数：见头文件
  * 返 回 值：无
  * 补    充：行最长 4+1+16=21 字符，等宽 8x16 渲染 168px，屏宽内
  */
void CommLog_PushCan(uint8_t tx, uint32_t id, const uint8_t *data, uint8_t dlc)
{
    char     hex[17];                           /*8 字节 hex + 收尾*/
    char     line[COMMLOG_LEN];
    uint8_t  n = (dlc > 8U) ? 8U : dlc;
    uint8_t  i;
    int      p = 0;

    for (i = 0U; i < n; i++)
    {
        p += snprintf(&hex[p], (size_t)(sizeof(hex) - (size_t)p), "%02X", (unsigned)data[i]);
    }
    hex[p] = '\0';

    (void)snprintf(line, (size_t)COMMLOG_LEN, "%c%03lX|%s",
                   (int)(tx ? 'T' : 'R'), (unsigned long)(id & 0x7FFUL), hex);
    Ring_Put(0U, tx, line);
}

/**
  * 功    能：登记一条 485 帧："T485|01 03 00 00 ..."（带空格 hex，最多 8 字节）
  * 参    数：见头文件
  * 返 回 值：无
  * 补    充：行最长 5+23=28 字符 224px；len 超过 8 只显示前 8 字节（与样稿一致）。
  *            [2026-11-28 修复] 原实现在临界区里做 snprintf 且绕过 Ring_Put 手抄一遍入环，
  *            与"格式化放临界区外"的规约自相矛盾，drop 也因此漏计。改为外层拼整行再入环。
  */
void CommLog_PushHex(uint8_t tx, const uint8_t *data, uint16_t len)
{
    char     line[COMMLOG_LEN];
    uint16_t n = (len > 8U) ? 8U : len;
    uint16_t i;
    int      p;

    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    /* 先拼 hex 正文（临界区外，最多 8*3-1 = 23 字符） */
    p = snprintf(line, (size_t)COMMLOG_LEN, "%c485|", (int)(tx ? 'T' : 'R'));
    for (i = 0U; i < n; i++)
    {
        p += snprintf(&line[p], (size_t)(COMMLOG_LEN - (size_t)p), (i == 0U) ? "%02X" : " %02X",
                      (unsigned)data[i]);
    }

    Ring_Put(1U, tx, line);
}

/**
  * 功    能：登记一条 MQTT 文本行，方向前缀 "> " / "< "
  * 参    数：见头文件
  * 返 回 值：无
  */
void CommLog_PushText(uint8_t tx, const char *text)
{
    char line[COMMLOG_LEN];

    if (text == NULL) { return; }
    (void)snprintf(line, (size_t)COMMLOG_LEN, "%c %s", (int)(tx ? '>' : '<'), text);
    Ring_Put(2U, tx, line);
}

/**
  * 功    能：取某通道累计入环条数
  * 参    数：ch  通道号 0~2（越界按 0 处理）
  * 返 回 值：累计计数
  */
uint16_t CommLog_Seq(uint8_t ch)
{
    if (ch >= COMMLOG_CH_N) { ch = 0U; }
    return s_ring[ch].seq;
}

/**
  * 功    能：取某通道累计收方向条数（只算 tx=0）
  * 参    数：ch  通道号 0~2（越界按 0 处理）
  * 返 回 值：累计收帧数，16 位回绕
  */
uint16_t CommLog_RxSeq(uint8_t ch)
{
    if (ch >= COMMLOG_CH_N) { ch = 0U; }
    return s_ring[ch].rxSeq;
}

/**
  * 功    能：清空某通道环形（CLR 按钮）：seq 归零、head 回 0；drop 统计保留
  * 参    数：ch  通道号 0~2（越界按 0 处理）
  * 返 回 值：无
  * 补    充：GUI 清空后以 Snapshot 返回 0 显示 (No data)；GUI 侧需同步把
  *           上次采样 seq 清 0，避免 seq 差值回绕误判
  */
void CommLog_Clear(uint8_t ch)
{
    if (ch >= COMMLOG_CH_N) { ch = 0U; }

    taskENTER_CRITICAL();
    s_ring[ch].head    = 0U;
    s_ring[ch].seq     = 0U;
    s_ring[ch].rxSeq   = 0U;
    s_ring[ch].readSeq = 0U;        /*清空后未读为 0，drop 不因历史未读继续涨*/
    taskEXIT_CRITICAL();
}

/**
  * 功    能：取某通道累计挤掉条数
  * 参    数：ch  通道号 0~2（越界按 0 处理）
  * 返 回 值：累计丢弃计数
  */
uint16_t CommLog_Dropped(uint8_t ch)
{
    if (ch >= COMMLOG_CH_N) { ch = 0U; }
    return s_ring[ch].drop;
}

/**
  * 功    能：整体拷出某通道环形（旧 -> 新）
  * 参    数：ch   通道号（越界按 0）；out  输出数组容量 >= COMMLOG_DEPTH
  * 返 回 值：有效条数
  * 补    充：临界区整体快照，每条完整；条数以快照时刻为准，按 seq 对齐旧 -> 新。
  *            拷完把 readSeq 推到当前 seq（同临界区内），表示"这些 GUI 已经读走了"，
  *            Ring_Put 靠这个判断后续挤掉的是不是未读条目（drop 计数口径）。
  */
uint16_t CommLog_Snapshot(uint8_t ch, CommLogItem out[COMMLOG_DEPTH])
{
    CommLogRing *r;
    uint16_t     cnt;
    uint16_t     start;
    uint16_t     i;

    if (ch >= COMMLOG_CH_N) { ch = 0U; }
    r = &s_ring[ch];

    taskENTER_CRITICAL();
    cnt = (r->seq < r->depth) ? r->seq : r->depth;
    start = (uint16_t)((r->head + r->depth - cnt) % r->depth);
    for (i = 0U; i < cnt; i++)
    {
        out[i] = r->item[(uint16_t)((start + i) % r->depth)];
    }
    r->readSeq = r->seq;
    taskEXIT_CRITICAL();

    return cnt;
}

/*════════════════ 导出到 SD ════════════════*/

#define COMMDUMP_ST_IDLE 0U
#define COMMDUMP_ST_BUSY 1U

static volatile uint8_t  s_dumpReq;                       /*1=有待处理请求*/
static volatile uint8_t  s_dumpCh;
static volatile uint8_t  s_dumpState = COMMDUMP_ST_IDLE;
static volatile uint16_t s_dumpRows;
static char              s_dumpName[14];                  /*短文件名，不含 "0:/"*/

/**
  * 功    能：请求导出（非阻塞）：只置标志，写卡由 SdCardTask 完成
  * 参    数：ch  通道号
  * 返 回 值：COMMDUMP_OK / COMMDUMP_NOSD / COMMDUMP_BUSY
  * 补    充：必须在 GUI 线程只做这些，写卡会阻塞几十到上百 ms，放 GUI 上会卡画面
  */
uint8_t CommDump_Request(uint8_t ch)
{
    if (ch >= COMMLOG_CH_N) { return COMMDUMP_BUSY; }
    if (SDCard_IsReady() == 0U) { return COMMDUMP_NOSD; }

    taskENTER_CRITICAL();
    if (s_dumpState == COMMDUMP_ST_BUSY)
    {
        taskEXIT_CRITICAL();
        return COMMDUMP_BUSY;
    }
    s_dumpCh    = ch;
    s_dumpReq   = 1U;
    s_dumpState = COMMDUMP_ST_BUSY;
    taskEXIT_CRITICAL();
    return COMMDUMP_OK;
}

/**
  * 功    能：GUI 取结果（读取即清除，避免同一条结果被显示两次）
  * 参    数：见头文件
  * 返 回 值：0 空闲 / 1 进行中 / COMMDUMP_ST_OK / COMMDUMP_ST_FAIL
  */
uint8_t CommDump_Poll(uint16_t *rows, char *name, uint8_t nameLen)
{
    uint8_t st;

    taskENTER_CRITICAL();
    st = s_dumpState;
    if (st >= COMMDUMP_ST_OK)
    {
        if (rows != NULL) { *rows = s_dumpRows; }
        if ((name != NULL) && (nameLen > 0U))
        {
            (void)strncpy(name, s_dumpName, (size_t)nameLen - 1U);
            name[nameLen - 1U] = '\0';
        }
        s_dumpState = COMMDUMP_ST_IDLE;
    }
    taskEXIT_CRITICAL();
    return st;
}

/**
  * 功    能：真正把环形写进 CSV（只由 SdCardTask 调用）
  * 参    数：无
  * 返 回 值：无
  * 补    充：文件名 8.3（_USE_LFN=0）：CM<MM><DD><0..9>.CSV，逐个试开，第一个开成功就用。
  *            FIL/行缓冲/快照都在静态区：SdCardTask 栈只有 1280B，放栈上会溢出。
  *            文本里的双引号换成单引号，避免把 CSV 引号结构打断。
  */
void CommDump_TaskRun(void)
{
    static FIL          f;
    static char         line[112];
    static CommLogItem  snap[COMMLOG_DEPTH];
    ClockData_t         clk;
    uint16_t            n;
    uint16_t            i;
    uint16_t            now10;
    uint16_t            agoMs;
    UINT                bw;
    FRESULT             fr;
    uint8_t             ch;
    uint8_t             idx;
    uint8_t             opened = 0U;
    uint8_t             ok = 0U;

    if (s_dumpReq == 0U) { return; }

    ch = s_dumpCh;
    s_dumpReq = 0U;                      /*单消费者：本函数只在 SdCardTask 里跑*/

    n    = CommLog_Snapshot(ch, snap);
    now10 = (uint16_t)((xTaskGetTickCount() * portTICK_PERIOD_MS) / 10U);
    ClockData_Get(&clk);

    for (idx = 0U; idx < 10U; idx++)
    {
        (void)snprintf(s_dumpName, sizeof(s_dumpName), "CM%02u%02u%u.CSV",
                       (unsigned)clk.month, (unsigned)clk.day, (unsigned)idx);
        (void)snprintf(line, sizeof(line), "0:/%s", s_dumpName);
        fr = f_open(&f, line, FA_CREATE_NEW | FA_WRITE);
        if (fr == FR_OK) { opened = 1U; break; }
    }

    if (opened == 0U)
    {
        UART_Printf("[COMM] dump FAIL: open (%u)\r\n", (unsigned)fr);
        s_dumpRows  = n;
        s_dumpState = COMMDUMP_ST_FAIL;
        return;
    }

    /*表头带上绝对时间与通道名：CSV 每行只有相对时间，靠这行定位到具体时刻*/
    (void)snprintf(line, sizeof(line),
                   "# COMM %s export %04u-%02u-%02u %02u:%02u:%02u rows=%u\r\n"
                   "ago_ms,dir,text\r\n",
                   (ch == 0U) ? "CAN" : ((ch == 1U) ? "485" : "MQTT"),
                   (unsigned)clk.year, (unsigned)clk.month, (unsigned)clk.day,
                   (unsigned)clk.hour, (unsigned)clk.min, (unsigned)clk.sec,
                   (unsigned)n);
    fr = f_write(&f, line, (UINT)strlen(line), &bw);
    ok = ((fr == FR_OK) && (bw == (UINT)strlen(line))) ? 1U : 0U;

    for (i = 0U; (i < n) && (ok != 0U); i++)
    {
        char *p;

        for (p = snap[i].text; *p != '\0'; p++)
        {
            if (*p == '"') { *p = '\''; }
        }
        agoMs = (uint16_t)((uint16_t)(now10 - snap[i].tick10) * 10U);
        (void)snprintf(line, sizeof(line), "%u,%c,\"%s\"\r\n",
                       (unsigned)agoMs, (snap[i].tx != 0U) ? 'T' : 'R', snap[i].text);
        fr = f_write(&f, line, (UINT)strlen(line), &bw);
        if ((fr != FR_OK) || (bw != (UINT)strlen(line))) { ok = 0U; }
    }

    (void)f_close(&f);

    UART_Printf("[COMM] dump %s %s rows=%u\r\n",
                (ok != 0U) ? "ok" : "FAIL", s_dumpName, (unsigned)n);

    s_dumpRows  = n;
    s_dumpState = (ok != 0U) ? COMMDUMP_ST_OK : COMMDUMP_ST_FAIL;
}
