/* comm_log.c
 * 通信日志环形缓冲实现。三通道各自 head/seq/drop，写入方为对应通信任务
 * （CanTask / ModbusTask / WifiMqtt），读取方只有 GuiTask 的通信监视页。
 *
 * 并发口径：Push/Snapshot 都用 taskENTER_CRITICAL 短临界区（只 memcpy 几十字节，
 * us 级）；格式化（snprintf 拼 hex）在临界区外做，不拖长关中断时间。
 * 上下文限制：[2026-11-28] 本模块用 taskENTER_CRITICAL，**只允许任务上下文调用**；
 * ISR 里要登记请另走队列投递，禁止在中断里直接调 Push*。
 * 内存口径 [2026-11-27 规约]：纯静态数组，无堆操作。
 */

#include "comm_log.h"
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"

/*单通道环形：seq 累计入环总数（含被挤掉的），head 指向下一个写入槽*/
typedef struct
{
    CommLogItem item[COMMLOG_DEPTH];
    uint16_t    head;     /*下一个写入槽下标 0~DEPTH-1*/
    uint16_t    seq;      /*累计入环条数（回绕安全：只比差值）*/
    uint16_t    readSeq;  /*GUI 上次整体拷走时的 seq（判"覆盖了未读的"用）*/
    uint16_t    drop;     /*累计被挤掉且没被 GUI 读走的条数*/
} CommLogRing;

static CommLogRing s_ring[COMMLOG_CH_N];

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
    if ((uint16_t)(r->seq - r->readSeq) >= COMMLOG_DEPTH)
    {
        r->drop++;                              /*挤掉的是未读条目，用户确实漏看了*/
    }
    r->item[r->head].tx = tx;
    strncpy(r->item[r->head].text, text, COMMLOG_LEN - 1U);
    r->item[r->head].text[COMMLOG_LEN - 1U] = '\0';
    r->head = (uint16_t)((r->head + 1U) % COMMLOG_DEPTH);
    r->seq++;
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
    cnt = (r->seq < COMMLOG_DEPTH) ? r->seq : COMMLOG_DEPTH;
    start = (uint16_t)((r->head + COMMLOG_DEPTH - cnt) % COMMLOG_DEPTH);
    for (i = 0U; i < cnt; i++)
    {
        out[i] = r->item[(uint16_t)((start + i) % COMMLOG_DEPTH)];
    }
    r->readSeq = r->seq;
    taskEXIT_CRITICAL();

    return cnt;
}
