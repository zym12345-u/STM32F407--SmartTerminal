/* comm_log.h
 * 通信日志环形缓冲（CAN/485/MQTT 三通道）：各通信任务在收发点登记一行文本，
 * GUI 诊断页（GuiDiagScreen）读取显示。
 * 写侧：各通信任务上下文调用 Push*，内部关调度短临界区拷贝，无堆操作；
 * 读侧：GuiTask 用 Snapshot 整体拷出（同样临界区），避免读到撕裂条目。
 * **只允许任务上下文调用**：内部是 taskENTER_CRITICAL，ISR 里要登记请先队列投递，
 * 禁止在中断里直接调 Push*（需要 ISR 版本时另立 FROMISR 接口，不要改这两个的语义）。
 *
 * RAM：CAN 32 + 485 16 + MQTT 12 = 60 条 x 38B ≈ 2.28KB 静态 ZI
 *      （[2026-11-30 深环扩容]，原 3x12 为 1.34KB，多出 0.9KB 在定档余量内）。
 * 行格式（屏内全 ASCII，等宽 8x16 渲染，单行 <=36 字符 = 288px <= 300px 卡内可用宽）：
 *   CAN : "T351|A401020304050607"   T/R + 3位hex ID + 数据hex（无空格）
 *   485 : "T485|01 03 00 00 00 02"  T485/R485 + 带空格 hex（最多 8 字节）
 *   MQTT: "> AT+MQTTPUB {...}" / "< OK"   '>'=发 '<'=收
 */
#ifndef __COMM_LOG_H
#define __COMM_LOG_H

#include <stdint.h>

#define COMMLOG_CH_N       3U    /* 通道数：0=CAN 1=485 2=MQTT */
#define COMMLOG_DEPTH_CAN  32U   /* CAN 满载时 12 条只有几毫秒历史，按样稿最大档给 32 */
#define COMMLOG_DEPTH_485  16U   /* 485 一问一答节奏，16 条够覆盖一次超时重试 */
#define COMMLOG_DEPTH_MQTT 12U   /* MQTT 是单连接 AT 串行，12 条与样稿一致 */
#define COMMLOG_DEPTH      COMMLOG_DEPTH_CAN  /* 最大档：调用方按此开快照数组 */
#define COMMLOG_LEN      37U   /* 单条文本上限（含收尾 0）= 36 字符：
                                * 36×8px=288px，日志卡可用宽 300px（308 − 左内边距 8），
                                * 原来 40 允许 39 字符=312px，长 MQTT payload 会顶出卡片 */
/**
 * 行宽账（等宽 8x16，单字符 8px）：
 *   CAN  "T351|A4010203..."   最长 21 字符 168px
 *   485  "T485|01 03 ..."     最长 28 字符 224px（固定 8 字节）
 *   MQTT "> {...}"            截断到 36 字符 288px
 */

/* 单条日志：tx=1 发方向 / 0 收方向；text 去掉方向前缀后的正文；
 * tick10 是入环时刻（单位 10ms，16 位回绕 655s）——环里最老的条目也就几十秒，
 * 导出 CSV 时用它算 "ago_ms"，让每一行有相对时间，而不是整份文件只有一个时间戳 */
typedef struct
{
    uint8_t  tx;
    uint16_t tick10;
    char     text[COMMLOG_LEN];
} CommLogItem;

/**
  * 功    能：登记一条 CAN 帧（格式化 "T351|..." 后入环）
  * 参    数：tx 1=发 0=收；id  11 位标准 ID；data  数据域；dlc  有效字节数 0~8
  * 返 回 值：无；环满时挤掉最旧一条并累加 drop 计数
  */
void CommLog_PushCan(uint8_t tx, uint32_t id, const uint8_t *data, uint8_t dlc);

/**
  * 功    能：登记一条 485 帧（格式化 "T485|01 03 ..." 后入环，最多显示前 8 字节）
  * 参    数：tx 1=发 0=收；data  帧数据（含地址与 CRC）；len  字节数
  * 返 回 值：无；环满挤旧并计数
  */
void CommLog_PushHex(uint8_t tx, const uint8_t *data, uint16_t len);

/**
  * 功    能：登记一条 MQTT 文本行（">"/"<" 前缀由本函数按 tx 加，text 原样截断）
  * 参    数：tx 1=发 0=收；text  正文（AT 行/payload 片段），NULL 忽略
  * 返 回 值：无；环满挤旧并计数
  */
void CommLog_PushText(uint8_t tx, const char *text);

/**
  * 功    能：取某通道累计入环条数（含被挤掉的），GUI 用相邻两次差值判断有无新帧
  * 参    数：ch  通道号 0~2
  * 返 回 值：累计计数（16 位回绕，GUI 只比差值，回绕无害）
  */
uint16_t CommLog_Seq(uint8_t ch);

/**
  * 功    能：取某通道累计"收方向"条数（只算 tx=0 的条目，不含自己发出的帧）
  * 参    数：ch  通道号 0~2
  * 返 回 值：累计收帧数（16 位回绕，调用方只比差值）
  * 补    充：诊断页用它判断"链路有没有回包"：485 主站模式下发送照常入环，
  *            只看 CommLog_Seq 时拔掉从站也一直有流量，看不出断链。单写者口径同 Seq。
  */
uint16_t CommLog_RxSeq(uint8_t ch);

/**
  * 功    能：清空某通道环形（CLR 按钮用）：seq 归零、条目作废；drop 统计保留
  * 参    数：ch  通道号 0~2
  * 返 回 值：无
  */
void CommLog_Clear(uint8_t ch);

/**
  * 功    能：取某通道被挤掉的条数（屏上 "drop:N" 显示用）
  * 参    数：ch  通道号 0~2
  * 返 回 值：累计丢弃计数
  * 补    充：[2026-11-28 口径] 只统计"挤掉时还没被 GUI 读走"的条目：环写满后，
  *            GUI 每 Snapshot 一次就把 readSeq 推到当时 seq，正常跟读时 drop 不涨；
  *            停在别的页面（或 HOLD 期间一直不 Snapshot）才会累加，即用户确实漏看。
  *            [2026-12-09] 诊断页不再展示这个数：它把"离开页面的时长"也算了进去，
  *            挂在常驻卡片上会一直涨，看起来像故障。硬件级丢弃请看 CanStats_t 的
  *            rx_drop/tx_drop，链路活性看 CommLog_RxSeq。接口保留给需要"漏看了多少条"的场景。
  */
uint16_t CommLog_Dropped(uint8_t ch);

/**
  * 功    能：整体拷出某通道当前环形内容（旧 -> 新 顺序）
  * 参    数：ch   通道号 0~2；out  输出数组，容量 >= COMMLOG_DEPTH
  * 返 回 值：有效条数 n（out[0..n-1] 合法，out[0] 最旧）
  */
uint16_t CommLog_Snapshot(uint8_t ch, CommLogItem out[COMMLOG_DEPTH]);

/* ── 导出到 SD（长按 CLR / 串口 "comm dump"）：GUI 只受理请求，写卡在 SdCardTask ──
 * 分工：GUI 线程调 CommDump_Request 立即返回（写卡慢会卡死界面），
 *       SdCardTask 主循环调 CommDump_TaskRun 真正落盘，GUI 再 Poll 结果。
 * 文件名固定 8.3（ffconf.h 里 _USE_LFN=0，长文件名不可用）：
 *   CM<MM><DD><序号>.CSV，序号 0~9 自动找空位，避免同一天多次导出互相覆盖。
 * 内容：# 开头的表头 + "ago_ms,dir,text"，按从旧到新排列（与屏上一致）。
 */
#define COMMDUMP_OK     0U   /*请求已受理*/
#define COMMDUMP_NOSD   1U   /*SD 未就绪*/
#define COMMDUMP_BUSY   2U   /*上一次导出还没写完*/

#define COMMDUMP_ST_OK   2U  /*Poll 返回值：写成功*/
#define COMMDUMP_ST_FAIL 3U  /*Poll 返回值：写失败（开文件/写数据错）*/

/**
  * 功    能：请求把某通道当前环形导出成 CSV（非阻塞，只置标志）
  * 参    数：ch  通道号 0=CAN 1=485 2=MQTT
  * 返 回 值：COMMDUMP_OK / COMMDUMP_NOSD / COMMDUMP_BUSY
  */
uint8_t CommDump_Request(uint8_t ch);

/**
  * 功    能：SdCardTask 主循环里调用：有请求就快照 + 写卡（每轮 20ms 调一次，无请求几乎零开销）
  * 参    数：无
  * 返 回 值：无
  */
void CommDump_TaskRun(void);

/**
  * 功    能：GUI 侧取结果（读取即清除）
  * 参    数：rows  成功时写回导出行数，可传 NULL；name  成功时写回短文件名，可传 NULL
  *            nameLen  缓冲区长度（>=14 足够）
  * 返 回 值：0=空闲无消息 1=进行中 COMMDUMP_ST_OK=成功 COMMDUMP_ST_FAIL=失败
  */
uint8_t CommDump_Poll(uint16_t *rows, char *name, uint8_t nameLen);

#endif /* __COMM_LOG_H */
