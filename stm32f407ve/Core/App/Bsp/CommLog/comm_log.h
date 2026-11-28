/* comm_log.h
 * 通信日志环形缓冲（CAN/485/MQTT 三通道）：各通信任务在收发点登记一行文本，
 * GUI 通信监视页（GuiCommScreen）读取显示。
 * 写侧：各通信任务上下文调用 Push*，内部关调度短临界区拷贝，无堆操作；
 * 读侧：GuiTask 用 Snapshot 整体拷出（同样临界区），避免读到撕裂条目。
 * **只允许任务上下文调用**：内部是 taskENTER_CRITICAL，ISR 里要登记请先队列投递，
 * 禁止在中断里直接调 Push*（需要 ISR 版本时另立 FROMISR 接口，不要改这两个的语义）。
 *
 * RAM：3 通道 x 12 条 x 38B ≈ 1.34KB 静态 ZI（[2026-11-27 内存预算内]）。
 * 行格式（屏内全 ASCII，等宽 8x16 渲染，单行 <=36 字符 = 288px <= 300px 卡内可用宽）：
 *   CAN : "T351|A401020304050607"   T/R + 3位hex ID + 数据hex（无空格）
 *   485 : "T485|01 03 00 00 00 02"  T485/R485 + 带空格 hex（最多 8 字节）
 *   MQTT: "> AT+MQTTPUB {...}" / "< OK"   '>'=发 '<'=收
 */
#ifndef __COMM_LOG_H
#define __COMM_LOG_H

#include <stdint.h>

#define COMMLOG_CH_N     3U    /* 通道数：0=CAN 1=485 2=MQTT */
#define COMMLOG_DEPTH    12U   /* 每通道环形深度（样稿 32/16/12 取最小档，RAM 换取足够历史） */
#define COMMLOG_LEN      37U   /* 单条文本上限（含收尾 0）= 36 字符：
                                * 36×8px=288px，日志卡可用宽 300px（308 − 左内边距 8），
                                * 原来 40 允许 39 字符=312px，长 MQTT payload 会顶出卡片 */
/**
 * 行宽账（等宽 8x16，单字符 8px）：
 *   CAN  "T351|A4010203..."   最长 21 字符 168px
 *   485  "T485|01 03 ..."     最长 28 字符 224px（固定 8 字节）
 *   MQTT "> {...}"            截断到 36 字符 288px
 */

/* 单条日志：tx=1 发方向 / 0 收方向；text 去掉方向前缀后的正文 */
typedef struct
{
    uint8_t tx;
    char    text[COMMLOG_LEN];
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
  */
uint16_t CommLog_Dropped(uint8_t ch);

/**
  * 功    能：整体拷出某通道当前环形内容（旧 -> 新 顺序）
  * 参    数：ch   通道号 0~2；out  输出数组，容量 >= COMMLOG_DEPTH
  * 返 回 值：有效条数 n（out[0..n-1] 合法，out[0] 最旧）
  */
uint16_t CommLog_Snapshot(uint8_t ch, CommLogItem out[COMMLOG_DEPTH]);

#endif /* __COMM_LOG_H */
