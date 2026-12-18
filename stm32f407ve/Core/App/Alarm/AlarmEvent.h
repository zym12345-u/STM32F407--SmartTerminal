/* AlarmEvent.h
 * 报警事件落盘：把报警置位(SET)/清除(CLR)/确认(ACK)事件写入 0:/ALM.CSV。
 *
 * 设计约束：
 *   - 事件源分布在多个任务：MonitorTask 产生置位/清除，GUI/Modbus 产生确认；
 *     写卡只能在 SdCardTask 做，中间用 16 深队列串起来，投递方只做一次内存拷贝且不阻塞。
 *   - 队列满/未初始化时丢弃并计数，绝不反压报警逻辑（报警仍会经 UART_Printf 落 LOG.TXT）。
 *   - 无卡时降级到黑洞后端，行为与 History/LogFile 一致，串口明确说明事件被丢弃。
 * 对应计划：对话文件/02_计划/计划_企业级工程化补强_2026-12-14.md 的 P1-5。
 */
#ifndef __ALARM_EVENT_H
#define __ALARM_EVENT_H

#include <stdint.h>

/* 事件类型：与 ALM.CSV 的 event 列一一对应 */
#define ALM_EVT_SET     1U      /* 报警置位 */
#define ALM_EVT_CLR     2U      /* 报警清除 */
#define ALM_EVT_ACK     3U      /* 报警确认 */

/* 创建事件队列，启动时在 freertos.c 调一次（内核已初始化、任务尚未运行） */
void AlarmEvent_Init(void);

/* 绑定 EVT 角色并打开/创建 ALM.CSV；SdCardTask 在 SD 初始化后调用一次
 * 返回值：1=SD 文件已打开，0=无卡/打开失败（已降级黑洞后端，事件会被丢弃并计数） */
uint8_t AlarmEvent_Start(void);

/* 投递一条事件（任意任务可调，非阻塞）；code 是本次受影响报警位的掩码
 * active/unack/lv 是事件提交后的报警快照，供 CSV 记录上下文 */
void AlarmEvent_Push(uint8_t evt, uint16_t code, uint16_t active, uint16_t unack, uint8_t lv);

/* 消费队列并写卡；由 SdCardTask 主循环周期调用 */
void AlarmEvent_TaskRun(void);

/* 取因队列满丢弃的事件条数 */
uint32_t AlarmEvent_GetDropCount(void);

#endif /* __ALARM_EVENT_H */
