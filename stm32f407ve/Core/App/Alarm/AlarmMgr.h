/* AlarmMgr.h
 * 报警管理：阈值判定、回差、确认、变更日志。
 * 由 MonitorTask 每 500ms 调 Alarm_Poll()，其他任务只读取快照或确认。
 */
#ifndef __ALARM_MGR_H
#define __ALARM_MGR_H

#include <stdint.h>

#include "AlarmData.h"

/* 初始化内部状态，启动时调一次 */
void Alarm_Init(void);

/* 周期判定：读 BmsData/SensorData，更新报警集合并打印变更 */
void Alarm_Poll(void);

/* 确认报警：只清未确认位，不影响仍存在的报警 */
void Alarm_Ack(uint16_t mask);

/* 确认全部活动报警 */
void Alarm_AckAll(void);

/* 取快照，内部临界区保护，可在任意任务调用 */
void Alarm_GetSnapshot(AlarmSnapshot_t *out);

#endif /* __ALARM_MGR_H */
