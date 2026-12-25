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

/* 单个报警码的短名（英文，避免小字库缺字），GUI/日志用 */
const char *Alarm_Name(uint16_t code);

/* 按报警集合算最高等级，GUI 用它决定颜色 */
uint8_t Alarm_LevelOfMask(uint16_t mask);

/* 按报警集合算联锁动作（ALM_INHIBIT_*）：严重报警 → 禁充/禁放 */
uint8_t Alarm_InterlockOfMask(uint16_t mask);

/* 按报警集合算等价的 protectFlags 位（BMS_PF_*）；无对应保护位的报警返回 0 位 */
uint16_t Alarm_ProtectMaskOf(uint16_t mask);

/* 按报警集合取最高优先级的 DTC（CRITICAL 先于 WARNING，表顺序为准） */
uint16_t Alarm_PrimaryDtc(uint16_t mask);

/* 单个报警位对应的 DTC 码；未识别返回 DTC_NONE */
uint16_t Alarm_DtcOf(uint16_t code);

/* 统计集合里活动报警的个数 */
uint8_t Alarm_Count(uint16_t mask);

#endif /* __ALARM_MGR_H */
