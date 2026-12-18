/* BmsState.h
 * 充放电状态机：IDLE / CHARGE / DISCHARGE / PROTECT / RECOVER 五态。
 *
 * 迁移条件（完整状态图见 对话文件/08_规格/充放电状态机_规格_2026-12-16/spec.md）：
 *   - 任意状态 + 故障有效（硬保护 flags 或软件联锁 interlockMask 非 0）→ PROTECT
 *   - PROTECT + 故障清除 → RECOVER（记录恢复起点时间）
 *   - RECOVER + 再次故障 → PROTECT；连续稳定满 BMS_STATE_RECOVER_MS → IDLE
 *   - IDLE / CHARGE / DISCHARGE 之间按电流方向切换：
 *       I > +50mA → DISCHARGE（正=放电）
 *       I < -50mA → CHARGE（负=充电）
 *       |I| ≤ 50mA → IDLE
 *
 * 设计约束：
 *   - 只有数据源（BmsSim 仿真或 BmsProto 真板，编译开关二选一）调用 Eval，单写者；
 *   - 不直接访问 g_bmsData / 硬件；输入只有 faultActive、currentMa、nowMs；
 *   - 恢复期由时间戳算，不占定时器；nowMs 用单调毫秒时钟（osKernelGetTickCount）。
 */
#ifndef __BMS_STATE_H
#define __BMS_STATE_H

#include <stdint.h>
#include "BmsData.h"

#define BMS_STATE_CURRENT_DEADBAND_MA   50      /* |I| ≤ 50mA 判静置，与旧实现一致 */
#define BMS_STATE_RECOVER_MS            2000U   /* 恢复观察期：故障清除后稳定 2s 才回 IDLE */

/* 初始化状态机：回 IDLE，清恢复计时；启动时由 freertos.c 调一次 */
void BmsState_Init(void);

/* 周期评估状态迁移，返回新的 BmsState_t（uint8_t 便于直接写 g_bmsData.state）
 * 参数：faultActive  1=故障有效（AFE 硬保护或软件联锁），0=正常
 *       currentMa    电流 mA，正=放电，负=充电
 *       nowMs        当前单调毫秒时间戳（osKernelGetTickCount()）
 * 返回值：BMS_ST_* 之一
 * 补充：只允许数据源单写者调用；连续两次调用间隔应大于 0（至少 200ms 节拍） */
uint8_t BmsState_Eval(uint8_t faultActive, int32_t currentMa, uint32_t nowMs);

/* 取当前状态（不推进迁移），GUI/诊断/日志用 */
uint8_t BmsState_Get(void);

/* 状态短名：IDLE / CHARGE / DISCHARGE / PROTECT / RECOVER；越界返回 "?" */
const char *BmsState_Name(uint8_t state);

#endif /* __BMS_STATE_H */
