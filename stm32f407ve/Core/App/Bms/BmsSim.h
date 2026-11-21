/* BmsSim.h
 * 虚拟 AFE：没有 BQ76920 硬件时，用软件产生 BMS 数据并支持故障注入。
 * 后续接真实 AFE 时，保持本接口不变，只替换实现。
 */
#ifndef __BMS_SIM_H
#define __BMS_SIM_H

#include <stdint.h>
#include "BmsData.h"

/* 启动仿真：写默认值并创建 200ms 周期定时器，由 freertos.c 调用一次 */
void BmsSim_Init(void);

/* 取一份快照，内部临界区保护，可在任意任务调用 */
void Bms_GetSnapshot(BmsData_t *out);

/* 故障注入：单体编号从 1 开始，电压 2500~4500mV */
uint8_t BmsSim_SetCellMv(uint8_t idx1, uint16_t mv);

/* 设置电流 mA，正=放电，负=充电，范围 ±20000 */
void BmsSim_SetCurrentMa(int32_t ma);

/* 设置温度 ×10℃，编号从 1 开始，范围 -400~1000 */
uint8_t BmsSim_SetTempC10(uint8_t idx1, int16_t c10);

/* 清除保护并恢复 MOS 请求状态 */
void BmsSim_ClearFaults(void);

/* 手动设置 MOS 请求，保护触发时仍会被强制关断 */
void BmsSim_SetMos(uint8_t chg, uint8_t dsg);

#endif /* __BMS_SIM_H */
