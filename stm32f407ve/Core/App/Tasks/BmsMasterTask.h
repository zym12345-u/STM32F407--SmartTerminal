/* BmsMasterTask.h
 * F407 作为 SLMC607 BMS 的 RS485 主站：周期发 A8 11 02 01 00 44，解析 51 字节回复。
 * 只在 BMS_SOURCE_RS485=1 时创建；默认 0，保留 Modbus 从站。
 */
#ifndef __BMS_MASTER_TASK_H
#define __BMS_MASTER_TASK_H

/**
  * 功    能：创建 BMS RS485 主站任务
  * 参    数：无
  * 返 回 值：无
  * 补    充：与 ModbusTask 互斥，不能同时调用；由 freertos.c 按 BMS_SOURCE_RS485 选择
  */
void BmsMasterTask_Create(void);

#endif /* __BMS_MASTER_TASK_H */
