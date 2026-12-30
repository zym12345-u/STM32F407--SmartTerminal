/* BmsMaster.h
 * F407 作为 BMS RS485 主站时对外的控制入口：把 FUN=04 子命令投递给 BmsMasterTask。
 *
 * 为什么做成队列：USART3 只允许 BmsMasterTask 一个任务收发（避免主站轮询与控制帧
 * 在同一总线上撞车），CommandTask 不能直接调 RS485_Send，只能把命令投进本队列，
 * 由 BmsMasterTask 在轮询间隙串行发送并回读确认。
 *
 * 上下文：BmsMaster_PostCtrl 在任务上下文调用；仅 BMS_SOURCE_RS485=1 时有效。
 */
#ifndef __BMS_MASTER_H
#define __BMS_MASTER_H

#include <stdint.h>

/**
  * 功    能：投递一条 BMS FUN=04 控制命令（异步入队，不阻塞调用方）
  * 参    数：ctrlCmd  BMS_CTRL_* 子命令（见 BmsProto.h）
  * 返 回 值：0=已入队；1=队列未创建或已满
  * 补    充：BMS 对 FUN=04 不回帧，执行结果由 BmsMasterTask 随后读 FUN=03 回读确认
  */
uint8_t BmsMaster_PostCtrl(uint8_t ctrlCmd);

#endif /* __BMS_MASTER_H */
