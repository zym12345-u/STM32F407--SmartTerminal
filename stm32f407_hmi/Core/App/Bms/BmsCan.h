/* BmsCan.h
 * BMS 状态帧组包（0x301/0x302/0x303/0x304/0x307）：把 BmsData_t 快照编码成
 * 8 字节大端标准 CAN 数据帧。纯函数：不碰硬件、不调 RTOS、不加锁。
 * 调用方：CanTask 每 CAN_BMS_FRAME_GAP_MS 轮询调一帧，再经 CAN_Send 排队。
 */
#ifndef __BMS_CAN_H
#define __BMS_CAN_H

#include <stdint.h>

#include "BmsData.h"
#include "CanData.h"

/* 轮发帧序号：顺序即 CanTask 一轮里的发送顺序 */
#define BMSCAN_IDX_ELEC     0U   /* 0x301 电气量 */
#define BMSCAN_IDX_PROT     1U   /* 0x302 保护·MOS */
#define BMSCAN_IDX_CELL1    2U   /* 0x303 单体 1~4 */
#define BMSCAN_IDX_CELL2    3U   /* 0x304 单体 5~8（cellCount<=4 时跳过） */
#define BMSCAN_IDX_TEMP     4U   /* 0x307 温度·极值 */
#define BMSCAN_IDX_N        5U

/**
  * 功    能：按序号组一帧 BMS 状态帧
  * 参    数：idx  帧序号 BMSCAN_IDX_*（0~4）
  *            b    BMS 快照，不能为空
  *            out  输出帧（id/ide/rtr/dlc/rsv/data 全覆写；timestamp 由调用方填）
  * 返 回 值：1 = 已组包；0 = 参数非法或本帧按规则跳过（如 cellCount<=4 时的 0x304）
  * 补    充：全部大端；电流超 int16 范围时饱和截断；无效单体槽填 0xFFFF
  */
uint8_t BmsCan_Build(uint8_t idx, const BmsData_t *b, CanMsg_t *out);

#endif /* __BMS_CAN_H */
