/* bsp_History.h
 * 历史数据 CSV 记录：周期把传感器 + BMS 快照追加到 TF 卡。
 * 与 bsp_LogFile 共用 SdCardTask（低优先级），写卡慢不挡 GUI/WiFi。
 */
#ifndef __BSP_HISTORY_H
#define __BSP_HISTORY_H

#include <stdint.h>

#define HISTORY_OK      0U
#define HISTORY_FAIL    1U

/* 打开/创建 0:/HIST.CSV；失败不阻塞，内部会每 30s 重试 */
uint8_t History_Init(void);

/* 在主循环里周期调用：到点才采样，未到点直接返回 */
void History_TaskRun(void);

#endif /* __BSP_HISTORY_H */
