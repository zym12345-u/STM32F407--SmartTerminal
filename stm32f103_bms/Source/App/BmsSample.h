/* BmsSample.h
 * BQ76920 测量块解码：40 字节原始数据 -> 单体电压/总压/温度/电流/极值。
 * 上下文：仅主循环 200ms 周期调用；内部一次阻塞 I2C 读（约数 ms）。
 * 注意：换算公式与厂家 V1.6 保持一致（增益 378、偏移 43、温度 0.9 校准），
 *       否则 F407 侧联调读数会与旧固件对不上。
 */
#ifndef __BMS_SAMPLE_H
#define __BMS_SAMPLE_H

#include <stdint.h>

/**
  * 功    能：读 BQ 测量块并解码更新 g_bmsData（电压/总压/温度/电流/极值）
  * 参    数：无
  * 返 回 值：0=成功；1=BQ 读失败（保留上次数据并置 commError=1）
  * 补    充：要求 Bq76920_Init 已成功（否则增益/偏移还是兜底值）
  */
uint8_t BmsSample_Update(void);

#endif /* __BMS_SAMPLE_H */
