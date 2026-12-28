/* BmsSoc.h
 * SOC 估算：上电/静置 OCV 查表 + 充放电安时积分（库仑计），含温度容量修正。
 * 上下文：仅主循环 200ms 周期调用；纯计算，不访问 BQ/I2C。
 * 注意：SOC 单位 0.1%，范围 0~1000；容量单位是「0.01A × 200ms 周期」。
 */
#ifndef __BMS_SOC_H
#define __BMS_SOC_H

/**
  * 功    能：按配置容量初始化 SOC（初始 100%，首次 OCV 查表会立即校正）
  * 参    数：无
  * 返 回 值：无
  * 补    充：需在 BmsConfig_InitDefaults / BmsData_Init 之后调用
  */
void BmsSoc_Init(void);

/**
  * 功    能：每 200ms 更新一次：温度容量修正 -> OCV 静置校正 -> 安时积分
  * 参    数：无
  * 返 回 值：无
  * 补    充：读取 g_bmsData 的 currentCs/sysMode/cellMinMv/cellMaxMv/tempMinC10，
  *           写回 g_bmsData.socPermille；初始化未就绪或前 5 个周期跳过
  */
void BmsSoc_Task(void);

#endif /* __BMS_SOC_H */
