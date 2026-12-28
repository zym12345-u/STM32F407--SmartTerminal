/* BmsConfig.h
 * BMS 运行参数：默认值、全局配置对象、限幅与 BQ 通道映射辅助。
 * 约定：参数只在本模块初始化时写入 g_bmsConfig，其它模块只读。
 * 提示：当前参数只存 RAM，掉电恢复默认值（厂家原版也未启用 Flash 参数区）。
 */
#ifndef __BMS_CONFIG_H
#define __BMS_CONFIG_H

#include <stdint.h>

/* BMS 运行配置（各字段单位见注释，默认值对齐 SLMC607 5S 板） */
typedef struct BmsConfig {
    uint8_t  cellCount;         /* 串联节数，本板 5 */
    uint8_t  cellParallel;      /* 并联节数，本板 1 */
    uint8_t  tempNum;           /* 温度点数量，本板只用 TS1，1 路 */
    uint16_t capaRate;          /* 额定容量，单位 0.01Ah：200 = 2.00Ah */
    uint16_t shuntSpec;         /* 采样电阻规格：5mΩ 记作 5000（公式按原值除） */
    uint16_t ovThreshMv;        /* 单体过压阈值，mV */
    uint16_t uvThreshMv;        /* 单体欠压阈值，mV */
    uint8_t  scdDelay;          /* BQ 放电短路延时档位 0~3 */
    uint8_t  scdThresh;         /* BQ 放电短路阈值档位 0~7 */
    uint8_t  ocdDelay;          /* BQ 放电过流延时档位 0~7 */
    uint8_t  ocdThresh;         /* BQ 放电过流阈值档位 0~15 */
    uint8_t  uvDelay;           /* BQ 欠压保护延时档位 0~3 */
    uint8_t  ovDelay;           /* BQ 过压保护延时档位 0~3 */
    uint16_t balStartMv;        /* 允许均衡的最低单体电压，mV */
    uint16_t balDiffMv;         /* 触发均衡的最小压差，mV */
    uint8_t  balMaxCells;       /* 一轮最多同时均衡的串数 */
    uint16_t balCycleTicks;     /* 一轮均衡持续 200ms 周期数：900 ≈ 180s */
} BmsConfig_t;

extern BmsConfig_t g_bmsConfig;

/**
  * 功    能：把 g_bmsConfig 恢复为 SLMC607 默认参数（5 串、2.0Ah、4.2V/2.5V 等）
  * 参    数：无
  * 返 回 值：无
  * 补    充：上电调用一次，需早于 BmsData_Init / BmsSoc_Init / Bq76920_Init
  */
void BmsConfig_InitDefaults(void);

/**
  * 功    能：把 value 限幅到 [minValue, maxValue]
  * 参    数：value  输入值；minValue  下限；maxValue  上限
  * 返 回 值：限幅后的值
  * 补    充：要求 minValue <= maxValue
  */
uint16_t BmsConfig_ClampU16(uint16_t value, uint16_t minValue, uint16_t maxValue);

/**
  * 功    能：按当前 cellCount 返回 BQ76920 15 路 VC 通道的有效位图
  * 参    数：无
  * 返 回 值：bit0=VC1 ... bit14=VC15；5S=0x001F，4S=0x0017，3S=0x0013
  * 补    充：采样映射与均衡通道映射共用，保证逻辑串号与物理通道一致
  */
uint16_t BmsConfig_GetCellMap(void);

#endif /* __BMS_CONFIG_H */
