/* BmsData.h
 * BMS 运行时数据：采样结果、极值、SOC、均衡与系统模式。
 * 单写者：采样/状态/均衡/SOC 模块在 main 主循环里顺序写；485 协议在同上下文读，
 *         没有中断并发访问，因此读写不需要临界区。
 * 注意：电流/温度符号与单位见字段注释，组 485 帧时按协议再做编码。
 */
#ifndef __BMS_DATA_H
#define __BMS_DATA_H

#include <stdint.h>

#define BMS_CELL_MAX        15U     /* 协议最多 15 节，5S 只用前 5 节 */
#define BMS_TEMP_MAX        3U      /* 协议最多 3 路温度，BQ76920 只用 TS1 */

/* 系统工作模式（与厂家协议/原固件口径一致） */
#define BMS_MODE_SLEEP      0U
#define BMS_MODE_STANDBY    1U
#define BMS_MODE_DISCHARGE  2U
#define BMS_MODE_CHARGE     3U

/* BMS 运行时数据（全局单实例 g_bmsData） */
typedef struct BmsData {
    uint8_t  initReady;                 /* 1=BQ 初始化成功，0=未就绪 */
    uint8_t  cellCount;                 /* 有效串联节数，来自配置 */
    uint16_t cellMv[BMS_CELL_MAX];      /* 单体电压 mV，未用通道为 0 */
    uint16_t cellMaxMv;                 /* 有效串最高单体 mV */
    uint16_t cellMinMv;                 /* 有效串最低单体 mV */
    uint16_t cellDiffMv;                /* 最高 - 最低 mV */
    uint16_t packMv;                    /* 电池组总压 mV */
    int16_t  tempC10[BMS_TEMP_MAX];     /* 温度 0.1℃，有符号；含厂家 0.9 校准 */
    int16_t  tempMaxC10;                /* 有效温度点最高值 0.1℃ */
    int16_t  tempMinC10;                /* 有效温度点最低值 0.1℃ */
    int16_t  currentCs;                 /* 电流 0.01A：正=充电，负=放电 */
    uint16_t socPermille;               /* SOC 0~1000 = 0.0~100.0% */
    uint32_t balanceMask;               /* 均衡位图，bit0=第 1 串（逻辑串号） */
    uint8_t  balanceState;              /* 1=正在均衡，0=未均衡 */
    uint8_t  sysMode;                   /* BMS_MODE_xxx */
    uint8_t  commError;                 /* 1=最近一次 BQ 采样通信失败 */
} BmsData_t;

extern BmsData_t g_bmsData;

/**
  * 功    能：清零运行时数据并写入有效串数、初始模式
  * 参    数：无
  * 返 回 值：无
  * 补    充：在 BmsConfig_InitDefaults 之后调用；SOC 由 BmsSoc_Init 另行初始化
  */
void BmsData_Init(void);

#endif /* __BMS_DATA_H */
