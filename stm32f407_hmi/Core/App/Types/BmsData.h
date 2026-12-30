/* BmsData.h
 * BMS 数据模型：BMS 任务/仿真源写，GUI/Modbus/MQTT 读。
 * 当前阶段数据来自 BmsSim（虚拟 AFE），后续接真实 BQ76920 时只换数据源。
 */
#ifndef __BMS_DATA_H
#define __BMS_DATA_H

#include <stdint.h>

#define BMS_CELL_MAX        5U      /* 实际 BMS 为 5 串（SLMC607），仿真也按 5 串 */
#define BMS_TEMP_MAX        2U

/* BMS 状态机五态（P1-2），GUI/Modbus/MQTT 上报用。
 * 状态迁移规则与门限见 BmsState.c 文件头与
 * 对话文件/08_规格/充放电状态机_规格_2026-12-16/spec.md */
typedef enum
{
    BMS_ST_IDLE = 0,        /* IDLE：静置，无故障且 |I| ≤ 50mA */
    BMS_ST_CHARGE,          /* CHARGE（CHG）：充电，电流为负（< -50mA） */
    BMS_ST_DISCHARGE,       /* DISCHARGE（DSG）：放电，电流为正（> +50mA） */
    BMS_ST_PROTECT,         /* PROTECT：保护中（硬保护或软件联锁有效） */
    BMS_ST_RECOVER          /* RECOVER：故障刚清除，稳定 2s 后回 IDLE */
} BmsState_t;

/* 保护标志位，按位组合 */
#define BMS_PF_OV           0x0001U     /* 单体过压 */
#define BMS_PF_UV           0x0002U     /* 单体欠压 */
#define BMS_PF_OC           0x0004U     /* 充放电过流 */
#define BMS_PF_OT           0x0008U     /* 过温 */
#define BMS_PF_UT           0x0010U     /* 低温 */
#define BMS_PF_IMBALANCE    0x0020U     /* 压差过大（告警，不关断） */

/* BMS 快照：单写多读，读取方用 Bms_GetSnapshot() 取副本 */
typedef struct
{
    uint8_t  cellCount;                 /* 有效单体数 1~BMS_CELL_MAX */
    uint16_t cellMv[BMS_CELL_MAX];      /* 单体电压 mV */
    uint16_t packMv;                    /* 总压 mV */
    uint16_t maxCellMv;                 /* 最高单体 mV */
    uint16_t minCellMv;                 /* 最低单体 mV */
    uint16_t deltaMv;                   /* 压差 mV */
    int32_t  currentMa;                 /* 电流 mA，正=放电，负=充电 */
    int16_t  tempC10[BMS_TEMP_MAX];     /* 温度 ×10 ℃ */
    uint8_t  tempValid;                 /* TS1 温度有效：1=有效，0=传感器未接/无效 */
    uint8_t  soc;                       /* SOC 0~100 % */
    uint8_t  soh;                       /* SOH 0~100 %，当前固定 100 */
    uint8_t  state;                     /* BmsState_t */
    uint16_t protectFlags;              /* BMS_PF_* 位组合 */
    uint8_t  balanceMask;               /* 正在均衡的单体位，bit0=第 1 节 */
    uint8_t  mosChg;                    /* 充电 MOS：1=开 0=关 */
    uint8_t  mosDsg;                    /* 放电 MOS：1=开 0=关 */
    uint16_t updateSeq;                 /* 发布序号：写方每发布一帧 +1，读方据此判断数据是否还在更新 */
} BmsData_t;

/* BMS 快照实体，BmsSim 写 */
extern volatile BmsData_t g_bmsData;

#endif /* __BMS_DATA_H */
