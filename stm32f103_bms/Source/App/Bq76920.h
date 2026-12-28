/* Bq76920.h
 * BQ76920 驱动：I2C 带 CRC8 的寄存器块读写、上电初始化、测量读取、
 * MOS/告警/均衡/船运控制。
 * 硬件：软件 I2C（PB6=SCL, PB7=SDA），7 位地址 0x08；唤醒脚 PB3。
 * 约定：所有返回 uint8_t 的接口 0=成功、1=失败；驱动内的寄存器缓存
 *       s_regBlock 与地址 0x00~0x0B 一一对应，供 485 FUN=01/03 直接读取。
 * 上下文：仅主循环调用（初始化、200ms 采样、500ms 读配置、命令响应）。
 */
#ifndef __BQ76920_H
#define __BQ76920_H

#include <stdint.h>

#include "BmsConfig.h"

#define BQ76920_I2C_ADDR            0x08U   /* 7 位从机地址 */

/* 寄存器地址 */
#define BQ76920_REG_SYS_STAT        0x00U
#define BQ76920_REG_CELLBAL1        0x01U
#define BQ76920_REG_CELLBAL2        0x02U
#define BQ76920_REG_CELLBAL3        0x03U
#define BQ76920_REG_SYS_CTRL1       0x04U
#define BQ76920_REG_SYS_CTRL2       0x05U
#define BQ76920_REG_PROTECT1        0x06U
#define BQ76920_REG_PROTECT2        0x07U
#define BQ76920_REG_PROTECT3        0x08U
#define BQ76920_REG_OV_TRIP         0x09U
#define BQ76920_REG_UV_TRIP         0x0AU
#define BQ76920_REG_CC_CFG          0x0BU
#define BQ76920_REG_VC1_HI          0x0CU
#define BQ76920_REG_ADCGAIN1        0x50U
#define BQ76920_REG_ADCOFFSET       0x51U
#define BQ76920_REG_ADCGAIN2        0x59U

#define BQ76920_CFG_BLOCK_LEN       12U     /* 0x00~0x0B：状态+均衡+配置 */
#define BQ76920_MEAS_BLOCK_LEN      40U     /* 0x0C~0x33：15 路 VC+总压+3 路 TS+CC */

/* SYS_STAT 位定义（写 1 清除） */
#define BQ76920_STAT_OCD            0x01U
#define BQ76920_STAT_SCD            0x02U
#define BQ76920_STAT_OV             0x04U
#define BQ76920_STAT_UV             0x08U
#define BQ76920_STAT_OVRD_ALERT     0x10U   /* 锁存后会禁用 CHG/DSG 驱动 */
#define BQ76920_STAT_DEVICE_XREADY  0x20U
#define BQ76920_STAT_WAKE           0x40U
#define BQ76920_STAT_CC_READY       0x80U
#define BQ76920_STAT_CLEAR_ALERT    0x1FU   /* FUN=04 05 清告警：清低 5 个锁存位 */

/* SYS_CTRL1 位定义 */
#define BQ76920_CTRL1_SHUT_B        0x01U
#define BQ76920_CTRL1_SHUT_A        0x02U
#define BQ76920_CTRL1_TEMP_SEL      0x08U
#define BQ76920_CTRL1_ADC_EN        0x10U

/* SYS_CTRL2 位定义 */
#define BQ76920_CTRL2_CHG_ON        0x01U
#define BQ76920_CTRL2_DSG_ON        0x02U
#define BQ76920_CTRL2_CC_ONESHOT    0x20U
#define BQ76920_CTRL2_CC_EN         0x40U

/* PROTECT1 位定义 */
#define BQ76920_PROT1_RSNS          0x80U   /* 1=高量程采样电阻阈值 */

/* CC_CFG 固定配置值 */
#define BQ76920_CC_CFG_VALUE        0x19U

/* 寄存器缓存下标（与地址 0x00~0x0B 顺序一致） */
#define BQ_IDX_SYS_STAT             0U
#define BQ_IDX_CELLBAL1             1U
#define BQ_IDX_CELLBAL2             2U
#define BQ_IDX_CELLBAL3             3U
#define BQ_IDX_SYS_CTRL1            4U
#define BQ_IDX_SYS_CTRL2            5U
#define BQ_IDX_PROTECT1             6U
#define BQ_IDX_PROTECT2             7U
#define BQ_IDX_PROTECT3             8U
#define BQ_IDX_OV_TRIP              9U
#define BQ_IDX_UV_TRIP              10U
#define BQ_IDX_CC_CFG               11U

/**
  * 功    能：拉高 PB3 保持 1s 释放，把 BQ76920 从 SHIP 模式唤醒到 NORMAL
  * 参    数：无
  * 返 回 值：无
  * 补    充：阻塞 1s；只在 main 上电时调用一次
  */
void Bq76920_Wake(void);

/**
  * 功    能：初始化 BQ76920：读增益/偏置、算 OVTrip/UVTrip、写配置并回读校验
  * 参    数：cfg  运行配置（保护阈值/延时档位）
  * 返 回 值：0=成功；1=读增益失败或写配置 5 次仍校验不过
  * 补    充：成功后更新寄存器缓存并尝试清 OVRD_ALERT；失败清空缓存供主循环重试；
  *           不修改 g_bmsData，initReady 由 main 根据返回值维护
  */
uint8_t Bq76920_Init(const BmsConfig_t *cfg);

/**
  * 功    能：读 0x00~0x0B 共 12 字节到寄存器缓存（SysStatus/均衡/配置）
  * 参    数：无
  * 返 回 值：0=成功；1=I2C/CRC 失败（缓存保持不变）
  * 补    充：主循环 500ms 调一次，485 FUN=03 直接返回该缓存
  */
uint8_t Bq76920_ReadConfig(void);

/**
  * 功    能：取 12 字节寄存器缓存首地址
  * 参    数：无
  * 返 回 值：指向 BQ76920_CFG_BLOCK_LEN 字节缓存的只读指针
  * 补    充：用于 FUN=03 组帧与 FUN=01 读取增益/偏置
  */
const uint8_t *Bq76920_GetRegBlock(void);

/**
  * 功    能：读 0x0C~0x33 共 40 字节测量原始数据
  * 参    数：raw  输出缓冲，至少 BQ76920_MEAS_BLOCK_LEN 字节
  * 返 回 值：0=成功；1=I2C/CRC 失败（raw 内容不可用）
  * 补    充：含 15 路 VC、总压 BAT、TS1~TS3、CC 原始值；换算在 BmsSample 里做
  */
uint8_t Bq76920_ReadMeasRaw(uint8_t raw[BQ76920_MEAS_BLOCK_LEN]);

/**
  * 功    能：打开/关闭放电 MOS（SYS_CTRL2.DSG_ON）
  * 参    数：on  1=打开，0=关闭；其它值返回失败
  * 返 回 值：0=成功；1=参数非法或 I2C 失败
  * 补    充：先读实时 SYS_CTRL2 再改位写回，保持其它位不变；同步更新缓存
  */
uint8_t Bq76920_SetDsg(uint8_t on);

/**
  * 功    能：打开/关闭充电 MOS（SYS_CTRL2.CHG_ON）
  * 参    数：on  1=打开，0=关闭；其它值返回失败
  * 返 回 值：0=成功；1=参数非法或 I2C 失败
  * 补    充：先读实时 SYS_CTRL2 再改位写回，保持其它位不变；同步更新缓存
  */
uint8_t Bq76920_SetChg(uint8_t on);

/**
  * 功    能：写 1 清除 SYS_STAT 中对应锁存位并回读确认
  * 参    数：mask  要清除的位，如 BQ76920_STAT_OVRD_ALERT
  * 返 回 值：0=写完且回读对应位为 0；1=I2C 失败或位未清掉
  * 补    充：写 1 清除、写 0 无效；回读值同步进寄存器缓存
  */
uint8_t Bq76920_ClearStatus(uint8_t mask);

/**
  * 功    能：设置 BQ 内部均衡通道（直接写 CellBal1~3 的 15 位物理通道位图）
  * 参    数：mask  bit0=CB1 ... bit14=CB15
  * 返 回 值：0=写后回读一致；1=I2C 失败或回读不一致
  * 补    充：只认物理通道位；逻辑串号->物理通道映射在 BmsBalance 里做
  */
uint8_t Bq76920_SetBalanceMask(uint16_t mask);

/**
  * 功    能：按手册序列进入 SHIP 模式（SYS_CTRL1：SHUT_B=1 -> SHUT_A=1）
  * 参    数：无
  * 返 回 值：0=两次写均成功；1=读/写失败
  * 补    充：只写芯片，不拉低 PB5；断电由 BmsState_EnterShip 负责
  */
uint8_t Bq76920_EnterShip(void);

/**
  * 功    能：返回最近一次初始化读到的单体增益
  * 参    数：无
  * 返 回 值：增益 µV/LSB，未初始化时为厂家兜底值 365
  * 补    充：FUN=01 用
  */
uint16_t Bq76920_GetGainUv(void);

/**
  * 功    能：返回最近一次初始化读到的 ADC 偏移
  * 参    数：无
  * 返 回 值：偏移 counts，有符号；未初始化时为 0
  * 补    充：FUN=01 用；换算时当有符号数参与加减
  */
int8_t Bq76920_GetOffset(void);

#endif /* __BQ76920_H */
