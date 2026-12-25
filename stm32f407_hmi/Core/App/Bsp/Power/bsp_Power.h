#ifndef __BSP_POWER_H
#define __BSP_POWER_H

/* bsp_Power.h
 * 供电监测：用 MCU 内部参考电压 VREFINT 反推实际 VDD，不需要任何外部元件。
 * 用途：USB 供电掉压时能看出来（5V 掉到 4.6V，3.3V 稳压余量变小），
 *      也给功耗预算提供真实工作电压；本模块不做电流测量（板上无采样电阻）。
 * 上下文：只允许任务上下文调用，单次转换阻塞几十 us。
 */

#include <stdint.h>

/**
  * 功    能：初始化 ADC1 的 VREFINT 通道（内部通道，不占外部引脚）
  * 参    数：无
  * 返 回 值：1=成功
  * 补    充：ADC 时钟取 APB2/4 = 21MHz；VREFINT 采样时间给到 480 周期，读数才稳
  */
uint8_t Power_Init(void);

/**
  * 功    能：读当前 VDD，单位毫伏
  * 参    数：无
  * 返 回 值：VDD 毫伏（约 3000~3400）；未初始化或转换失败返回 0
  * 补    充：用出厂校准值 VREFINT_CAL 换算：VDD = 3300 × CAL / 实测值，
  *            精度约 ±1%，受芯片温度影响；不适合当万用表用
  */
uint16_t Power_ReadVddMv(void);

/*──────── 功耗预算模型（3V3 侧电流系数，单位 mA）────────
 * 来源：芯片数据手册典型值 + 本板实测经验。误差约 ±30%，只用于续航预算，
 * 不能当电流表；等 INA219 接上实测后回来标定这几个数。
 * 背光是大头：100% 约 110mA，按占空比线性折算。*/
#define PWR_MA_MCU            55U   /*F407@168MHz + FSMC 刷屏 + RTOS 空转*/
#define PWR_MA_LCD            15U   /*ILI9341 逻辑与 FSMC 总线翻转*/
#define PWR_MA_BL_FULL       110U   /*背光 100%，亮度线性*/
#define PWR_MA_WIFI           30U   /*ESP8266 已连接空闲均值（发包峰值 170mA 不在内）*/
#define PWR_MA_SD              5U   /*TF 卡挂载后空闲与写的均值*/
#define PWR_MA_TRANSCEIVER    10U   /*CAN + RS485 收发器*/
#define PWR_MA_MISC            3U   /*传感器、LED、24C02*/

/**
  * 功    能：按当前工作状态估算 3V3 侧总电流
  * 参    数：blPercent  背光 0~100；wifiLinked  1=WiFi 已连接；sdReady  1=TF 卡就绪
  * 返 回 值：估算电流 mA（理论值，误差 ±30%）
  * 补    充：只做线性加权，不统计 WiFi 发包峰值与 SD 突发写，反映的是"平均功耗"
  */
uint16_t Power_EstimateMa(uint8_t blPercent, uint8_t wifiLinked, uint8_t sdReady);

#endif /* __BSP_POWER_H */
