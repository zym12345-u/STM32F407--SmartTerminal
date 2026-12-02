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

#endif /* __BSP_POWER_H */
