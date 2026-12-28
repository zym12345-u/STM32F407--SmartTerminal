/* bsp_gpio.h
 * 板级固定引脚：供电保持、BQ 唤醒、ALERT 输入、运行 LED、RS485 收发方向。
 * 硬件（SLMC607）：PB5 SYS_Power（高=保持整板供电，低=断电）；
 *   PB3 BQ_Wake（高=拉高 TS1 唤醒 BQ）；PB8 ALERT 输入；PB14 LED（低=亮）；
 *   PB15 RS485 方向（高=发送，低=接收）。
 * 上下文：仅主循环 / 初始化调用；Gpio_SetPower(0) 会切断 MCU 供电，只用于船运模式。
 */
#ifndef __BSP_GPIO_H
#define __BSP_GPIO_H

#include "stm32f10x.h"

/**
  * 功    能：关闭 JTAG（保留 SWD）、配置全部板级 GPIO 到安全初始电平
  * 参    数：无
  * 返 回 值：无
  * 补    充：上电第一时间调用；先置 ODR 再配方向，避免 PB5 短暂拉低掉电
  */
void Gpio_Init(void);

/**
  * 功    能：控制整板供电保持脚 PB5
  * 参    数：on  1=拉高保持供电；0=拉低断电（进船运模式后调用）
  * 返 回 值：无
  * 补    充：拉低后 MCU 立即掉电，后续代码不再保证执行
  */
void Gpio_SetPower(uint8_t on);

/**
  * 功    能：控制 BQ76920 唤醒脚 PB3
  * 参    数：on  1=拉高（向 TS1 注入唤醒电流）；0=拉低
  * 返 回 值：无
  * 补    充：上电唤醒需保持高电平约 2s，由 Bq76920_Wake 负责时序
  */
void Gpio_SetWake(uint8_t on);

/**
  * 功    能：读取 BQ76920 ALERT 引脚 PB8 当前电平
  * 参    数：无
  * 返 回 值：1=高电平，0=低电平
  * 补    充：当前仅配置为输入，未参与保护逻辑
  */
uint8_t Gpio_GetAlert(void);

/**
  * 功    能：控制运行指示灯 PB14
  * 参    数：on  1=点亮（PB14 低）；0=熄灭（PB14 高）
  * 返 回 值：无
  * 补    充：低电平点亮
  */
void Gpio_SetLed(uint8_t on);

/**
  * 功    能：翻转运行指示灯 PB14
  * 参    数：无
  * 返 回 值：无
  * 补    充：主循环 500ms 调一次做心跳
  */
void Gpio_ToggleLed(void);

/**
  * 功    能：切换 RS485 收发器方向脚 PB15
  * 参    数：tx  1=发送（PB15 高）；0=接收（PB15 低）
  * 返 回 值：无
  * 补    充：切换时机由 bsp_usart2 在等待 TC 之后控制
  */
void Gpio_SetRs485Dir(uint8_t tx);

#endif /* __BSP_GPIO_H */
