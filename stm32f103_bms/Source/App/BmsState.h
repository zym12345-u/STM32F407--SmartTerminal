/* BmsState.h
 * 系统模式/充放电状态机、MOS 使能与船运入口。
 * 上下文：仅主循环调用；BmsState_EnterShip 会调用 Gpio_SetPower(0) 切断整板供电。
 * 注意：MOS 使能只在初始化成功后延时 1s 做一次（失败会每 100ms 重试），
 *       成功后不再自动重开，避免保护动作后被软件反复顶回。
 */
#ifndef __BMS_STATE_H
#define __BMS_STATE_H

/**
  * 功    能：初始化状态机：模式置 STANDBY，MOS 使能标志与启动延时清零
  * 参    数：无
  * 返 回 值：无
  * 补    充：需在 BmsData_Init 之后调用
  */
void BmsState_Init(void);

/**
  * 功    能：100ms 任务：初始化就绪并等待 1s 后清 OVRD_ALERT 并打开充/放电 MOS
  * 参    数：无
  * 返 回 值：无
  * 补    充：任一 I2C 步骤失败则下一拍重试，直到全部成功
  */
void BmsState_Task100ms(void);

/**
  * 功    能：200ms 任务：按 |电流| 阈值切换 充电/放电/待机/休眠 模式
  * 参    数：无
  * 返 回 值：无
  * 补    充：阈值 ±0.2A；静置持续 2h 进入逻辑休眠（MCU 不真正睡）
  */
void BmsState_Task200ms(void);

/**
  * 功    能：进入船运模式：先写 BQ SHUT 序列，再拉低 PB5 整板断电
  * 参    数：无
  * 返 回 值：无
  * 补    充：调用后整板很快掉电，只由 485 FUN=04 子命令 06 触发
  */
void BmsState_EnterShip(void);

#endif /* __BMS_STATE_H */
