/* BmsBalance.h
 * 被动均衡状态机：静置且压差/最低压达标时挑电压最高的若干串，
 * 写 BQ CellBal1~3，持续约 180s 后清零重来。
 * 上下文：仅主循环 200ms 周期调用；I2C 写失败时停在 INIT 重试清零。
 */
#ifndef __BMS_BALANCE_H
#define __BMS_BALANCE_H

/**
  * 功    能：复位均衡状态机（不访问硬件）
  * 参    数：无
  * 返 回 值：无
  * 补    充：上电在 Bq76920_Init 前调用；首次任务会走 INIT 清 BQ 均衡寄存器
  */
void BmsBalance_Init(void);

/**
  * 功    能：每 200ms 推进一步均衡状态机（与厂家流程一致）
  * 参    数：无
  * 返 回 值：无
  * 补    充：更新 g_bmsData.balanceMask（逻辑位图）与 balanceState；
  *           只在 initReady=1 且 sysMode=STANDBY 时启动均衡
  */
void BmsBalance_Task(void);

#endif /* __BMS_BALANCE_H */
