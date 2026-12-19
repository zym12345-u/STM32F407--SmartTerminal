/* 主机侧单测桩：看门狗心跳空实现 */
#ifndef STUB_W25Q_IWDG_H
#define STUB_W25Q_IWDG_H

#define WDT_TASK_STORAGE 0U

void Watchdog_Heartbeat(int task);

#endif
