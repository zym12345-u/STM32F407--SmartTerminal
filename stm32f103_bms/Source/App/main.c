/* main.c
 * SLMC607 BMS 主程序入口（STM32F103C8T6 + BQ76920，5 串）。
 * 流程：上电配置 GPIO/I2C/USART2/TIM1 -> 唤醒 BQ -> 初始化配置与 SOC 模型 ->
 *       主循环按 100/200/500ms 节拍调度状态/MOS、采样/均衡/SOC、LED/配置回读。
 * 上下文：裸机单主循环，无 RTOS；中断只做 USART2 收字节（入环形缓冲）与 TIM1 1ms 计数。
 * 注意：初始化耗时约 1s（BQ 唤醒），期间 485 不响应；初始化失败每 500ms 自动重试。
 */
#include "stm32f10x.h"

#include "BmsBalance.h"
#include "BmsConfig.h"
#include "BmsData.h"
#include "BmsProto.h"
#include "BmsSample.h"
#include "BmsSoc.h"
#include "BmsState.h"
#include "Bq76920.h"
#include "bsp_delay.h"
#include "bsp_gpio.h"
#include "bsp_i2c.h"
#include "bsp_tick.h"
#include "bsp_usart2.h"

int main(void)
{
    uint32_t nowMs;
    uint32_t last100Ms;
    uint32_t last200Ms;
    uint32_t last500Ms;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    /* 先配板级引脚（保持供电、释放 JTAG 脚）和基础外设 */
    Gpio_Init();
    Delay_Init();
    I2CBus_Init();
    Usart2_Init(USART2_DEFAULT_BAUD);
    Tick_Init();

    /* 参数与数据模型 */
    BmsConfig_InitDefaults();
    BmsData_Init();
    BmsSoc_Init();
    BmsBalance_Init();
    BmsState_Init();

    /* BQ76920 在 SHIP 模式上电，先拉高 PB3 唤醒 1s，再初始化配置 */
    Bq76920_Wake();
    g_bmsData.initReady = (Bq76920_Init(&g_bmsConfig) == 0U) ? 1U : 0U;

    nowMs = Tick_Ms();
    last100Ms = nowMs;
    last200Ms = nowMs;
    last500Ms = nowMs;

    while (1)
    {
        /* 485 协议解析/应答放最前，保证响应及时 */
        BmsProto_Poll();

        nowMs = Tick_Ms();

        if ((uint32_t)(nowMs - last100Ms) >= 100UL)
        {
            last100Ms = nowMs;
            BmsState_Task100ms();
        }

        if ((uint32_t)(nowMs - last200Ms) >= 200UL)
        {
            last200Ms = nowMs;
            if (g_bmsData.initReady != 0U)
            {
                (void)BmsSample_Update();
                BmsState_Task200ms();
                BmsBalance_Task();
                BmsSoc_Task();
            }
        }

        if ((uint32_t)(nowMs - last500Ms) >= 500UL)
        {
            last500Ms = nowMs;
            Gpio_ToggleLed();
            (void)Bq76920_ReadConfig();

            if (g_bmsData.initReady == 0U)
            {
                if (Bq76920_Init(&g_bmsConfig) == 0U)
                {
                    g_bmsData.initReady = 1U;
                }
            }
        }
    }
}
