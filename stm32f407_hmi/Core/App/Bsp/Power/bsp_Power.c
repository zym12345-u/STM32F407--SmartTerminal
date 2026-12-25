/* bsp_Power.c
 * VREFINT 反推 VDD 的实现。ADC1 通道 17 是内部参考，出厂校准值
 * VREFINT_CAL 存在 0x1FFF7A2A（3.3V、30℃ 下标定），因此
 *   VDD = 3300mV × VREFINT_CAL / ADC 实测值
 * 只用内部通道，不占引脚，也不和 FSMC/SPI/触摸冲突。
 * 上下文：任务内阻塞调用，单次转换几十 us，不要在中断里用。
 */

#include "bsp_Power.h"
#include "stm32f4xx_hal.h"

/*出厂校准值地址（F4 全系固定）*/
#define VREFINT_CAL_ADDR    ((volatile uint16_t *)0x1FFF7A2AU)

static uint8_t s_ready;         /*1=ADC 已配置好*/

/**
  * 功    能：初始化 ADC1：时钟、内部参考使能、通道 17 采样时间
  * 参    数：无
  * 返 回 值：1=成功
  * 补    充：CCR 里必须置 TSVREFE，否则 VREFINT 通道读不到有效值
  */
uint8_t Power_Init(void)
{
    volatile uint32_t i;

    /*先开 ADC1 时钟：ADC->CCR 是 ADC 公共寄存器，时钟没开时写入会被丢掉
     *（第一版就是先写 CCR 后开时钟，导致 TSVREFE 没生效，VDD 读成 41V）*/
    __HAL_RCC_ADC1_CLK_ENABLE();

    /*ADC 时钟：APB2 84MHz / 4 = 21MHz（上限 36MHz）*/
    ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;
    ADC->CCR |= ADC_CCR_TSVREFE;            /*打开内部参考与温度传感器供电*/

    ADC1->CR1 = 0U;                          /*12 位、单次转换*/
    ADC1->CR2 = 0U;
    ADC1->CR2 |= ADC_CR2_ADON;               /*上电*/

    for (i = 0U; i < 20000U; i++)            /*等 tSTAB 稳定（约 10us 以上）*/
    {
    }

    /*通道 17 的采样时间在 SMPR1 的 bit21~23，111 = 480 周期*/
    ADC1->SMPR1 |= (7UL << 21);
    ADC1->SQR1  = 0U;                        /*规则序列长度 = 1*/
    ADC1->SQR3  = 17UL;                      /*第 1 个转换 = VREFINT*/

    s_ready = 1U;
    return 1U;
}

/**
  * 功    能：启动一次转换并读回 VDD
  * 参    数：无
  * 返 回 值：VDD 毫伏；未初始化或读数异常返回 0
  * 补    充：读数是 12 位原始码，不在这里做平均；抖动大时由调用方多次取中值
  */
uint16_t Power_ReadVddMv(void)
{
    uint32_t raw = 0U;
    uint32_t sum = 0U;
    uint32_t cal;
    uint8_t  i;

    if (s_ready == 0U)
    {
        return 0U;
    }

    /*连采 8 次取和：单次读数有 ±3 码抖动，直接换算会让 pwr 显示的 mV 乱跳*/
    for (i = 0U; i < 8U; i++)
    {
        ADC1->CR2 |= ADC_CR2_SWSTART;
        while ((ADC1->SR & ADC_SR_EOC) == 0U)
        {
        }
        raw = ADC1->DR & 0x0FFFU;
        sum += raw;
    }

    raw = sum / 8U;
    if (raw == 0U)
    {
        return 0U;
    }

    cal = (uint32_t)(*VREFINT_CAL_ADDR);
    return (uint16_t)((3300UL * cal) / raw);
}

/**
  * 功    能：按背光/联网/存储状态估算 3V3 侧平均电流
  * 参    数：见头文件
  * 返 回 值：估算电流 mA
  * 补    充：系数集中在头文件 PWR_MA_*，改一个数就能重算全套预算
  */
uint16_t Power_EstimateMa(uint8_t blPercent, uint8_t wifiLinked, uint8_t sdReady)
{
    uint32_t ma;

    if (blPercent > 100U)
    {
        blPercent = 100U;
    }

    ma = (uint32_t)PWR_MA_MCU + PWR_MA_LCD + PWR_MA_TRANSCEIVER + PWR_MA_MISC;
    ma += ((uint32_t)PWR_MA_BL_FULL * (uint32_t)blPercent) / 100UL;

    if (wifiLinked != 0U)
    {
        ma += PWR_MA_WIFI;
    }
    if (sdReady != 0U)
    {
        ma += PWR_MA_SD;
    }

    return (uint16_t)ma;
}
