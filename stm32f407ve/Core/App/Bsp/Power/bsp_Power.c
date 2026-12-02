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

    /*ADC 时钟：APB2 84MHz / 4 = 21MHz（上限 36MHz）*/
    ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;
    ADC->CCR |= ADC_CCR_TSVREFE;            /*打开内部参考与温度传感器供电*/

    __HAL_RCC_ADC1_CLK_ENABLE();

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
    uint32_t raw;
    uint32_t cal;

    if (s_ready == 0U)
    {
        return 0U;
    }

    ADC1->CR2 |= ADC_CR2_SWSTART;
    while ((ADC1->SR & ADC_SR_EOC) == 0U)
    {
    }
    raw = ADC1->DR & 0x0FFFU;

    if (raw == 0U)
    {
        return 0U;
    }

    cal = (uint32_t)(*VREFINT_CAL_ADDR);
    return (uint16_t)((3300UL * cal) / raw);
}
