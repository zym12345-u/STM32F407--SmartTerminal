/* bsp_gpio.c
 * 板级 GPIO 初始化与引脚操作。
 * 上下文：仅主循环 / 初始化调用，不可在中断里调用 Gpio_SetPower。
 * 注意：PB3 默认是 JTDO，必须先在 AFIO 里关闭 JTAG 才能当普通 IO 用。
 */
#include "bsp_gpio.h"

/**
  * 功    能：关闭 JTAG、释放 PB3/PB4/PA15，配置板级引脚初始状态
  * 参    数：无
  * 返 回 值：无
  * 补    充：保留 SWD（PA13/PA14）供 ST-Link 调试；PB5 先置高再配输出防掉电
  */
void Gpio_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    /* 先把输出数据寄存器写好，再切输出模式，避免上电毛刺 */
    GPIO_SetBits(GPIOB, GPIO_Pin_5 | GPIO_Pin_14);          /* 保持供电；LED 熄灭 */
    GPIO_ResetBits(GPIOB, GPIO_Pin_3 | GPIO_Pin_15);        /* BQ 唤醒拉低；485 默认接收 */

    /* PB5 供电保持 */
    gpio.GPIO_Pin = GPIO_Pin_5;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* PB3 BQ76920 唤醒 */
    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* PB8 ALERT 输入 */
    gpio.GPIO_Pin = GPIO_Pin_8;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* PB14 运行 LED，低电平点亮 */
    gpio.GPIO_Pin = GPIO_Pin_14;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* PB15 RS485 方向，默认接收 */
    gpio.GPIO_Pin = GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
}

/**
  * 功    能：控制整板供电保持脚 PB5
  * 参    数：on  1=保持供电；0=断电
  * 返 回 值：无
  * 补    充：只在进入船运模式时拉低；拉低后 MCU 掉电
  */
void Gpio_SetPower(uint8_t on)
{
    if (on != 0U)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_5);
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_5);
    }
}

/**
  * 功    能：控制 BQ76920 唤醒脚 PB3
  * 参    数：on  1=拉高唤醒；0=拉低
  * 返 回 值：无
  * 补    充：无
  */
void Gpio_SetWake(uint8_t on)
{
    if (on != 0U)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_3);
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_3);
    }
}

/**
  * 功    能：读取 ALERT 引脚 PB8 电平
  * 参    数：无
  * 返 回 值：1=高，0=低
  * 补    充：无
  */
uint8_t Gpio_GetAlert(void)
{
    return (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_8) != Bit_RESET) ? 1U : 0U;
}

/**
  * 功    能：控制运行 LED PB14
  * 参    数：on  1=点亮（低电平），0=熄灭（高电平）
  * 返 回 值：无
  * 补    充：无
  */
void Gpio_SetLed(uint8_t on)
{
    if (on != 0U)
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14);
    }
    else
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_14);
    }
}

/**
  * 功    能：翻转运行 LED PB14
  * 参    数：无
  * 返 回 值：无
  * 补    充：直接异或 ODR，读改写在同一条指令完成
  */
void Gpio_ToggleLed(void)
{
    GPIOB->ODR ^= GPIO_Pin_14;
}

/**
  * 功    能：切换 RS485 收发方向脚 PB15
  * 参    数：tx  1=发送，0=接收
  * 返 回 值：无
  * 补    充：无
  */
void Gpio_SetRs485Dir(uint8_t tx)
{
    if (tx != 0U)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_15);
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_15);
    }
}
