/* bsp_i2c.c
 * 软件模拟 I2C 主机（PB6=SCL，PB7=SDA，开漏，外部上拉）。
 * 上下文：仅在主循环调用，时序靠 Delay_Us(2) 保证约 250kHz，不做中断/超时抢占。
 * 注意：开漏输出写 1 即释放总线，读 IDR 即可得到线上真实电平，无需切换输入模式。
 */
#include "bsp_i2c.h"

#include "bsp_delay.h"

#define I2C_SCL_HIGH()      GPIO_SetBits(GPIOB, GPIO_Pin_6)
#define I2C_SCL_LOW()       GPIO_ResetBits(GPIOB, GPIO_Pin_6)
#define I2C_SDA_HIGH()      GPIO_SetBits(GPIOB, GPIO_Pin_7)
#define I2C_SDA_LOW()       GPIO_ResetBits(GPIOB, GPIO_Pin_7)
#define I2C_SDA_READ()      GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_7)
#define I2C_HALF_US         2U      /* 半个时钟周期，2us -> 约 250kHz */
#define I2C_BYTE_GAP_US     5U      /* 字节间额外保持低电平，给 BQ 留处理时间 */

/**
  * 功    能：配置 PB6/PB7 为开漏输出并释放总线
  * 参    数：无
  * 返 回 值：无
  * 补    充：先写 ODR=1 再配模式，避免初始化瞬间把总线拉低
  */
void I2CBus_Init(void)
{
    GPIO_InitTypeDef gpio;

    I2C_SCL_HIGH();
    I2C_SDA_HIGH();

    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    I2C_SCL_HIGH();
    I2C_SDA_HIGH();
    Delay_Us(I2C_HALF_US);
}

/**
  * 功    能：产生起始条件
  * 参    数：无
  * 返 回 值：无
  * 补    充：SCL 高期间 SDA 由高变低
  */
void I2CBus_Start(void)
{
    I2C_SCL_HIGH();
    I2C_SDA_HIGH();
    Delay_Us(I2C_HALF_US);
    I2C_SDA_LOW();
    Delay_Us(I2C_HALF_US);
    I2C_SCL_LOW();
    Delay_Us(I2C_HALF_US);
}

/**
  * 功    能：产生停止条件
  * 参    数：无
  * 返 回 值：无
  * 补    充：SCL 高期间 SDA 由低变高
  */
void I2CBus_Stop(void)
{
    I2C_SCL_LOW();
    I2C_SDA_LOW();
    Delay_Us(I2C_HALF_US);
    I2C_SCL_HIGH();
    Delay_Us(I2C_HALF_US);
    I2C_SDA_HIGH();
    Delay_Us(I2C_HALF_US);
}

/**
  * 功    能：发送 1 个字节并接收从机应答
  * 参    数：data  待发送字节
  * 返 回 值：0=ACK，1=NACK
  * 补    充：第 9 个时钟释放 SDA，由从机拉低表示 ACK
  */
uint8_t I2CBus_WriteByte(uint8_t data)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0U; i < 8U; i++)
    {
        if ((data & 0x80U) != 0U)
        {
            I2C_SDA_HIGH();
        }
        else
        {
            I2C_SDA_LOW();
        }
        Delay_Us(I2C_HALF_US);
        I2C_SCL_HIGH();
        Delay_Us(I2C_HALF_US);
        I2C_SCL_LOW();
        data = (uint8_t)(data << 1);
    }

    /* 释放 SDA，拉高 SCL，采样从机 ACK */
    I2C_SDA_HIGH();
    Delay_Us(I2C_HALF_US);
    I2C_SCL_HIGH();
    Delay_Us(I2C_HALF_US);
    ack = (I2C_SDA_READ() == Bit_RESET) ? 0U : 1U;
    I2C_SCL_LOW();
    Delay_Us(I2C_HALF_US);
    Delay_Us(I2C_BYTE_GAP_US);

    return ack;
}

/**
  * 功    能：接收 1 个字节并回 ACK/NACK
  * 参    数：sendAck  1=回 ACK，0=回 NACK
  * 返 回 值：收到的字节
  * 补    充：SDA 由主机释放、从机驱动；每个时钟上升沿采样
  */
uint8_t I2CBus_ReadByte(uint8_t sendAck)
{
    uint8_t i;
    uint8_t value = 0U;

    I2C_SDA_HIGH();
    for (i = 0U; i < 8U; i++)
    {
        Delay_Us(I2C_HALF_US);
        I2C_SCL_HIGH();
        Delay_Us(I2C_HALF_US);
        value = (uint8_t)(value << 1);
        if (I2C_SDA_READ() != Bit_RESET)
        {
            value |= 0x01U;
        }
        I2C_SCL_LOW();
    }

    /* 第 9 个时钟：主机回 ACK 或 NACK */
    if (sendAck != 0U)
    {
        I2C_SDA_LOW();
    }
    else
    {
        I2C_SDA_HIGH();
    }
    Delay_Us(I2C_HALF_US);
    I2C_SCL_HIGH();
    Delay_Us(I2C_HALF_US);
    I2C_SCL_LOW();
    Delay_Us(I2C_HALF_US);
    I2C_SDA_HIGH();
    Delay_Us(I2C_BYTE_GAP_US);

    return value;
}
