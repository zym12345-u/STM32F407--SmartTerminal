/* bsp_i2c.h
 * BQ76920 专用软件 I2C 主机：PB6=SCL、PB7=SDA，开漏输出，约 250kHz。
 * 说明：只提供字节级原语（起始/停止/写字节/读字节），BQ 的 CRC8 与寄存器块
 *       组帧在 Bq76920.c 里完成；本层不认识任何具体器件。
 * 上下文：仅在主循环调用（BQ 初始化/采样/写配置），不可在中断里调用；无阻塞等待。
 */
#ifndef __BSP_I2C_H
#define __BSP_I2C_H

#include "stm32f10x.h"

/**
  * 功    能：配置 PB6/PB7 为开漏输出并释放总线
  * 参    数：无
  * 返 回 值：无
  * 补    充：调用前需已开 GPIOB 时钟（Gpio_Init 已开）；引脚需外部上拉
  */
void I2CBus_Init(void);

/**
  * 功    能：产生 I2C 起始条件（SCL 高时 SDA 下降沿）
  * 参    数：无
  * 返 回 值：无
  * 补    充：调用前总线应处于空闲（SCL/SDA 均高）
  */
void I2CBus_Start(void);

/**
  * 功    能：产生 I2C 停止条件（SCL 高时 SDA 上升沿）
  * 参    数：无
  * 返 回 值：无
  * 补    充：出错路径也要调用本函数释放总线，避免从机卡住 SDA
  */
void I2CBus_Stop(void);

/**
  * 功    能：发送 1 个字节（高位在前）并读取从机应答
  * 参    数：data  待发送字节
  * 返 回 值：0=从机 ACK；1=从机 NACK
  * 补    充：NACK 时也会把 SCL 拉低回收，调用方负责发 STOP
  */
uint8_t I2CBus_WriteByte(uint8_t data);

/**
  * 功    能：接收 1 个字节（高位在前）并按参数回 ACK/NACK
  * 参    数：sendAck  1=回 ACK（字节后继续读）；0=回 NACK（最后一个字节）
  * 返 回 值：读到的字节
  * 补    充：调用前主机必须已释放 SDA；本函数结束时会再次释放 SDA
  */
uint8_t I2CBus_ReadByte(uint8_t sendAck);

#endif /* __BSP_I2C_H */
