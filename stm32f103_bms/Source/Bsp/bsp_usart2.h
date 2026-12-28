/* bsp_usart2.h
 * RS485 串口驱动：USART2 固定 115200-8-N-1，接收中断入 256 字节环形缓冲，发送阻塞。
 * 硬件：PA2=TX（复用推挽）、PA3=RX（浮空输入）；方向脚 PB15 由 bsp_gpio 控制。
 * 注意：环形缓冲 ISR 只写 head、主循环只写 tail；Usart2_Send 会切方向并等待 TC
 *       再切回接收，仅允许主循环单线程调用（本工程在 BmsProto 响应里调用）。
 */
#ifndef __BSP_USART2_H
#define __BSP_USART2_H

#include "stm32f10x.h"

#define USART2_RX_BUF_SIZE      256U        /* 环形缓冲字节数，实际可用 255 */
#define USART2_DEFAULT_BAUD     115200UL    /* SLMC607 协议固定波特率 */

/**
  * 功    能：初始化 USART2 引脚、参数、NVIC 与 RXNE 接收中断
  * 参    数：baudrate  波特率，本工程用 USART2_DEFAULT_BAUD
  * 返 回 值：无
  * 补    充：调用前 Gpio_Init 已配好 PB15 方向脚为接收；本函数会清空接收缓冲
  */
void Usart2_Init(uint32_t baudrate);

/**
  * 功    能：阻塞发送一串字节：切发送方向 -> 逐字节发送 -> 等 TC -> 切回接收
  * 参    数：data  待发数据，NULL 直接返回；len  字节数，0 直接返回
  * 返 回 值：无
  * 补    充：51 字节在 115200 下约 4.4ms，会占住主循环这段时间；
  *           发送前后各清一次接收缓冲，丢掉回环与噪声
  */
void Usart2_Send(const uint8_t *data, uint16_t len);

/**
  * 功    能：从接收环形缓冲取 1 个字节
  * 参    数：byte  输出参数，非 NULL；缓冲空时不改写
  * 返 回 值：1=读到，0=缓冲空
  * 补    充：只允许主循环单消费者调用；多消费者会破坏 tail 单写者约定
  */
uint8_t Usart2_ReadByte(uint8_t *byte);

/**
  * 功    能：清空接收缓冲（只把 tail 拨到 head）
  * 参    数：无
  * 返 回 值：无
  * 补    充：与 ISR 写 head 并发是正常的，无需关中断
  */
void Usart2_RxFlush(void);

#endif /* __BSP_USART2_H */
