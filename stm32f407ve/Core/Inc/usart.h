/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart1;

extern UART_HandleTypeDef huart2;

extern UART_HandleTypeDef huart3;

/* USER CODE BEGIN Private defines */
/* USART1 TX DMA 句柄(在 usart.c 中定义,stm32f4xx_it.c 的 DMA2_Stream7_IRQHandler 需要引用) */
extern DMA_HandleTypeDef hdma_usart1_tx;
/* USER CODE END Private defines */

void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
void MX_USART3_UART_Init(void);

/* USER CODE BEGIN Prototypes */
/* 启动单字节中断接收(字节由回调投递到 CommandQueue) */
void UART1_Receive_Start(void);  /* USART1 = 板载 USB-TTL(PA9/PA10),当前命令口 */
void UART3_Receive_Start(void);  /* USART3 = PB10/PB11,RS485 物理层 */

/* 整消息原子打印(多任务日志不会互相穿插);任务上下文使用,
 * 内部完成 DMA 发送后才返回。中断/临界区内禁止调用 */
void UART_Printf(const char *fmt, ...);

/**
  * 功    能：把一段原始字节直接发到 USART1（不走日志落盘、不加帧头）
  * 参    数：buf  数据；len  字节数
  * 返 回 值：无
  * 补    充：[2026-11-29] 给串口导出文件用：512B 一块阻塞发送，115200 下约 45ms。
  *            与 UART_Printf 共用同一把锁，所以不会把别人的一行劈成两半。
  */
void UART_WriteRaw(const uint8_t *buf, uint16_t len);

/**
  * 功    能：临时静音 UART_Printf（只用 UART_WriteRaw 时用）
  * 参    数：on  1=静音，0=恢复
  * 返 回 值：无
  * 补    充：导出文件期间必须静音：传感器 1s 一行、CAN 收帧每帧一行的日志会插进
  *            原始字节流中间，把 CSV 内容搅坏。静音期日志直接丢弃（不排队）
  */
void UART_SetQuiet(uint8_t on);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

