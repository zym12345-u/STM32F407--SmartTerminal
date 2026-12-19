/* 主机侧单测桩：UART_Printf 重定向到测试的日志捕获函数 */
#ifndef STUB_24C02_USART_H
#define STUB_24C02_USART_H

int Stub_UartPrintf(const char *fmt, ...);
#define UART_Printf Stub_UartPrintf

#endif
