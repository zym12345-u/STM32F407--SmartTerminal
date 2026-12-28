/* bsp_usart2.c
 * USART2 + RS485 驱动实现：RXNE 中断单字节入环形缓冲，发送阻塞轮询。
 * 上下文：USART2_IRQHandler 为中断上下文；其余接口仅主循环调用。
 * 注意：发送等待 TC（最后一位移出）后才切回接收，避免截断帧尾。
 */
#include "bsp_usart2.h"

#include <stddef.h>

#include "bsp_gpio.h"

static uint8_t  s_rxBuf[USART2_RX_BUF_SIZE];
static volatile uint16_t s_rxHead = 0U;     /* ISR 写 */
static volatile uint16_t s_rxTail = 0U;     /* 主循环写 */

/**
  * 功    能：初始化 USART2（PA2 TX / PA3 RX，115200-8-N-1）并开启接收中断
  * 参    数：baudrate  波特率
  * 返 回 值：无
  * 补    充：中断优先级抢占 3、子优先级 3；接收缓冲在这里清空
  */
void Usart2_Init(uint32_t baudrate)
{
    USART_InitTypeDef uart;
    NVIC_InitTypeDef nvic;
    GPIO_InitTypeDef gpio;

    USART_DeInit(USART2);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA2 = USART2_TX 复用推挽 */
    gpio.GPIO_Pin = GPIO_Pin_2;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* PA3 = USART2_RX 浮空输入 */
    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    uart.USART_BaudRate = baudrate;
    uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1;
    uart.USART_Parity = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &uart);

    nvic.NVIC_IRQChannel = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 3U;
    nvic.NVIC_IRQChannelSubPriority = 3U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    Usart2_RxFlush();
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART2, ENABLE);
}

/**
  * 功    能：阻塞发送一串字节，内部切 RS485 方向
  * 参    数：data  数据首地址；len  字节数
  * 返 回 值：无
  * 补    充：发送前清接收缓冲，发完等 TC 再切回接收并再清一次
  */
void Usart2_Send(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    Usart2_RxFlush();               /* 丢弃残留帧/噪声 */
    Gpio_SetRs485Dir(1U);           /* 切到发送 */

    for (i = 0U; i < len; i++)
    {
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
        {
        }
        USART_SendData(USART2, data[i]);
    }

    /* 等最后一位完全移出移位寄存器再释放总线 */
    while (USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET)
    {
    }
    Gpio_SetRs485Dir(0U);

    Usart2_RxFlush();               /* 丢掉发送窗口内收到的回环/噪声 */
}

/**
  * 功    能：从接收环形缓冲取 1 个字节
  * 参    数：byte  输出参数
  * 返 回 值：1=取到，0=缓冲空
  * 补    充：单消费者（主循环）
  */
uint8_t Usart2_ReadByte(uint8_t *byte)
{
    if (s_rxTail == s_rxHead)
    {
        return 0U;
    }
    *byte = s_rxBuf[s_rxTail];
    s_rxTail = (uint16_t)((s_rxTail + 1U) % USART2_RX_BUF_SIZE);
    return 1U;
}

/**
  * 功    能：清空接收环形缓冲
  * 参    数：无
  * 返 回 值：无
  * 补    充：只移动 tail，不动 ISR 的 head
  */
void Usart2_RxFlush(void)
{
    s_rxTail = s_rxHead;
}

/**
  * 功    能：USART2 接收中断：读 DR 清 RXNE 并入环形缓冲
  * 参    数：无
  * 返 回 值：无
  * 补    充：缓冲满则丢弃新字节（主站超时会重发）；只写 head
  */
void USART2_IRQHandler(void)
{
    uint8_t byte;
    uint16_t next;

    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        byte = (uint8_t)USART_ReceiveData(USART2);
        next = (uint16_t)((s_rxHead + 1U) % USART2_RX_BUF_SIZE);
        if (next != s_rxTail)
        {
            s_rxBuf[s_rxHead] = byte;
            s_rxHead = next;
        }
    }
}
