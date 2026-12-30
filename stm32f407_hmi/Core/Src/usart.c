/* USER CODE BEGIN Header */
/* usart.c
 * USART1/USART2/USART3 的 HAL 初始化，以及 USART1 的 DMA 发送和 printf 重定向。
 *
 * ══════ UART 的基础（理解波特率、帧格式、为什么用 DMA）══════
 *
 * ── 异步串口「异步」在哪 ──
 *   UART 只有 TX / RX 两根线，【没有时钟线】。收发双方不发时钟，
 *   全靠事先约定的【波特率】(每秒多少个位)来对齐。
 *   所以两边波特率必须一致，而且误差要小（一般 < 2~3%），
 *   否则收到第 8、9 位时就偏到隔壁位去了，表现为乱码或校验错。
 *   对比：SPI/I2C 都有时钟线（同步），不存在这个问题 —— 这就是「同步/异步」的分界。
 *
 * ── 一帧长什么样 ──
 *   空闲时 TX 保持【高】电平。要发数据了先拉低一位，这叫【起始位】：
 *       起始位(1低) + 数据位(8) + [校验位] + 停止位(1高)
 *   接收方就是靠那个「高→低」的下降沿来判断「一帧开始了」，并据此对齐采样时刻。
 *   没有起始位的话，接收方不知道数据从哪一位开始数。
 *
 * ── 为什么发送要用 DMA ──
 *   不用 DMA 的话，每发一个字节都要：查 TXE 标志 → 写 DR 寄存器 → 等下一个。
 *   115200 下 1 个字节约 87us，CPU 就这么被占着做无意义的搬运。
 *   DMA 的活是「替 CPU 把这些字节一个个搬进 DR」，CPU 只需要配好起点和长度就能走人。
 *
 * ── 【关键】DMA 完成 ≠ 数据发完 ──
 *   DMA 搬完只代表「字节都塞进 USART 的发送寄存器了」，
 *   最后那 1~2 个字节可能还躺在【移位寄存器】里，正一位一位地往线上送。
 *   此时如果马上复用发送缓冲，尾巴就会被改掉。
 *   所以必须再等 UART 的 TC（Transmission Complete）标志 —— 那才是真的发完了。
 *   这就是 UART_Printf 里「等信号量 → 再查 DMA 计数和 TC」两重判断的原因。
 *   （做 OTA 传固件时这点更致命：没等发完就发下一包，拷进去的固件就是坏的。）
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "bsp_RS485.h"   /*s_rxByte 与 RS485_RxByteISR*/
#include "bsp_LogFile.h" /*日志异步落盘：投递到队列，由 SdCardTask 写卡*/

extern osMessageQueueId_t CommandQueueHandle;   /*ISR 向队列投递命令字节*/

DMA_HandleTypeDef hdma_usart1_tx;   /*USART1_TX 固定走 DMA2 Stream7 Channel4*/

static volatile uint8_t  uart1DmaBusy = 0U;   /*DMA 正在发送*/

/* DMA 完成信号量 + 两路发送共用的锁 */
/* ══════ 两个同步对象，解决的是【两个完全不同的问题】══════
 * 这是理解「信号量 vs 互斥锁」最直接的例子，就在同一个文件里：
 *
 * ── uart1TxDoneSem（信号量，max=1，初值 0）──
 *   用途：ISR → 任务 的【同步】。DMA 发完在中断里 release，任务在 UART_Printf 里 acquire 等。
 *   初值 0 的意思是「一开始没有信号」，任务必须等到中断释放了才拿得到。
 *   为什么不用互斥锁：这里等的是「一件事发生了」，不是「抢一个资源」。
 *   事件没有所有者，谁都能 take；而互斥锁必须「谁锁谁解」，
 *   中断里既不能拿锁也不能放锁，用它就做不成这件事。
 *
 * ── uart1PrintfMutex（互斥锁）──
 *   用途：保护 uart1PrintfBuf 这块【共享缓冲区】。多个任务都要 printf，谁拿到锁谁用这块缓冲。
 *   为什么必须用互斥锁而不是二值信号量：
 *     FreeRTOS 的互斥锁带【优先级继承】—— 低优先级任务持锁时若高优先级任务来抢，
 *     低优先级会被临时提到高优先级，赶紧干完放手。这是为了防止「优先级反转」：
 *     高优先级干等低优先级，而低优先级又被中优先级抢走 CPU，结果高优先级被饿死。
 *     普通信号量【没有】优先级继承，拿它保护共享资源就可能踩这个坑。
 *
 * 一句话区分：
 *   等某件事发生 → 信号量（二值/计数）
 *   抢某个资源用 → 互斥锁（带优先级继承）
 */
static osSemaphoreId_t uart1TxDoneSem;    /* 同步：等 DMA 发完，初值 0 = 一开始没信号 */
static osMutexId_t     uart1PrintfMutex;   /* 互斥：保护 uart1PrintfBuf，带优先级继承 */

static void UART1_DMA_Init(void);
/* USER CODE END 0 */

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */
  UART1_DMA_Init();
  /* USER CODE END USART1_Init 2 */

}
/* USART2 init function */

void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}
/* USART3 init function */

void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN USART1_MspInit 1 */
  HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);   /*优先级 5 才能在 ISR 里调队列 API*/
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspInit 0 */

  /* USER CODE END USART2_MspInit 0 */
    /* USART2 clock enable */
    __HAL_RCC_USART2_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART2 interrupt Init */
    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspInit 1 */

  /* USER CODE END USART2_MspInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspInit 0 */

  /* USER CODE END USART3_MspInit 0 */
    /* USART3 clock enable */
    __HAL_RCC_USART3_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**USART3 GPIO Configuration
    PB10     ------> USART3_TX
    PB11     ------> USART3_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* USART3 interrupt Init */
    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
  /* USER CODE BEGIN USART3_MspInit 1 */

  /* USER CODE END USART3_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspDeInit 0 */

  /* USER CODE END USART2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART2_CLK_DISABLE();

    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2|GPIO_PIN_3);

    /* USART2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspDeInit 1 */

  /* USER CODE END USART2_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspDeInit 0 */

  /* USER CODE END USART3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART3_CLK_DISABLE();

    /**USART3 GPIO Configuration
    PB10     ------> USART3_TX
    PB11     ------> USART3_RX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_10|GPIO_PIN_11);

    /* USART3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART3_IRQn);
  /* USER CODE BEGIN USART3_MspDeInit 1 */

  /* USER CODE END USART3_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
/* AC5 不关半主机，printf 里的 BKPT 0xAB 在真机上直接 HardFault */
#include <stdio.h>
#pragma import(__use_no_semihosting)
struct __FILE { int handle; };
FILE __stdout;
void _sys_exit(int x) { (void)x; }

/**
  * 功    能：把 USART1 的发送改成 DMA 方式（DMA2 的 Stream7），并建好「发送完成」信号量
  * 参    数：无
  * 返 回 值：无
  * 补    充：printf 走这条路才不用 CPU 一个字节一个字节地等
  */
static void UART1_DMA_Init(void)
{
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* 【Stream7 + Channel4 是焊死的，不能随便改】
   * STM32F4 的 DMA 请求映射是芯片内部固定连线：每个外设的每个请求只能走指定的
   * Stream/Channel 组合。USART1_TX 只有 DMA2 Stream7 Channel4 这一条路。
   * 选错了不会报错，只会「DMA 配好了但一个字节都不发」—— 这是新手最容易卡住的地方。
   * 查法：参考手册的 DMA 请求映射表（DMA1/DMA2 request mapping）。 */
  hdma_usart1_tx.Instance                 = DMA2_Stream7;
  hdma_usart1_tx.Init.Channel             = DMA_CHANNEL_4;

  hdma_usart1_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;  /* 内存 -> 外设（发送方向） */

  /* 两个递增标志的区别，理解 DMA 的关键：
   *   PeriphInc = DISABLE → 外设地址【不动】：永远往 USART1->DR 这一个地址写，
   *                          每写一次，USART 硬件自己就把数据取走发出去
   *   MemInc    = ENABLE  → 内存地址【每次加 1】：依次读 buf[0]、buf[1]…
   * 如果 MemInc 也关了，就会把同一个字节重复发 N 遍。 */
  hdma_usart1_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
  hdma_usart1_tx.Init.MemInc              = DMA_MINC_ENABLE;

  hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;  /* 按字节搬，串口是 8 位 */
  hdma_usart1_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;

  /* NORMAL（单次）而不是 CIRCULAR（循环）：
   * 循环模式传完一轮会自动从头再来，适合 ADC 连续采样、不适合「发一串就结束」的串口。 */
  hdma_usart1_tx.Init.Mode                = DMA_NORMAL;
  hdma_usart1_tx.Init.Priority            = DMA_PRIORITY_LOW;
  hdma_usart1_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;  /* 直通模式，不攒够一批再发 */
  (void)HAL_DMA_Init(&hdma_usart1_tx);

  /* 把 DMA 句柄挂到 UART 上，之后 HAL_UART_Transmit_DMA 才知道用哪条流 */
  __HAL_LINKDMA(&huart1, hdmatx, hdma_usart1_tx);

  /* 【优先级必须是 5】FreeRTOS 里 configMAX_SYSCALL_INTERRUPT_PRIORITY = 5，
   * 含义是：只有优先级【数值 >= 5】（即逻辑优先级不高于它）的中断，才允许调用
   * xxxFromISR() 这类 API。本中断里要 release 信号量，所以必须 >= 5。
   * 注意这里是反直觉的：数值越大 → 逻辑优先级越低。
   * 设成 4 的话，编译不报错，但一进中断调 API 就会触发 configASSERT 卡死。 */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

  /* 信号量初值 0，DMA 完成时 release */
  if (uart1TxDoneSem == NULL)
    uart1TxDoneSem = osSemaphoreNew(1U, 0U, NULL);
  if (uart1PrintfMutex == NULL)
    uart1PrintfMutex = osMutexNew(NULL);
}

/**
  * 功    能：ARM 编译器半主机（semihosting）模式要求的回调，用来吞掉一个字符
  * 参    数：ch  待输出字符（0~255）
  * 返 回 值：无
  * 补    充：没有它会一直等调试器，脱机运行就卡死
  */
void _ttywrch(int ch)
{
  (void)fputc(ch, &__stdout);
}

/**
  * 功    能：printf 的重定向入口：标准库每输出一个字符就调它一次，这里直接丢给 UART1
  * 参    数：ch  待发送字符（0~255）
  *            f  标准库文件指针，未使用
  * 返 回 值：int  原样返回 ch
  */
int fputc(int ch, FILE *f)
{
  (void)f;
  uint8_t c = (uint8_t)ch;

  /* 内核未启动时无并发，直接轮询 */
  if (osKernelGetState() != osKernelRunning ||
      uart1PrintfMutex == NULL || uart1TxDoneSem == NULL)
  {
    HAL_UART_Transmit(&huart1, &c, 1U, 0xFFFFU);
    return ch;
  }

  /* fputc 不能走 DMA：多放一个完成计数会让 UART_Printf 提前复用缓冲，线上出现重复字节 */
  (void)osMutexAcquire(uart1PrintfMutex, osWaitForever);
  (void)HAL_UART_Transmit(&huart1, &c, 1U, 0xFFFFU);
  (void)osMutexRelease(uart1PrintfMutex);
  return ch;
}

/* 一次 DMA 发送真正结束的回调：释放一个信号量，
 * 告诉还在等的任务「发完了，缓冲可以复用了」。只处理 USART1。 */
/* 在 DMA2_Stream7 中断里执行，属中断上下文 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uart1DmaBusy = 0U;
    if (uart1TxDoneSem != NULL)
      (void)osSemaphoreRelease(uart1TxDoneSem);
  }
}

/* 整条消息原子输出：格式化、启动 DMA、等发完都持有同一把锁，避免多任务日志穿插 */
#include <stdarg.h>
#include <string.h>
#define UART1_PRINTF_BUF_SIZE  640U
static char uart1PrintfBuf[UART1_PRINTF_BUF_SIZE];

/*[2026-11-29] 文件导出期间的静音开关：UART_WriteRaw 直发原始字节时，
 * 任何一行 printf 插进流里都会毁掉文件内容，所以导出前置 1、导出后清 0 */
static volatile uint8_t uart1Quiet = 0U;
/* 曾用它确认串口线上无交错，PC 录制侧重排所致，正常保持 0 */
#define UART_DIAG_FRAME         0
#if UART_DIAG_FRAME
#define UART1_WIRE_BUF_SIZE     (UART1_PRINTF_BUF_SIZE + 16U)
static uint8_t  uart1WireBuf[UART1_WIRE_BUF_SIZE];
static uint32_t uart1MsgSeq = 0U;
#endif

/**
  * 功    能：线程安全的串口打印：把一行格式化好 → 取互斥锁 → DMA 发出去 → 等真正发完再放锁
  * 参    数：fmt  格式串，同 printf
  *            ...  可变参数
  * 返 回 值：无
  * 补    充：整行不会被别的任务插进来切断；代价是调用期间会阻塞到发送完成
  *            RTOS 还没启动时（main 初始化阶段）走轮询发送，那条路径不取锁
  */
void UART_Printf(const char *fmt, ...)
{
  va_list ap;
  int len;

  /*文件导出期间静音：见 UART_SetQuiet 的说明*/
  if (uart1Quiet != 0U)
    return;

  /* 内核未启动时不能取锁，句柄为空会直接挂死 */
  if (osKernelGetState() != osKernelRunning ||
      uart1PrintfMutex == NULL || uart1TxDoneSem == NULL)
  {
    va_start(ap, fmt);
    len = vsnprintf(uart1PrintfBuf, sizeof(uart1PrintfBuf), fmt, ap);
    va_end(ap);

    if (len <= 0)
      return;
    if (len >= (int)sizeof(uart1PrintfBuf))
      len = (int)sizeof(uart1PrintfBuf) - 1;

    (void)HAL_UART_Transmit(&huart1, (uint8_t *)uart1PrintfBuf, (uint16_t)len, 0xFFFFU);
    return;
  }

  /* 必须先取锁再格式化：静态缓冲在锁外会被高优先级任务覆盖 */
  (void)osMutexAcquire(uart1PrintfMutex, osWaitForever);

  uint8_t *txData = (uint8_t *)uart1PrintfBuf;
  uint16_t txLen  = 0U;

  va_start(ap, fmt);
  len = vsnprintf(uart1PrintfBuf, sizeof(uart1PrintfBuf), fmt, ap);
  va_end(ap);

  /* 锁内不提前 return，漏放锁会让其它任务永久阻塞 */
  if (len > 0)
  {
    if (len >= (int)sizeof(uart1PrintfBuf))
      len = (int)sizeof(uart1PrintfBuf) - 1;
    txLen = (uint16_t)len;

#if UART_DIAG_FRAME
    {
      uint8_t xor = 0U;
      int i;
      for (i = 0; i < len; i++)
        xor ^= (uint8_t)uart1PrintfBuf[i];
      int h = snprintf((char *)uart1WireBuf, 8U, "<B%04lu>",
                       (unsigned long)(uart1MsgSeq & 0xFFFFU));
      int t = snprintf((char *)uart1WireBuf + h + len, 8U, "<E%02X>",
                       (unsigned)xor);
      memcpy(&uart1WireBuf[h], uart1PrintfBuf, (size_t)len);
      txData = uart1WireBuf;
      txLen  = (uint16_t)(h + len + t);
      uart1MsgSeq++;
    }
#endif

    /* 排空遗留计数，确保等到的一定是本次 DMA 的 TC */
    while (osSemaphoreAcquire(uart1TxDoneSem, 0U) == osOK) { ; }

    /* 等上一条 DMA 真正发完 */
    if (uart1DmaBusy)
      (void)osSemaphoreAcquire(uart1TxDoneSem, osWaitForever);

    uart1DmaBusy = 1U;
    if (HAL_UART_Transmit_DMA(&huart1, txData, txLen) == HAL_OK)
    {
      /* 以 DMA 计数清零 + TC 为准，信号量多计数也不会提前复用缓冲 */
      for (;;)
      {
        (void)osSemaphoreAcquire(uart1TxDoneSem, osWaitForever);
        if ((__HAL_DMA_GET_COUNTER(&hdma_usart1_tx) == 0U) &&
            (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) != RESET))
        {
          break;
        }
      }
    }
    uart1DmaBusy = 0U;

    /*同一份日志异步落盘：只做内存拷贝入队，SD 未就绪/队列满时直接丢弃。
     *这里仍在打印锁内，但 Push 不阻塞，不会拉长持锁时间*/
    LogFile_Push(uart1PrintfBuf, (uint16_t)len);
  }

  (void)osMutexRelease(uart1PrintfMutex);
}

/**
  * 功    能：原始字节直发（不过日志文件、不加帧头）
  * 参    数：buf  数据；len  字节数（单次建议 <=512，阻塞时间约 len/11.5 ms）
  * 返 回 值：无
  * 补    充：与 UART_Printf 共用同一把打印锁：拿不到锁时会让出 CPU，
  *            所以别人正在打的那一行不会被从中间劈开
  */
void UART_WriteRaw(const uint8_t *buf, uint16_t len)
{
  if ((buf == NULL) || (len == 0U))
    return;

  if (osKernelGetState() != osKernelRunning || uart1PrintfMutex == NULL)
  {
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 0xFFFFU);
    return;
  }

  (void)osMutexAcquire(uart1PrintfMutex, osWaitForever);
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 0xFFFFU);
  (void)osMutexRelease(uart1PrintfMutex);
}

/**
  * 功    能：打开/关闭 UART_Printf 静音
  * 参    数：on  1=静音（printf 直接返回），0=恢复
  * 返 回 值：无
  */
void UART_SetQuiet(uint8_t on)
{
  uart1Quiet = (on != 0U) ? 1U : 0U;
}

/* 单字节中断接收：USART1 字节进 CommandQueue，USART3 字节进 RS485 环形缓冲 */
static uint8_t rxData1;   /*USART1 接收缓冲*/
/* USART3 必须用 bsp_RS485.c 的 s_rxByte，另建变量会导致收到的全是 0 */

extern void RS485_RxByteISR(uint8_t byte);   /*RS485 接收环形缓冲*/

/**
  * 功    能：开始收 USART1 的数据：挂上接收中断，之后每收到一字节由回调再重新挂上
  * 参    数：无
  * 返 回 值：无
  */
void UART1_Receive_Start(void)
{
  HAL_UART_Receive_IT(&huart1, &rxData1, 1);
}

/**
  * 功    能：开始收 USART3（RS485）的数据，机制同 USART1
  * 参    数：无
  * 返 回 值：无
  */
void UART3_Receive_Start(void)
{
  HAL_UART_Receive_IT(&huart3, &s_rxByte, 1);
}

/**
  * 功    能：收到一字节的回调：把数据投进对应的消息队列，然后立刻重新挂接收
  * 参    数：huart  触发回调的串口句柄
  * 返 回 值：无
  * 补    充：忘了重挂的话就只收得到这一字节，后面全丢
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance == USART1)
  {
    (void)osMessageQueuePut(CommandQueueHandle, &rxData1, 0U, 0U);
    HAL_UART_Receive_IT(&huart1, &rxData1, 1);
  }
  else if(huart->Instance == USART3)
  {
    RS485_RxByteISR(s_rxByte);   /*必须读 s_rxByte，那才是 HAL 写入的缓冲*/
  }
}

/**
  * 功    能：串口错误回调：RS485 发生溢出/帧错后 HAL 会停掉接收，这里清标志并重新挂接收
  * 参    数：huart  触发回调的串口句柄
  * 返 回 值：无
  * 补    充：ORE 等错误会让 HAL 中止 RX 中断且不再重挂，只处理 USART3；不恢复的话
  *           总线恢复后仍只能收到 IDLE 空通知（rx len=0, drop）
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance == USART3)
  {
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    (void)HAL_UART_Receive_IT(&huart3, &s_rxByte, 1U);
  }
}
/* USER CODE END 1 */

