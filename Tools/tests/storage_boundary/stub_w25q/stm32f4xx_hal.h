/* 主机侧单测桩（W25Q128）：最小 HAL 类型与 SPI/GPIO 原型，实现在 w25q128_host_test.c */
#ifndef STUB_W25Q_HAL_H
#define STUB_W25Q_HAL_H

#include <stdint.h>
#include <stddef.h>

typedef enum
{
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef struct
{
    int dummy;
} SPI_TypeDef;

typedef struct
{
    int dummy;
} GPIO_TypeDef;

typedef struct
{
    uint32_t Mode;
    uint32_t Direction;
    uint32_t DataSize;
    uint32_t CLKPolarity;
    uint32_t CLKPhase;
    uint32_t NSS;
    uint32_t BaudRatePrescaler;
    uint32_t FirstBit;
    uint32_t TIMode;
    uint32_t CRCCalculation;
} SPI_InitTypeDef;

typedef struct
{
    SPI_TypeDef    *Instance;
    SPI_InitTypeDef Init;
} SPI_HandleTypeDef;

typedef struct
{
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
    uint32_t Alternate;
} GPIO_InitTypeDef;

#define GPIOA ((GPIO_TypeDef *)0)
#define GPIOC ((GPIO_TypeDef *)0)
#define SPI1  ((SPI_TypeDef *)0)

#define GPIO_PIN_5              0x0020U
#define GPIO_PIN_6              0x0040U
#define GPIO_PIN_7              0x0080U
#define GPIO_PIN_13             0x2000U
#define GPIO_PIN_RESET          0
#define GPIO_PIN_SET            1
#define GPIO_MODE_OUTPUT_PP     1U
#define GPIO_MODE_AF_PP         2U
#define GPIO_PULLUP             1U
#define GPIO_SPEED_FREQ_VERY_HIGH 3U
#define GPIO_AF5_SPI1           5U

#define __HAL_RCC_GPIOC_CLK_ENABLE()   do { } while (0)
#define __HAL_RCC_GPIOA_CLK_ENABLE()   do { } while (0)
#define __HAL_RCC_SPI1_CLK_ENABLE()    do { } while (0)

#define SPI_MODE_MASTER             1U
#define SPI_DIRECTION_2LINES        2U
#define SPI_DATASIZE_8BIT           8U
#define SPI_POLARITY_HIGH           1U
#define SPI_PHASE_2EDGE             1U
#define SPI_NSS_SOFT                1U
#define SPI_BAUDRATEPRESCALER_8     8U
#define SPI_FIRSTBIT_MSB            1U
#define SPI_TIMODE_DISABLE          0U
#define SPI_CRCCALCULATION_DISABLE  0U

/* DWT / CoreDebug：CYCCNT 由 osDelay 桩推进，SystemCoreClock=1000 时 1 周期 = 1ms */
typedef struct
{
    volatile uint32_t CTRL;
    volatile uint32_t CYCCNT;
} StubDwt_t;

typedef struct
{
    volatile uint32_t DEMCR;
} StubCoreDebug_t;

extern StubDwt_t       g_stubDwt;
extern StubCoreDebug_t g_stubCoreDebug;
extern uint32_t        SystemCoreClock;

#define DWT (&g_stubDwt)
#define CoreDebug (&g_stubCoreDebug)
#define DWT_CTRL_CYCCNTENA_Msk      0x00000001UL
#define CoreDebug_DEMCR_TRCENA_Msk  0x01000000UL

HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData,
                                          uint8_t *pRxData, uint16_t Size, uint32_t Timeout);
void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init);
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, int PinState);

#endif
