#ifndef  __BSP_XPT2046_H
#define  __BSP_XPT2046_H
/* bsp_XPT2046.h
 * 功    能：XPT2046 电阻触摸屏控制器的驱动接口——引脚宏、初始化、坐标读取、校准。
 *
 * 模块定位：Bsp 层输入设备驱动。裸机 SPI 外设不用，这里用 4 根 GPIO **软件模拟 SPI**
 *           （位 bang），因为触摸屏只要几十 kHz，没必要占一个硬件 SPI 通道。
 *
 * 硬    件：CS=PD13 CLK=PE0 MOSI=PE2 MISO=PE3 IRQ=PE4。
 *           同一份宏写了两套——USE_HAL_DRIVER（本工程）与 USE_STDPERIPH_DRIVER（老标准库），
 *           切换库时不用改驱动代码，只需换编译宏。
 *
 * 术    语：XPT2046 内部是一个 12 位逐次逼近 ADC —— 它把「触摸点的电阻分压」转成数字量。
 *           电阻屏是两层导电膜，按下时上下层接触，测 X 坐标时给 X 层加电压从 Y 层取压降，
 *           测 Y 反之，所以读数叫「ADC 原始值」，要经过校准系数换算才是屏幕像素坐标。
 *
 * 数据流  ：IRQ 脚电平（按下=低）→ XPT2046_IsPressed() 查询 → GuiTask 调 GetX/GetY
 *           → LVGL 输入设备回调。本驱动**只提供读数，不做事件线程**，不占中断资源。
 *
 * 调用约束：所有函数都在任务上下文（GuiTask）调用，无阻塞等待；
 *           GetX/GetY 返回的是最近一次采样的缓存值，不是每次都重新驱动 ADC。
 */
#include "bsp_lcd_ili9341.h"
#include "stdio.h"


#ifdef USE_HAL_DRIVER                                        // HAL 库版本
#include "stm32f4xx_hal.h"
#endif

#ifdef USE_STDPERIPH_DRIVER                                  // 标准库版本
#include "stm32f4xx.h"
#endif




/* 引脚定义：GPIO 软件模拟 SPI。
 * CS  片选，低电平选中芯片，一次传输全程保持低；
 * CLK 时钟，主机（F407）产生，上升沿锁存数据；
 * MOSI 主机发命令（如 0x90=读 X、0xD0=读 Y）；MISO 芯片回 12 位 ADC 值；
 * IRQ 触摸中断输出，本驱动**只查询电平不接 EXTI**——省一个中断，GuiTask 轮询即可。
 *
 * 注意：宏分 HAL 与标准库两套写法（GPIO_PIN_4 vs GPIO_Pin_4），值语义相同，
 * 由工程头文件里的 USE_HAL_DRIVER 决定走哪套，不要两套都开。 */
#ifdef USE_HAL_DRIVER                                        // HAL 库版本
#define    XPT2046_IRQ_GPIO         GPIOE                    // 触摸手指按下指示信号(不使用外部中断)
#define    XPT2046_IRQ_PIN          GPIO_PIN_4
#define    XPT2046_IRQ_PORT_CLK     RCC_AHB1Periph_GPIOE

#define    XPT2046_CS_GPIO          GPIOD                    // 模拟 SPI_CS
#define    XPT2046_CS_PIN           GPIO_PIN_13
#define    XPT2046_CS_PORT_CLK      RCC_AHB1Periph_GPIOD

#define    XPT2046_CLK_GPIO         GPIOE                    // 模拟 SPI_CLK
#define    XPT2046_CLK_PIN          GPIO_PIN_0
#define    XPT2046_CLK_PORT_CLK     RCC_AHB1Periph_GPIOE

#define    XPT2046_MOSI_GPIO        GPIOE                    // 模拟 SPI_MOSI
#define    XPT2046_MOSI_PIN         GPIO_PIN_2
#define    XPT2046_MOSI_PORT_CLK    RCC_AHB1Periph_GPIOE

#define    XPT2046_MISO_GPIO        GPIOE                    // 模拟 SPI_MISO
#define    XPT2046_MISO_PIN         GPIO_PIN_3
#define    XPT2046_MISO_PORT_CLK    RCC_AHB1Periph_GPIOE
#endif

#ifdef USE_STDPERIPH_DRIVER                                  // 标准库版本
#define    XPT2046_IRQ_GPIO         GPIOE                    // 触摸手指按下指示信号(不使用外部中断)
#define    XPT2046_IRQ_PIN          GPIO_Pin_4
#define    XPT2046_IRQ_PORT_CLK     RCC_AHB1Periph_GPIOE

#define    XPT2046_CS_GPIO          GPIOD                    // 模拟 SPI_CS
#define    XPT2046_CS_PIN           GPIO_Pin_13
#define    XPT2046_CS_PORT_CLK      RCC_AHB1Periph_GPIOD

#define    XPT2046_CLK_GPIO         GPIOE                    // 模拟 SPI_CLK
#define    XPT2046_CLK_PIN          GPIO_Pin_0
#define    XPT2046_CLK_PORT_CLK     RCC_AHB1Periph_GPIOE

#define    XPT2046_MOSI_GPIO        GPIOE                    // 模拟 SPI_MOSI
#define    XPT2046_MOSI_PIN         GPIO_Pin_2
#define    XPT2046_MOSI_PORT_CLK    RCC_AHB1Periph_GPIOE

#define    XPT2046_MISO_GPIO        GPIOE                    // 模拟 SPI_MISO
#define    XPT2046_MISO_PIN         GPIO_Pin_3
#define    XPT2046_MISO_PORT_CLK    RCC_AHB1Periph_GPIOE
#endif



/* 对外函数声明（全部任务上下文调用，无阻塞；坐标单位=屏幕像素） */
/* 初始化引脚与校准系数；dir 0=竖屏 1=横屏，横竖屏切换会交换 X/Y 并翻转方向 */
void      XPT2046_Init (uint16_t lcdWidth, uint16_t lcdHeight, uint8_t dir );
/* 四点十字校准：依次点四个角，把 ADC→像素的线性系数写回静态区；返回 0=成功 */
uint8_t   XPT2046_ReCalibration(void);
/* 查询 IRQ 脚电平判断是否有手指按下；0=松开 1=按下（不进中断，GuiTask 主动轮询） */
uint8_t   XPT2046_IsPressed(void);
/* 当前触摸点 X 像素坐标（0~lcdWidth-1），来自最近一次采样缓存 */
uint16_t  XPT2046_GetX(void);
/* 当前触摸点 Y 像素坐标（0~lcdHeight-1），来自最近一次采样缓存 */
uint16_t  XPT2046_GetY(void);
/* 采样统计（排查触摸不准/跳动用）：call=总调用 range=超量程 wild=野值 ok=有效 */
void      XPT2046_GetStats(uint32_t *call, uint32_t *range,
                           uint32_t *wild, uint32_t *ok);
/* 最近一次原始 12 位 ADC 值（校准排查用：先看原始值稳不稳，再看系数对不对） */
void      XPT2046_GetRawAdc(uint16_t *adcX, uint16_t *adcY);
/* 触摸使能开关，初始化后默认开启；关断后 IsPressed/GetX/GetY 不再更新 */
void      XPT2046_Cmd(uint8_t status);
/* 按下/松开回调：原厂示例保留的默认实现，本工程 LVGL 输入层未挂接，一般不用 */
void      XPT2046_TouchDown(void);
void      XPT2046_TouchUp(void);




#endif
