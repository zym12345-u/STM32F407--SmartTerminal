/* bsp_font_mono.h
 * 数据等宽字体组声明（4bpp 抗锯齿，字形来自 Ubuntu Mono）。
 * 8x16 给固定网格（通信页 hex / BMS 数值列），10x20 给需要大字号的读数。
 * 与 GBK16（行高 16px）混排时 10x20 行高 19px，属预期。
 */
#ifndef __BSP_FONT_MONO_H
#define __BSP_FONT_MONO_H

#include "lvgl.h"

/**
  * 功    能：取 8x16 等宽字体（步进 8px），固定网格/hex 场景用
  * 参    数：无
  * 返 回 值：LVGL 字体对象指针，生命周期同程序
  */
const lv_font_t *BSP_Font_Mono8x16(void);

/**
  * 功    能：取 10x20 等宽字体（步进 10px），主屏大号读数用
  * 参    数：无
  * 返 回 值：LVGL 字体对象指针，生命周期同程序
  */
const lv_font_t *BSP_Font_Mono10x20(void);

#endif /* __BSP_FONT_MONO_H */
