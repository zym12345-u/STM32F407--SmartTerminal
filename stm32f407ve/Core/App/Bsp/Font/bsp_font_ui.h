/* bsp_font_ui.h
 * 界面比例字体声明（4bpp 抗锯齿 + SemiBold 600，字形来自 Montserrat）。
 * ui12 给标签/按钮/状态栏，ui16 给标题/数值；缺字形回落内置 montserrat_14（兜 LV_SYMBOL_*）。
 */
#ifndef __BSP_FONT_UI_H
#define __BSP_FONT_UI_H

#include "lvgl.h"

/**
  * 功    能：取 12px SemiBold 界面字体，标签/按钮/状态栏用
  * 参    数：无
  * 返 回 值：LVGL 字体对象指针，生命周期同程序
  */
const lv_font_t *BSP_Font_Ui12(void);

/**
  * 功    能：取 16px SemiBold 界面字体，标题/数值用
  * 参    数：无
  * 返 回 值：LVGL 字体对象指针，生命周期同程序
  */
const lv_font_t *BSP_Font_Ui16(void);

#endif /* __BSP_FONT_UI_H */
