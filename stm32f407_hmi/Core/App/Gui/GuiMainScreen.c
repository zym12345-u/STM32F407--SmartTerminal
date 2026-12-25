/* GuiMainScreen.c
 * 主屏（Apple 浅色 320×240）：状态栏 / 传感器白卡 / LED 双开关白卡 / 底部四药丸。
 * 版式口径见《DESIGN_项目GUI_Apple浅色320》§4 与《全页面样稿》主屏段，改坐标先改文档。
 * 只由 GuiTask 线程调用 lv_*，控件状态仅在本文件写。
 *
 * 屏内坐标账（1x，全部落在 320×240 内）：
 *   状态栏   (8,0)~312×22，底部 1px hairline
 *   传感器卡 (6,26) 308×108，三行各 36px，行间 1px hairline
 *   LED 卡   (6,138) 308×44，左右两格各 154 宽，中间 1px 竖 hairline
 *   四药丸   (7,186) 72×28，间距 6 → 7/85/163/241，底边余 26px 呼吸区
 */

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "main.h"
#include "lvgl.h"
#include "LEDType.h"
#include "SensorData.h"
#include "ClockData.h"
#include "AlarmMgr.h"
#include "AlarmData.h"
#include "usart.h"
#include "GuiCommon.h"
#include <stdio.h>
#include <string.h>
/* LEDQueue 由 freertos.c 中 CubeMX 生成的代码创建 */
extern osMessageQueueId_t LEDQueueHandle;

/* 主屏版式常量（与 DESIGN §4 一一对应，改版式只动这里和文档） */
#define MAIN_SCR_W          320
#define MAIN_STATUSBAR_H    22    /* 状态栏高 */
#define MAIN_CARD_X         6     /* 白卡左边距 */
#define MAIN_CARD_W         308   /* 白卡宽 = 320 - 6*2 */
#define MAIN_ROW_H          36    /* 传感器行高 */
#define MAIN_LED_H          44    /* LED 卡高 */

/* 传感器数据显示标签（单位单独一个 label，数值用等宽字体右对齐） */
static lv_obj_t *labelTemp;
static lv_obj_t *labelHumi;
static lv_obj_t *labelLight;

/* 顶部状态栏 */
static lv_obj_t *labelWifiIcon;
static lv_obj_t *labelFwVer;
static lv_obj_t *labelClock;

/* 状态栏报警胶囊：有活动报警时顶替时钟显示，点击进入报警页 */
static lv_obj_t *s_alarmChip;
static lv_obj_t *s_alarmChipTxt;

/*LED 命令投递*/

/*队列元素按值传递（8B 小消息 [2026-11-27 规约④]）：不再 malloc，投递失败无内存需释放*/
/**
  * 功    能：往 LEDQueue 投一条点灯指令。GUI 按钮点灯也走这条统一通道，不直接碰 GPIO
  * 参    数：color  目标灯，LEDColor_Green / LEDColor_Blue；state  目标状态
  * 返 回 值：无
  * 补    充：[2026-11-28 评审修复] 队列元素已由「4B 指针」改为「8B 结构体按值」，
  *            原实现把 LEDMessage* 投进 8B 槽位——LEDTask 读到的是指针字节+栈垃圾，
  *            拨开关灯不亮且每次泄漏 8B 堆。改为与 CanTask/ModbusTask/WifiMqtt 同口径。
  */
static void GUI_LedPost(LEDColor color, LEDState state)
{
  LEDMessage msg;

  msg.color = color;
  msg.state = state;
  /* 超时 0:界面线程不能被队列卡住,投不进就丢弃 */
  (void)osMessageQueuePut(LEDQueueHandle, &msg, 0U, 0U);
}

/*传感器卡片*/
/**
  * 功    能：建一行传感器：左侧色点 + 名称 + 右侧等宽数值 + 单位，返回数值 label 供 1s 刷新
  * 参    数：card 白卡父对象；y 行顶边（卡内坐标）；dotColor 色点颜色（数据语义色）
  *           labelText 名称；initVal 数值初值；unitText 单位（"°C"/"%"/"lux"）
  * 返 回 值：数值 label 指针
  * 补    充：数值用 8x16 等宽右对齐，单位量一下实际宽度再往左让，避免 "lux" 和 "%" 宽度不同导致跳位
  */
static lv_obj_t *GUI_CreateSensorRow(lv_obj_t *card, int16_t y,
                                     lv_color_t dotColor,
                                     const char *labelText,
                                     const char *initVal,
                                     const char *unitText)
{
  /* 行容器：透明，占满卡宽 */
  lv_obj_t *row = lv_obj_create(card);
  lv_obj_remove_style_all(row);
  lv_obj_set_size(row, MAIN_CARD_W, MAIN_ROW_H);
  lv_obj_set_pos(row, 0, y);
  lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

  /* 左侧 6×6 色点：颜色本身就是数据编码（温度=发方向橙/湿度=强调蓝/光照=黄） */
  lv_obj_t *dot = lv_obj_create(row);
  lv_obj_remove_style_all(dot);
  lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(dot, dotColor, 0);
  lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_size(dot, 6, 6);
  lv_obj_set_pos(dot, 10, 15);

  /* 名称：次级灰 12px */
  lv_obj_t *lbl = lv_label_create(row);
  lv_label_set_text(lbl, labelText);
  lv_obj_add_style(lbl, &Gui_Styles()->txtMuted, 0);
  lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 24, 0);

  /* 单位：次级灰 12px，贴右内边距 10 */
  lv_obj_t *unit = lv_label_create(row);
  lv_label_set_text(unit, unitText);
  lv_obj_add_style(unit, &Gui_Styles()->txtMuted, 0);
  lv_obj_align(unit, LV_ALIGN_RIGHT_MID, -10, 0);

  /* 数值：10x20 等宽右对齐，右边缘让出 单位宽 + 3px 间距 */
  lv_coord_t unitW = lv_txt_get_width(unitText, (uint32_t)strlen(unitText),
                                     BSP_Font_Ui12(), 0, LV_TEXT_FLAG_NONE);
  lv_obj_t *val = lv_label_create(row);
  lv_label_set_text(val, initVal);
  lv_obj_add_style(val, &Gui_Styles()->txtValue, 0);
  lv_obj_align(val, LV_ALIGN_RIGHT_MID, -(10 + unitW + 3), 0);

  return val;
}

/**
  * 功    能：建传感器白卡（三行 36px，行间 1px hairline）
  * 参    数：scr 主屏对象
  * 返 回 值：无
  */
static void GUI_CreateSensorCard(lv_obj_t *scr)
{
  lv_obj_t *card = lv_obj_create(scr);
  lv_obj_remove_style_all(card);
  lv_obj_add_style(card, &Gui_Styles()->cardWhite, 0);
  lv_obj_set_size(card, MAIN_CARD_W, MAIN_ROW_H * 3);
  lv_obj_set_pos(card, MAIN_CARD_X, 26);
  lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

  labelTemp  = GUI_CreateSensorRow(card, 0,          COLOR_AL_ORANGE, "TEMP",  "--.-", "°C");
  labelHumi  = GUI_CreateSensorRow(card, MAIN_ROW_H,     COLOR_AL_BLUE,   "HUMI",  "--.-", "%");
  labelLight = GUI_CreateSensorRow(card, MAIN_ROW_H * 2, COLOR_AL_YELLOW, "LIGHT", "----", "lux");

  /* 行间 1px 分隔线：整卡宽，压在行边界上 */
  for (uint8_t i = 1U; i < 3U; i++)
  {
    lv_obj_t *line = lv_obj_create(card);
    lv_obj_remove_style_all(line);
    lv_obj_add_style(line, &Gui_Styles()->hairline, 0);
    lv_obj_set_size(line, MAIN_CARD_W, 1);
    lv_obj_set_pos(line, 0, (int16_t)(MAIN_ROW_H * i));
  }
}

/**
  * 功    能：状态栏报警胶囊的点击回调：进入报警页
  * 参    数：event  未使用
  * 返 回 值：无
  */
static void AlarmChipCb(lv_event_t *event)
{
  (void)event;
  GUI_ShowAlarmScreen();
}

/**
  * 功    能：在主屏顶部建状态栏（左：绿点 + WiFi + 固件版本，右：时钟）
  * 参    数：scr  目标屏幕，主屏对象
  * 返 回 值：无
  * 补    充：绿点用 6×6 圆点对象画，不依赖字体的 "●" 字形
  */
static void GUI_CreateStatusBar(lv_obj_t *scr)
{
  /* 底部 1px hairline */
  lv_obj_t *line = lv_obj_create(scr);
  lv_obj_remove_style_all(line);
  lv_obj_add_style(line, &Gui_Styles()->hairline, 0);
  lv_obj_set_size(line, 304, 1);
  lv_obj_set_pos(line, 8, MAIN_STATUSBAR_H);

  /* 绿点：WiFi 状态指示（P0 常亮表示已连接，P1 WiFi 页接真实状态） */
  lv_obj_t *dot = lv_obj_create(scr);
  lv_obj_remove_style_all(dot);
  lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(dot, COLOR_AL_GREEN, 0);
  lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_size(dot, 6, 6);
  lv_obj_set_pos(dot, 8, 8);

  /* WiFi 文字：跟在绿点右边 4px，垂直居中对齐绿点 */
  labelWifiIcon = lv_label_create(scr);
  lv_label_set_text(labelWifiIcon, "WiFi");
  lv_obj_add_style(labelWifiIcon, &Gui_Styles()->txtMuted, 0);
  lv_obj_align_to(labelWifiIcon, dot, LV_ALIGN_OUT_RIGHT_MID, 4, 0);

  /* 固件版本：跟在 WiFi 右边 10px；不可信时自动退回编译期版本 */
  {
    uint8_t major;
    uint8_t minor;
    uint8_t fromMeta;
    char    buf[16];

    GUI_GetFwVersion(&major, &minor, &fromMeta);
    snprintf(buf, sizeof(buf), "v%u.%u", (unsigned)major, (unsigned)minor);

    labelFwVer = lv_label_create(scr);
    lv_label_set_text(labelFwVer, buf);
    lv_obj_add_style(labelFwVer, &Gui_Styles()->txtMuted, 0);
    lv_obj_align_to(labelFwVer, labelWifiIcon, LV_ALIGN_OUT_RIGHT_MID, 10, 0);

    /*上电日志留证：读完元数据后能看出这个版本号是从哪来的*/
    UART_Printf("[GUI] fw v%u.%u (%s)\n", (unsigned)major, (unsigned)minor,
                (fromMeta != 0U) ? "meta" : "compile");
  }

  /* 时钟：等宽右对齐，24h + 月/日，字符数固定所以不会左右跳 */
  labelClock = lv_label_create(scr);
  lv_label_set_text(labelClock, "syncing...");
  lv_obj_add_style(labelClock, &Gui_Styles()->txtMono, 0);
  lv_obj_align(labelClock, LV_ALIGN_TOP_RIGHT, -8, 3);

  /* 报警胶囊：默认隐藏；有活动报警时顶替时钟，点击进报警页 */
  s_alarmChip = lv_btn_create(scr);
  lv_obj_remove_style_all(s_alarmChip);
  lv_obj_add_style(s_alarmChip, &Gui_Styles()->btnWifi, 0);
  lv_obj_set_size(s_alarmChip, 62, 18);
  lv_obj_set_pos(s_alarmChip, 250, 2);
  lv_obj_set_style_bg_color(s_alarmChip, COLOR_AL_RED, 0);
  lv_obj_set_style_bg_opa(s_alarmChip, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(s_alarmChip, 0, 0);
  lv_obj_set_style_radius(s_alarmChip, 9, 0);
  lv_obj_set_style_shadow_width(s_alarmChip, 0, 0);
  lv_obj_add_event_cb(s_alarmChip, AlarmChipCb, LV_EVENT_CLICKED, NULL);

  s_alarmChipTxt = lv_label_create(s_alarmChip);
  lv_label_set_text(s_alarmChipTxt, "ALM 0");
  lv_obj_set_style_text_color(s_alarmChipTxt, lv_color_hex(0xffffff), 0);
  lv_obj_set_style_text_font(s_alarmChipTxt, BSP_Font_Ui12(), 0);
  lv_obj_center(s_alarmChipTxt);
  lv_obj_add_flag(s_alarmChip, LV_OBJ_FLAG_HIDDEN);
}

/**
  * 功    能：灯开关的事件回调：从 user_data 取出是哪个灯，投 LEDQueue
  * 参    数：event  LVGL 事件对象，user_data 存的是 LEDColor
  * 返 回 值：无
  * 补    充：实际点灯还是 LEDTask 干的，GUI 只负责把意图发出去；开关外观由 LVGL 自己按 CHECKED 画
  */
static void LedSwitchEventCb(lv_event_t *event)
{
  lv_obj_t *sw = lv_event_get_target(event);
  uint32_t color = (uint32_t)lv_obj_get_user_data(sw);
  bool on = lv_obj_has_state(sw, LV_STATE_CHECKED);

  /*板载 LED 低电平点亮：CHECKED=亮*/
  LEDState target = on ? LEDState_On : LEDState_Off;
  GUI_LedPost((LEDColor)color, target);
}

/**
  * 功    能：建一格灯控：左侧名字 + 右侧 40×20 开关（样式全按 Apple 浅色规范，无阴影）
  * 参    数：parent 父对象（LED 白卡）；x 格左边（卡内坐标）；labelText 灯名
  *           onColor 开态颜色；color 灯枚举，存 user_data 供回调取用
  * 返 回 值：无
  */
static void GUI_CreateLedCell(lv_obj_t *parent, int16_t x,
                              const char *labelText,
                              lv_color_t onColor,
                              LEDColor color)
{
  lv_obj_t *cell = lv_obj_create(parent);
  lv_obj_remove_style_all(cell);
  lv_obj_set_size(cell, 154, MAIN_LED_H);
  lv_obj_set_pos(cell, x, 0);
  lv_obj_clear_flag(cell, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *lbl = lv_label_create(cell);
  lv_label_set_text(lbl, labelText);
  lv_obj_add_style(lbl, &Gui_Styles()->txtMuted, 0);
  lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 10, 0);

  lv_obj_t *sw = lv_switch_create(cell);
  lv_obj_remove_style_all(sw);
  lv_obj_set_size(sw, 40, 20);
  lv_obj_align(sw, LV_ALIGN_RIGHT_MID, -10, 0);
  lv_obj_set_user_data(sw, (void *)(uint32_t)color);

  /* 轨 = 关态中灰，滑块 = 白 + hairline 描边，开态整条轨换成语义色 */
  lv_obj_add_style(sw, &Gui_Styles()->swTrack, LV_PART_MAIN);
  lv_obj_add_style(sw, &Gui_Styles()->swKnobLt, LV_PART_KNOB);
  lv_obj_set_style_pad_all(sw, 2, LV_PART_KNOB);      /* 20px 轨内嵌 16px 滑块 */
  lv_obj_set_style_bg_color(sw, onColor, LV_PART_INDICATOR | LV_STATE_CHECKED);
  lv_obj_set_style_bg_opa(sw, LV_OPA_COVER, LV_PART_INDICATOR | LV_STATE_CHECKED);
  lv_obj_set_style_radius(sw, LV_RADIUS_CIRCLE, LV_PART_INDICATOR | LV_STATE_CHECKED);

  /*按引脚电平设初始状态，以引脚为真相*/
  GPIO_PinState pin;
  if (color == LEDColor_Green)
    pin = HAL_GPIO_ReadPin(led_green_GPIO_Port, led_green_Pin);
  else
    pin = HAL_GPIO_ReadPin(led_blue_GPIO_Port, led_blue_Pin);
  /* 引脚低=LED亮=switch开 */
  if (pin == GPIO_PIN_RESET)
    lv_obj_add_state(sw, LV_STATE_CHECKED);

  lv_obj_add_event_cb(sw, LedSwitchEventCb, LV_EVENT_VALUE_CHANGED, NULL);
}

/**
  * 功    能：建 LED 白卡：左右两格，中间 1px 竖 hairline
  * 参    数：scr 主屏对象
  * 返 回 值：无
  */
static void GUI_CreateLedCard(lv_obj_t *scr)
{
  lv_obj_t *card = lv_obj_create(scr);
  lv_obj_remove_style_all(card);
  lv_obj_add_style(card, &Gui_Styles()->cardWhite, 0);
  lv_obj_set_size(card, MAIN_CARD_W, MAIN_LED_H);
  lv_obj_set_pos(card, MAIN_CARD_X, 138);
  lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

  GUI_CreateLedCell(card, 0,   "GREEN", COLOR_AL_GREEN, LEDColor_Green);
  GUI_CreateLedCell(card, 154, "BLUE",  COLOR_AL_BLUE,  LEDColor_Blue);

  lv_obj_t *div = lv_obj_create(card);
  lv_obj_remove_style_all(div);
  lv_obj_add_style(div, &Gui_Styles()->hairline, 0);
  lv_obj_set_size(div, 1, MAIN_LED_H);
  lv_obj_set_pos(div, 154, 0);
}

/*主屏*/
/**
  * 功    能：把主屏整个搭起来：状态栏 + 传感器白卡 + LED 白卡 + 底部四药丸
  * 参    数：无，内部用 lv_scr_act() 取当前屏
  * 返 回 值：无
  */
void GUI_CreateMainScreen(void)
{
  lv_obj_t *scr = lv_scr_act();
  lv_obj_remove_style_all(scr);
  lv_obj_add_style(scr, &Gui_Styles()->bg, 0);

  GUI_CreateStatusBar(scr);
  GUI_CreateSensorCard(scr);
  GUI_CreateLedCard(scr);

  /* 四药丸：WiFi / BMS / OTA / DIAG 各自文件管自己的按钮与事件 */
  GUI_CreateWifiEntry(scr);
  GUI_CreateBmsEntry(scr);
  GUI_CreateUpdateEntry(scr);
  GUI_CreateDiagEntry(scr);   /* 第四颗 DIAG：进诊断页（链路健康 + 原始帧） */
}

/*传感器刷新*/
/**
  * 功    能：1s 定时器回调：把全局 g_sensorData 的最新值刷到卡片上
  * 参    数：timer  定时器句柄，未使用
  * 返 回 值：无
  * 补    充：只读不写，所以不用加锁（单写多读，各字段单独原子）；
  *            单位是独立 label，这里只改数值部分
  */
void SensorRefreshTimerCb(lv_timer_t *timer)
{
  (void)timer;
  char buf[32];
  int  intPart, decPart;

  if (g_sensorData.temp_valid)
  {
    intPart = (int)g_sensorData.temperature;
    decPart = (int)((g_sensorData.temperature - intPart) * 10.0f);
    if (decPart < 0) decPart = -decPart;
    snprintf(buf, sizeof(buf), "%d.%d", intPart, decPart);
  }
  else
  {
    snprintf(buf, sizeof(buf), "--.-");
  }
  lv_label_set_text(labelTemp, buf);

  if (g_sensorData.temp_valid)
  {
    intPart = (int)g_sensorData.humidity;
    decPart = (int)((g_sensorData.humidity - intPart) * 10.0f);
    if (decPart < 0) decPart = -decPart;
    snprintf(buf, sizeof(buf), "%d.%d", intPart, decPart);
  }
  else
  {
    snprintf(buf, sizeof(buf), "--.-");
  }
  lv_label_set_text(labelHumi, buf);

  if (g_sensorData.light_valid)
    snprintf(buf, sizeof(buf), "%d", (int)g_sensorData.light);
  else
    snprintf(buf, sizeof(buf), "----");
  lv_label_set_text(labelLight, buf);

  /* 时钟 */
  {
    ClockData_t clk;
    ClockData_Get(&clk);
    if (clk.synced)
      snprintf(buf, sizeof(buf), "%02d:%02d:%02d  %02d/%02d",
               (int)clk.hour, (int)clk.min, (int)clk.sec,
               (int)clk.month, (int)clk.day);
    else
      snprintf(buf, sizeof(buf), "syncing...");
    lv_label_set_text(labelClock, buf);
  }

  /* 报警：胶囊与报警页 1s 同步一次；无报警时胶囊隐藏、时钟恢复 */
  GUI_RefreshAlarmChip();
  GUI_RefreshAlarmScreen();

  /*主屏 OTA 入口高亮由 OTA 模块维护*/
  GUI_RefreshMainOtaEntry();
}

/**
  * 功    能：刷新状态栏报警胶囊：有报警时顶替时钟并显示条数，无报警时恢复时钟
  * 参    数：无
  * 返 回 值：无
  * 补    充：1s 周期调用；最高等级决定底色（严重红 / 告警橙），点击进报警页
  */
void GUI_RefreshAlarmChip(void)
{
  AlarmSnapshot_t snap;
  char buf[12];

  Alarm_GetSnapshot(&snap);

  if (snap.activeMask == 0U)
  {
    lv_obj_add_flag(s_alarmChip, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(labelClock, LV_OBJ_FLAG_HIDDEN);
    return;
  }

  snprintf(buf, sizeof(buf), "ALM %u", (unsigned)Alarm_Count(snap.activeMask));
  lv_label_set_text(s_alarmChipTxt, buf);
  lv_obj_set_style_bg_color(s_alarmChip,
                            (snap.highestLevel == (uint8_t)ALM_LV_CRITICAL) ? COLOR_AL_RED : COLOR_AL_ORANGE,
                            0);
  lv_obj_add_flag(labelClock, LV_OBJ_FLAG_HIDDEN);
  lv_obj_clear_flag(s_alarmChip, LV_OBJ_FLAG_HIDDEN);
}
