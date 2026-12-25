/* GuiAlarmScreen.c
 * 报警页：活动报警列表（最多 5 行）+ 全部确认 + 返回。
 * 入口在主屏状态栏的报警胶囊；页面由 GuiTask 预建、常驻复用。
 * 只由 GuiTask 线程调用 lv_*，报警数据通过 Alarm_GetSnapshot 读取。
 */
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "lvgl.h"
#include "GuiCommon.h"
#include "AlarmMgr.h"
#include "AlarmData.h"
#include <stdio.h>

#define ALM_ROW_MAX     5
#define ALM_ROW_H       30
#define ALM_CARD_X      6
#define ALM_CARD_Y      32
#define ALM_CARD_W      308
#define ALM_CARD_H      (ALM_ROW_H * ALM_ROW_MAX)

/* 报警显示顺序：先严重后一般，列表按这个顺序排 */
static const uint16_t s_order[] =
{
    ALM_BMS_OV, ALM_BMS_UV, ALM_BMS_OC, ALM_BMS_OT,
    ALM_BMS_UT, ALM_BMS_IMBALANCE, ALM_BMS_OFFLINE, ALM_SENSOR_FAULT
};
#define ALM_CODE_N      (sizeof(s_order) / sizeof(s_order[0]))

static lv_obj_t *s_alarmScr;
static lv_obj_t *s_countLbl;
static lv_obj_t *s_emptyLbl;
static lv_obj_t *s_moreLbl;
static lv_obj_t *s_row[ALM_ROW_MAX];
static lv_obj_t *s_name[ALM_ROW_MAX];
static lv_obj_t *s_level[ALM_ROW_MAX];

/**
  * 功    能：返回主屏
  * 参    数：event  未使用
  * 返 回 值：无
  */
static void AlarmBackCb(lv_event_t *event)
{
    (void)event;
    Gui_ShowMainScr();
}

/**
  * 功    能：确认全部活动报警并立即刷新列表
  * 参    数：event  未使用
  * 返 回 值：无
  * 补    充：确认只清"未确认"标记，报警仍存在时行不会消失，星号消失
  */
static void AlarmAckCb(lv_event_t *event)
{
    (void)event;
    Alarm_AckAll();
    GUI_RefreshAlarmScreen();
}

/**
  * 功    能：创建报警页
  * 参    数：无
  * 返 回 值：无
  * 补    充：由 GuiTask 启动时调用一次，页面对象常驻复用
  */
void GUI_CreateAlarmScreen(void)
{
    lv_obj_t *lbl;
    lv_obj_t *btn;
    lv_obj_t *card;
    uint8_t  i;

    s_alarmScr = lv_obj_create(NULL);
    lv_obj_remove_style_all(s_alarmScr);
    lv_obj_add_style(s_alarmScr, &Gui_Styles()->bg, 0);

    /* 标题 + 计数 */
    lbl = lv_label_create(s_alarmScr);
    lv_label_set_text(lbl, "Alarm");
    lv_obj_set_style_text_color(lbl, COLOR_AL_TEXT, 0);
    lv_obj_set_style_text_font(lbl, BSP_Font_Ui16(), 0);
    lv_obj_set_pos(lbl, 8, 4);

    s_countLbl = lv_label_create(s_alarmScr);
    lv_label_set_text(s_countLbl, "0 active");
    lv_obj_add_style(s_countLbl, &Gui_Styles()->txtMuted, 0);
    lv_obj_set_pos(s_countLbl, 92, 7);

    /* 返回按钮 */
    btn = lv_btn_create(s_alarmScr);
    lv_obj_remove_style_all(btn);
    lv_obj_add_style(btn, &Gui_Styles()->btnWifi, 0);
    lv_obj_set_size(btn, 60, 24);
    lv_obj_set_pos(btn, 252, 2);
    lv_obj_add_event_cb(btn, AlarmBackCb, LV_EVENT_CLICKED, NULL);
    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "Back");
    lv_obj_center(lbl);

    /* 列表白卡 */
    card = lv_obj_create(s_alarmScr);
    lv_obj_remove_style_all(card);
    lv_obj_add_style(card, &Gui_Styles()->cardWhite, 0);
    lv_obj_set_size(card, ALM_CARD_W, ALM_CARD_H);
    lv_obj_set_pos(card, ALM_CARD_X, ALM_CARD_Y);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    for (i = 0U; i < ALM_ROW_MAX; i++)
    {
        s_row[i] = lv_obj_create(card);
        lv_obj_remove_style_all(s_row[i]);
        lv_obj_set_size(s_row[i], ALM_CARD_W - 2, ALM_ROW_H);
        lv_obj_set_pos(s_row[i], 1, (int16_t)(i * ALM_ROW_H));
        lv_obj_clear_flag(s_row[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(s_row[i], LV_OBJ_FLAG_HIDDEN);

        s_name[i] = lv_label_create(s_row[i]);
        lv_label_set_text(s_name[i], "OV");
        lv_obj_set_style_text_color(s_name[i], COLOR_AL_TEXT, 0);
        lv_obj_set_style_text_font(s_name[i], BSP_Font_Ui12(), 0);
        lv_obj_align(s_name[i], LV_ALIGN_LEFT_MID, 10, 0);

        s_level[i] = lv_label_create(s_row[i]);
        lv_label_set_text(s_level[i], "CRIT");
        lv_obj_set_style_text_font(s_level[i], BSP_Font_Ui12(), 0);
        lv_obj_align(s_level[i], LV_ALIGN_RIGHT_MID, -10, 0);

        /* 行间 1px hairline，最后一行不画 */
        if (i < (ALM_ROW_MAX - 1U))
        {
            lv_obj_t *line = lv_obj_create(card);
            lv_obj_remove_style_all(line);
            lv_obj_add_style(line, &Gui_Styles()->hairline, 0);
            lv_obj_set_size(line, ALM_CARD_W, 1);
            lv_obj_set_pos(line, 0, (int16_t)((i + 1U) * ALM_ROW_H));
        }
    }

    /* 无报警时的占位文字 */
    s_emptyLbl = lv_label_create(card);
    lv_label_set_text(s_emptyLbl, "No active alarm");
    lv_obj_add_style(s_emptyLbl, &Gui_Styles()->txtMuted, 0);
    lv_obj_center(s_emptyLbl);

    /* 全部确认 */
    btn = lv_btn_create(s_alarmScr);
    lv_obj_remove_style_all(btn);
    lv_obj_add_style(btn, &Gui_Styles()->btnBlue, 0);
    lv_obj_set_size(btn, 148, 32);
    lv_obj_set_pos(btn, ALM_CARD_X, 194);
    lv_obj_add_event_cb(btn, AlarmAckCb, LV_EVENT_CLICKED, NULL);
    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "ACK ALL");
    lv_obj_center(lbl);

    /* 超过 5 条时的提示 */
    s_moreLbl = lv_label_create(s_alarmScr);
    lv_label_set_text(s_moreLbl, "");
    lv_obj_add_style(s_moreLbl, &Gui_Styles()->txtMuted, 0);
    lv_obj_set_pos(s_moreLbl, 178, 203);
    lv_obj_add_flag(s_moreLbl, LV_OBJ_FLAG_HIDDEN);
}

/**
  * 功    能：打开报警页
  * 参    数：无
  * 返 回 值：无
  */
void GUI_ShowAlarmScreen(void)
{
    GUI_RefreshAlarmScreen();
    lv_scr_load_anim(s_alarmScr, LV_SCR_LOAD_ANIM_FADE_ON, 150, 0, false);
}

/**
  * 功    能：用当前报警快照刷新列表
  * 参    数：无
  * 返 回 值：无
  * 补    充：1s 周期调用；未确认的报警在名字后加 *，级别用颜色区分
  */
void GUI_RefreshAlarmScreen(void)
{
    AlarmSnapshot_t snap;
    char buf[20];
    uint8_t i;
    uint8_t n = 0U;
    uint8_t total;

    if (s_alarmScr == NULL)
    {
        return;
    }

    Alarm_GetSnapshot(&snap);
    total = Alarm_Count(snap.activeMask);

    for (i = 0U; (i < ALM_CODE_N) && (n < ALM_ROW_MAX); i++)
    {
        uint16_t code = s_order[i];
        uint8_t  level;

        if ((snap.activeMask & code) == 0U)
        {
            continue;
        }

        level = Alarm_LevelOfMask(code);
        snprintf(buf, sizeof(buf), "%s%s",
                 Alarm_Name(code),
                 ((snap.unackedMask & code) != 0U) ? " *" : "");
        lv_label_set_text(s_name[n], buf);
        lv_label_set_text(s_level[n], (level == (uint8_t)ALM_LV_CRITICAL) ? "CRIT" : "WARN");
        lv_obj_set_style_text_color(s_level[n],
                                    (level == (uint8_t)ALM_LV_CRITICAL) ? COLOR_AL_RED : COLOR_AL_ORANGE,
                                    0);
        lv_obj_clear_flag(s_row[n], LV_OBJ_FLAG_HIDDEN);
        n++;
    }

    for (i = n; i < ALM_ROW_MAX; i++)
    {
        lv_obj_add_flag(s_row[i], LV_OBJ_FLAG_HIDDEN);
    }

    if (n == 0U)
    {
        lv_obj_clear_flag(s_emptyLbl, LV_OBJ_FLAG_HIDDEN);
    }
    else
    {
        lv_obj_add_flag(s_emptyLbl, LV_OBJ_FLAG_HIDDEN);
    }

    snprintf(buf, sizeof(buf), "%u active", (unsigned)total);
    lv_label_set_text(s_countLbl, buf);

    if (total > ALM_ROW_MAX)
    {
        snprintf(buf, sizeof(buf), "+%u more", (unsigned)(total - ALM_ROW_MAX));
        lv_label_set_text(s_moreLbl, buf);
        lv_obj_clear_flag(s_moreLbl, LV_OBJ_FLAG_HIDDEN);
    }
    else
    {
        lv_obj_add_flag(s_moreLbl, LV_OBJ_FLAG_HIDDEN);
    }
}
