/* GuiBmsScreen.c
 * 电池页：SOC、总压/电流/功率、温度、单体电压与保护状态。
 * 数据来自 BmsData.h 快照（当前由 BmsSim 虚拟 AFE 产生），只读不写。
 * 所有 lv_* 只在 GuiTask 线程调用。
 */
#include "cmsis_os2.h"
#include "lvgl.h"
#include "BmsData.h"
#include "BmsSim.h"
#include "GuiCommon.h"
#include <stdio.h>

static lv_obj_t *s_bmsScr;
static lv_obj_t *s_socVal;
static lv_obj_t *s_socBar;
static lv_obj_t *s_packVal;
static lv_obj_t *s_curVal;
static lv_obj_t *s_pwrVal;
static lv_obj_t *s_stateVal;
static lv_obj_t *s_alarmVal;
static lv_obj_t *s_tempWarn;
static lv_obj_t *s_cellLbl[BMS_CELL_MAX];
static lv_obj_t *s_cellBar[BMS_CELL_MAX];

/**
  * 功    能：建一张白底圆角卡片，BMS 页各区块复用
  * 参    数：parent 父对象；x/y/w/h 位置与尺寸
  * 返 回 值：卡片对象
  */
static lv_obj_t *BmsCard(lv_obj_t *parent, int16_t x, int16_t y, int16_t w, int16_t h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_remove_style_all(card);
    lv_obj_add_style(card, &Gui_Styles()->card, 0);
    lv_obj_set_style_pad_all(card, 0, 0);   /* card 样式默认 pad_all=8 会把内容区压小，导致底部文字/进度条被裁；这里坐标已按 pad=0 留好边距 */
    lv_obj_set_size(card, w, h);
    lv_obj_set_pos(card, x, y);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    return card;
}

/**
  * 功    能：返回按钮回调：回到主屏
  * 参    数：event  未使用
  * 返 回 值：无
  */
static void BmsBackCb(lv_event_t *event)
{
    (void)event;
    Gui_ShowMainScr();
}

/**
  * 功    能：500ms 刷新电池页；不在本页时直接返回，不产生额外绘制
  * 参    数：timer  未使用
  * 返 回 值：无
  */
static void BmsRefreshTimerCb(lv_timer_t *timer)
{
    BmsData_t d;
    char buf[64];
    uint8_t i;
    static const char *const stateText[] = {"IDLE", "CHARGE", "DISCHARGE", "PROTECT", "RECOVER"};

    (void)timer;
    if (lv_scr_act() != s_bmsScr)
    {
        return;
    }

    Bms_GetSnapshot(&d);

    if (d.tempValid == 0U)
    {
        lv_obj_clear_flag(s_tempWarn, LV_OBJ_FLAG_HIDDEN);
    }
    else
    {
        lv_obj_add_flag(s_tempWarn, LV_OBJ_FLAG_HIDDEN);
    }

    snprintf(buf, sizeof(buf), "%u%%", (unsigned)d.soc);
    lv_label_set_text(s_socVal, buf);
    lv_bar_set_value(s_socBar, d.soc, LV_ANIM_OFF);

    snprintf(buf, sizeof(buf), "%u.%02u V",
             (unsigned)(d.packMv / 1000U), (unsigned)((d.packMv % 1000U) / 10U));
    lv_label_set_text(s_packVal, buf);

    {
        int32_t ma = d.currentMa;
        unsigned absMa = (unsigned)((ma < 0) ? -ma : ma);
        snprintf(buf, sizeof(buf), "%s%u.%01u A", (ma < 0) ? "-" : "",
                 absMa / 1000U, (absMa % 1000U) / 100U);
        lv_label_set_text(s_curVal, buf);

        snprintf(buf, sizeof(buf), "%ld W",
                 (long)(((int32_t)d.packMv * ma) / 1000000));
        lv_label_set_text(s_pwrVal, buf);
    }

    {
        uint8_t st = (d.state <= (uint8_t)BMS_ST_RECOVER) ? d.state : (uint8_t)BMS_ST_IDLE;
        snprintf(buf, sizeof(buf), "%s  CHG:%s  DSG:%s",
                 stateText[st], (d.mosChg != 0U) ? "ON" : "OFF",
                 (d.mosDsg != 0U) ? "ON" : "OFF");
        lv_label_set_text(s_stateVal, buf);
        lv_obj_set_style_text_color(s_stateVal,
                                    (st == (uint8_t)BMS_ST_PROTECT) ? COLOR_ACCENT_TEMP :
                                    (st == (uint8_t)BMS_ST_RECOVER) ? COLOR_AL_YELLOW :
                                    (st == (uint8_t)BMS_ST_CHARGE) ? COLOR_ACCENT_BLUE :
                                    (st == (uint8_t)BMS_ST_DISCHARGE) ? COLOR_ACCENT_GREEN :
                                    COLOR_TEXT_MUTED, 0);
    }

    if (d.protectFlags == 0U)
    {
        snprintf(buf, sizeof(buf), "OK  dV=%umV  BAL:%02X",
                 (unsigned)d.deltaMv, (unsigned)d.balanceMask);
        lv_obj_set_style_text_color(s_alarmVal, COLOR_ACCENT_GREEN_D, 0);
    }
    else
    {
        int p = 0;
        p += snprintf(&buf[p], sizeof(buf) - (size_t)p, "ALARM:");
        if ((d.protectFlags & BMS_PF_OV) != 0U) p += snprintf(&buf[p], sizeof(buf) - (size_t)p, " OV");
        if ((d.protectFlags & BMS_PF_UV) != 0U) p += snprintf(&buf[p], sizeof(buf) - (size_t)p, " UV");
        if ((d.protectFlags & BMS_PF_OC) != 0U) p += snprintf(&buf[p], sizeof(buf) - (size_t)p, " OC");
        if ((d.protectFlags & BMS_PF_OT) != 0U) p += snprintf(&buf[p], sizeof(buf) - (size_t)p, " OT");
        if ((d.protectFlags & BMS_PF_UT) != 0U) p += snprintf(&buf[p], sizeof(buf) - (size_t)p, " UT");
        if ((d.protectFlags & BMS_PF_IMBALANCE) != 0U) (void)snprintf(&buf[p], sizeof(buf) - (size_t)p, " IMB");
        lv_obj_set_style_text_color(s_alarmVal, COLOR_ACCENT_TEMP, 0);
    }
    lv_label_set_text(s_alarmVal, buf);

    for (i = 0U; i < BMS_CELL_MAX; i++)
    {
        if (i < d.cellCount)
        {
            uint16_t mv = d.cellMv[i];
            snprintf(buf, sizeof(buf), "C%u %u.%02uV",
                     (unsigned)(i + 1U), (unsigned)(mv / 1000U),
                     (unsigned)((mv % 1000U) / 10U));
            lv_label_set_text(s_cellLbl[i], buf);
            lv_bar_set_value(s_cellBar[i], mv, LV_ANIM_OFF);
            lv_obj_set_style_bg_color(s_cellBar[i],
                                      ((mv >= 4200U) || (mv <= 3100U)) ? COLOR_ACCENT_TEMP
                                                                      : COLOR_ACCENT_GREEN,
                                      LV_PART_INDICATOR);
            lv_obj_clear_flag(s_cellLbl[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(s_cellBar[i], LV_OBJ_FLAG_HIDDEN);
        }
        else
        {
            lv_obj_add_flag(s_cellLbl[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_cellBar[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
}

/**
  * 功    能：创建电池页：标题、SOC/总压卡片、状态与告警、四路单体电压
  * 参    数：无
  * 返 回 值：无
  * 补    充：由 GuiTask 在启动时调用一次，页面对象常驻复用
  */
void GUI_CreateBmsScreen(void)
{
    lv_obj_t *lbl;
    lv_obj_t *btn;
    lv_obj_t *card;
    uint8_t i;

    s_bmsScr = lv_obj_create(NULL);
    lv_obj_remove_style_all(s_bmsScr);
    lv_obj_add_style(s_bmsScr, &Gui_Styles()->bg, 0);

    lbl = lv_label_create(s_bmsScr);
    lv_label_set_text(lbl, "Battery");
    lv_obj_set_style_text_color(lbl, COLOR_TEXT, 0);
    lv_obj_set_style_text_font(lbl, BSP_Font_Ui16(), 0);
    lv_obj_set_pos(lbl, 8, 4);

    /* 标题右侧空位显示 TS1 温度传感器未接警告（不占额外行） */
    s_tempWarn = lv_label_create(s_bmsScr);
    lv_label_set_text(s_tempWarn, "NTC1 NOT CONNECTED");
    lv_obj_set_style_text_color(s_tempWarn, COLOR_ACCENT_TEMP, 0);
    lv_obj_set_style_text_font(s_tempWarn, BSP_Font_Ui12(), 0);
    lv_obj_set_pos(s_tempWarn, 78, 6);
    lv_obj_add_flag(s_tempWarn, LV_OBJ_FLAG_HIDDEN);

    btn = lv_btn_create(s_bmsScr);
    lv_obj_remove_style_all(btn);
    lv_obj_add_style(btn, &Gui_Styles()->btnWifi, 0);
    lv_obj_set_size(btn, 60, 24);
    lv_obj_set_pos(btn, 252, 2);
    lv_obj_add_event_cb(btn, BmsBackCb, LV_EVENT_CLICKED, NULL);
    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "Back");   /*[11-27] 删 LV_SYMBOL_LEFT：混排基线不齐，样稿为纯文字*/
    lv_obj_center(lbl);

    /* SOC 卡片 */
    card = BmsCard(s_bmsScr, 8, 30, 148, 64);
    lbl = lv_label_create(card);
    lv_label_set_text(lbl, "SOC");
    lv_obj_add_style(lbl, &Gui_Styles()->cardSub, 0);
    lv_obj_set_pos(lbl, 8, 4);

    s_socVal = lv_label_create(card);
    lv_label_set_text(s_socVal, "80%");
    lv_obj_set_style_text_color(s_socVal, COLOR_TEXT, 0);
    lv_obj_set_style_text_font(s_socVal, BSP_Font_Mono8x16(), 0);
    lv_obj_set_pos(s_socVal, 8, 18);

    s_socBar = lv_bar_create(card);
    lv_obj_set_size(s_socBar, 132, 10);
    lv_obj_set_pos(s_socBar, 8, 46);
    lv_bar_set_range(s_socBar, 0, 100);
    lv_bar_set_value(s_socBar, 80, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_socBar, COLOR_CARD_BORDER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_socBar, COLOR_ACCENT_GREEN, LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_socBar, 5, LV_PART_MAIN);
    lv_obj_set_style_radius(s_socBar, 5, LV_PART_INDICATOR);

    /* 总压/电流/功率卡片 */
    card = BmsCard(s_bmsScr, 164, 30, 148, 64);
    s_packVal = lv_label_create(card);
    lv_label_set_text(s_packVal, "0.00 V");
    lv_obj_set_style_text_color(s_packVal, COLOR_TEXT, 0);
    lv_obj_set_style_text_font(s_packVal, BSP_Font_Mono8x16(), 0);
    lv_obj_set_pos(s_packVal, 8, 2);

    s_curVal = lv_label_create(card);
    lv_label_set_text(s_curVal, "0.0 A");
    lv_obj_set_style_text_color(s_curVal, COLOR_AL_TEXT80, 0);
    lv_obj_set_style_text_font(s_curVal, BSP_Font_Mono8x16(), 0);
    lv_obj_set_pos(s_curVal, 8, 26);

    s_pwrVal = lv_label_create(card);
    lv_label_set_text(s_pwrVal, "0 W");
    lv_obj_set_style_text_color(s_pwrVal, COLOR_AL_TEXT80, 0);
    lv_obj_set_style_text_font(s_pwrVal, BSP_Font_Mono8x16(), 0);
    lv_obj_set_pos(s_pwrVal, 8, 46);

    /* 状态与告警 */
    s_stateVal = lv_label_create(s_bmsScr);
    lv_label_set_text(s_stateVal, "IDLE  CHG:ON  DSG:ON");
    lv_obj_set_style_text_color(s_stateVal, COLOR_TEXT_MUTED, 0);
    lv_obj_set_style_text_font(s_stateVal, BSP_Font_Ui12(), 0);
    lv_obj_set_pos(s_stateVal, 8, 98);

    s_alarmVal = lv_label_create(s_bmsScr);
    lv_label_set_text(s_alarmVal, "OK");
    lv_obj_set_style_text_color(s_alarmVal, COLOR_ACCENT_GREEN_D, 0);
    lv_obj_set_style_text_font(s_alarmVal, BSP_Font_Ui12(), 0);
    lv_obj_set_pos(s_alarmVal, 8, 114);

    /* 五路单体电压：240 高屏内排 5 行，行距 21px，避免第 5 串被屏幕底部裁掉 */
    for (i = 0U; i < BMS_CELL_MAX; i++)
    {
        int16_t y = (int16_t)(130 + (int16_t)i * 21);

        s_cellLbl[i] = lv_label_create(s_bmsScr);
        lv_label_set_text(s_cellLbl[i], "C1 0.00V");
        lv_obj_set_style_text_color(s_cellLbl[i], COLOR_TEXT, 0);
        lv_obj_set_style_text_font(s_cellLbl[i], BSP_Font_Mono8x16(), 0);
        lv_obj_set_pos(s_cellLbl[i], 8, y);

        s_cellBar[i] = lv_bar_create(s_bmsScr);
        lv_bar_set_range(s_cellBar[i], 2500, 4300);
        lv_bar_set_value(s_cellBar[i], 3700, LV_ANIM_OFF);
        lv_obj_set_size(s_cellBar[i], 208, 10);
        lv_obj_set_pos(s_cellBar[i], 88, (int16_t)(y + 3));
        lv_obj_set_style_bg_color(s_cellBar[i], COLOR_CARD_BORDER, LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_cellBar[i], COLOR_ACCENT_GREEN, LV_PART_INDICATOR);
        lv_obj_set_style_radius(s_cellBar[i], 6, LV_PART_MAIN);
        lv_obj_set_style_radius(s_cellBar[i], 6, LV_PART_INDICATOR);
    }

    lv_timer_create(BmsRefreshTimerCb, 500, NULL);
}

/**
  * 功    能：主屏 BMS 入口回调：淡入打开电池页
  * 参    数：event  未使用
  * 返 回 值：无
  */
static void BmsEntryEventCb(lv_event_t *event)
{
    (void)event;
    if (s_bmsScr != NULL)
    {
        lv_scr_load_anim(s_bmsScr, LV_SCR_LOAD_ANIM_FADE_ON, 250, 0, false);
    }
}

/**
  * 功    能：主屏第二颗药丸 BMS：点进去打开电池页
  * 参    数：scr  主屏对象
  * 返 回 值：无
  */
void GUI_CreateBmsEntry(lv_obj_t *scr)
{
    lv_obj_t *btn = lv_btn_create(scr);
    lv_obj_t *lbl;

    lv_obj_remove_style_all(btn);
    lv_obj_add_style(btn, &Gui_Styles()->pill, 0);
    lv_obj_add_style(btn, &Gui_Styles()->pressed, LV_STATE_PRESSED);
    lv_obj_set_size(btn, GUI_PILL_W, GUI_PILL_H);
    lv_obj_set_pos(btn, GUI_PILL_X(1), GUI_PILL_Y);
    lv_obj_add_event_cb(btn, BmsEntryEventCb, LV_EVENT_CLICKED, NULL);

    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "BMS");
    lv_obj_center(lbl);
}
