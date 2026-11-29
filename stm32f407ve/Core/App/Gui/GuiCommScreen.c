/* GuiCommScreen.c
 * 通信监视页（样稿"通信监视页"真机实现，P1）：三通道(CAN/485/MQTT)日志列表、
 * HOLD/RESUME 冻结、CLR 清屏、BACK 返回主屏。
 * 页面在 GuiTask 初始化时一次性预建（与 WiFi/BMS/OTA 页同模式），
 * 日志数据来自 comm_log 共享环形缓冲（各通信任务在收发点登记）。
 * 只由 GuiTask 线程调用 lv_*。
 *
 * 屏内坐标账（1x，全部落在 320×240 内）：
 *   三通道 tab (6,4)   100×24，间距 2 → 6/108/210
 *   状态行              y=32（tab 下方，ui12 灰）
 *   日志白卡   (6,50)  308×136，8 行 x 16px 等宽
 *   三键       (6,196) 96×24，间距 8 → 6/110/214，底边余 20px
 *
 * 行格式与配色（comm_log.h 口径）：TX 深橙 --tx / RX 蓝 --link；
 * 模式词表：AUTO（自动滚）/ HOLD（冻结）；空态 (No data)。
 */

#include "cmsis_os2.h"
#include "lvgl.h"
#include "GuiCommon.h"
#include "comm_log.h"
#include <stdio.h>
#include <string.h>

static const char *const s_chName[3] = {"CAN", "485", "MQTT"};

static lv_obj_t *s_commScr;              /*通信页屏对象*/
static lv_obj_t *s_tab[3];               /*三个通道 tab 按钮*/
static lv_obj_t *s_lblStat;              /*状态行：通道 速率 drop 模式*/
static lv_obj_t *s_lblLine[8];           /*日志行缓存 label（SHOW=8）*/
static lv_obj_t *s_btnHold;              /*HOLD/RESUME 同键切换*/
static uint8_t   s_commCh = 0U;          /*当前通道 0=CAN 1=485 2=MQTT*/
static uint8_t   s_follow = 1U;          /*1=AUTO 自动滚 0=HOLD 冻结*/
static uint16_t  s_lastSeq = 0U;         /*上次刷新采样 seq（判新帧）*/
static uint16_t  s_fpsLastSeq = 0U;      /*1s 速率采样上一次 seq*/
static uint16_t  s_fpsVal = 0U;          /*最近 1s 入环条数（CAN 满载可上千，不能用 uint8）*/
static CommLogItem s_snap[COMMLOG_DEPTH]; /*快照缓存：放静态区，别在 GuiTask 栈上开 12×37B */

#define COMM_SHOW   8U                   /*屏上显示行数（308x136 卡内 8x16 等宽）*/

/**
  * 功    能：把快照内容填到 8 个缓存行 label 上
  * 参    数：ch  通道号（取数用）
  * 返 回 值：无
  * 补    充：文本与颜色一起刷；不足 8 行的空位隐藏；空环显 (No data)
  */
static void Comm_FillLines(uint8_t ch)
{
    uint16_t    cnt = CommLog_Snapshot(ch, s_snap);
    uint16_t    first = (cnt > COMM_SHOW) ? (uint16_t)(cnt - COMM_SHOW) : 0U;
    uint16_t    n = (uint16_t)(cnt - first);
    uint8_t     i;

    for (i = 0U; i < COMM_SHOW; i++)
    {
        if (n == 0U)
        {
            if (i == 0U)
            {
                lv_label_set_text(s_lblLine[0], "(No data)");
                lv_obj_set_style_text_color(s_lblLine[0], COLOR_AL_TEXT2, 0);
                lv_obj_clear_flag(s_lblLine[0], LV_OBJ_FLAG_HIDDEN);
            }
            else
            {
                lv_obj_add_flag(s_lblLine[i], LV_OBJ_FLAG_HIDDEN);
            }
            continue;
        }

        if (i < n)
        {
            lv_label_set_text(s_lblLine[i], s_snap[first + i].text);
            lv_obj_set_style_text_color(s_lblLine[i],
                                        (s_snap[first + i].tx != 0U) ? COLOR_AL_TX : COLOR_AL_LINK, 0);
            lv_obj_clear_flag(s_lblLine[i], LV_OBJ_FLAG_HIDDEN);
        }
        else
        {
            lv_obj_add_flag(s_lblLine[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
}

/**
  * 功    能：刷新状态行 "CAN 3/s drop:0 AUTO"
  * 参    数：无
  * 返 回 值：无
  */
static void Comm_RefreshStat(void)
{
    char buf[48];

    (void)snprintf(buf, sizeof(buf), "%s %u/s drop:%u %s",
                   s_chName[s_commCh], (unsigned)s_fpsVal,
                   (unsigned)CommLog_Dropped(s_commCh), (s_follow != 0U) ? "AUTO" : "HOLD");
    lv_label_set_text(s_lblStat, buf);
}

/**
  * 功    能：500ms 轮询：AUTO 模式下有新帧就重填日志行；HOLD 时只刷状态行
  * 参    数：timer  LVGL 定时器句柄，未使用
  * 返 回 值：无
  * 补    充：常驻定时器，非当前屏直接返回（一次 seq 读，开销可忽略）
  */
void CommRefreshTimerCb(lv_timer_t *timer)
{
    uint16_t seq;
    (void)timer;

    if (lv_scr_act() != s_commScr)
    {
        return;
    }

    seq = CommLog_Seq(s_commCh);
    if (seq != s_lastSeq)
    {
        s_lastSeq = seq;
        if (s_follow != 0U)
        {
            Comm_FillLines(s_commCh);
        }
    }
    Comm_RefreshStat();
}

/**
  * 功    能：1s 定时器：算当前通道每秒入环条数（状态行速率显示）
  * 参    数：timer  未使用
  * 返 回 值：无
  */
static void CommFpsTimerCb(lv_timer_t *timer)
{
    uint16_t seq;
    (void)timer;

    seq = CommLog_Seq(s_commCh);
    s_fpsVal     = (uint16_t)(seq - s_fpsLastSeq);
    s_fpsLastSeq = seq;
}

/**
  * 功    能：通道 tab 点击：切通道并立即重渲染
  * 参    数：event  LVGL 事件，user_data 存通道号
  * 返 回 值：无
  */
static void CommTabEventCb(lv_event_t *event)
{
    uint8_t ch = (uint8_t)(uint32_t)(intptr_t)lv_event_get_user_data(event);
    uint8_t i;

    if (ch == s_commCh) { return; }
    s_commCh  = ch;
    s_lastSeq = CommLog_Seq(ch);            /*切通道以当前 seq 为基准，直接显示*/
    s_fpsLastSeq = s_lastSeq;
    s_fpsVal  = 0U;

    for (i = 0U; i < 3U; i++)
    {
        lv_obj_t *lbl = lv_obj_get_child(s_tab[i], 0);
        if (i == ch)
        {
            lv_obj_set_style_bg_color(s_tab[i], COLOR_AL_TEXT, 0);
            lv_obj_set_style_border_color(s_tab[i], COLOR_AL_TEXT, 0);
            lv_obj_set_style_text_color(lbl, COLOR_AL_CARD, 0);
        }
        else
        {
            lv_obj_set_style_bg_color(s_tab[i], COLOR_AL_CARD, 0);
            lv_obj_set_style_border_color(s_tab[i], COLOR_CARD_BORDER, 0);
            lv_obj_set_style_text_color(lbl, COLOR_AL_TEXT, 0);
        }
    }

    Comm_FillLines(ch);
    Comm_RefreshStat();
}

/**
  * 功    能：HOLD/RESUME 同键切换：冻结/恢复自动滚动
  * 参    数：event  未使用
  * 返 回 值：无
  * 补    充：HOLD 只是冻结屏显，环形仍在记；切回 AUTO 时必须立刻补刷一次最新 8 行，
  *          [2026-11-28 修复] 原先只翻标志位，且 HOLD 期间采样 seq 照常推进，导致点
  *          RESUME 后 seq 已相等、画面僵住直到来下一帧，与"一次性补齐"的语义不符。
  */
static void CommHoldEventCb(lv_event_t *event)
{
    lv_obj_t *lbl;
    (void)event;

    s_follow = (s_follow != 0U) ? 0U : 1U;
    lbl = lv_obj_get_child(s_btnHold, 0);
    lv_label_set_text(lbl, (s_follow != 0U) ? "HOLD" : "RESUME");

    if (s_follow != 0U)
    {
        /* 恢复自动跟随：先把攒下的最新 8 行补上，再把采样 seq 对齐到当前值，
         * 否则下一次 500ms tick 会因 seq 未变而跳过刷新 */
        Comm_FillLines(s_commCh);
        s_lastSeq = CommLog_Seq(s_commCh);
    }
    Comm_RefreshStat();
}

/**
  * 功    能：CLR：清当前通道环形并立即显示空态
  * 参    数：event  未使用
  * 返 回 值：无
  */
static void CommClrEventCb(lv_event_t *event)
{
    (void)event;

    CommLog_Clear(s_commCh);
    s_lastSeq = 0U;
    s_fpsLastSeq = 0U;
    s_fpsVal = 0U;
    Comm_FillLines(s_commCh);
    Comm_RefreshStat();
}

/**
  * 功    能：BACK：回主屏
  * 参    数：event  未使用
  * 返 回 值：无
  */
static void CommBackEventCb(lv_event_t *event)
{
    (void)event;
    Gui_ShowMainScr();
}

/**
  * 功    能：建一个底部命令键（pill 白底 + pressed 态），返回按钮对象
  * 参    数：scr  页面对象；x/y/w/h 位置尺寸；text  键面文字；cb  点击回调
  * 返 回 值：按钮对象指针
  */
static lv_obj_t *Comm_CreateKey(lv_obj_t *scr, int16_t x, int16_t y,
                                int16_t w, int16_t h,
                                const char *text, lv_event_cb_t cb)
{
    lv_obj_t *btn = lv_btn_create(scr);
    lv_obj_t *lbl;

    lv_obj_remove_style_all(btn);
    lv_obj_add_style(btn, &Gui_Styles()->pill, 0);
    lv_obj_add_style(btn, &Gui_Styles()->pressed, LV_STATE_PRESSED);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_pos(btn, x, y);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, NULL);

    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, text);
    lv_obj_center(lbl);
    return btn;
}

/**
  * 功    能：一次性搭建通信监视页（GuiTask 初始化时调用一次）
  * 参    数：无
  * 返 回 值：无
  */
void GUI_CreateCommScreen(void)
{
    lv_obj_t *card;
    uint8_t   i;

    s_commScr = lv_obj_create(NULL);
    lv_obj_remove_style_all(s_commScr);
    lv_obj_add_style(s_commScr, &Gui_Styles()->bg, 0);

    /*三通道 tab：选中的主黑底白字，未选中白底黑字（LVGL 无透明色，状态靠底色反转）*/
    for (i = 0U; i < 3U; i++)
    {
        lv_obj_t *lbl;

        s_tab[i] = lv_btn_create(s_commScr);
        lv_obj_remove_style_all(s_tab[i]);
        /* tab 用无阴影的普通键样式：阴影只留给主屏药丸（DESIGN §3），这里三个 tab 各带 3px
         * 阴影会白吃每帧混合开销 */
        lv_obj_add_style(s_tab[i], &Gui_Styles()->btnWifi, 0);
        lv_obj_add_style(s_tab[i], &Gui_Styles()->pressed, LV_STATE_PRESSED);
        lv_obj_set_size(s_tab[i], 100, 24);
        lv_obj_set_pos(s_tab[i], (int16_t)(6 + i * 102), 4);
        lv_obj_add_event_cb(s_tab[i], CommTabEventCb, LV_EVENT_CLICKED,
                            (void *)(uint32_t)i);

        lbl = lv_label_create(s_tab[i]);
        lv_label_set_text(lbl, s_chName[i]);
        lv_obj_set_style_text_font(lbl, BSP_Font_Ui12(), 0);
        lv_obj_center(lbl);

        lv_obj_set_style_bg_color(s_tab[i], COLOR_AL_CARD, 0);
        lv_obj_set_style_text_color(lbl, COLOR_AL_TEXT, 0);
    }

    /*状态行*/
    s_lblStat = lv_label_create(s_commScr);
    lv_label_set_text(s_lblStat, "");
    lv_obj_set_style_text_color(s_lblStat, COLOR_AL_TEXT2, 0);
    lv_obj_set_style_text_font(s_lblStat, BSP_Font_Ui12(), 0);
    lv_obj_set_pos(s_lblStat, 8, 32);

    /*日志白卡：8 行等宽缓存 label，行色按收发方向设（TX 橙 / RX 蓝）*/
    card = lv_obj_create(s_commScr);
    lv_obj_remove_style_all(card);
    lv_obj_add_style(card, &Gui_Styles()->cardWhite, 0);
    lv_obj_set_size(card, 308, 136);
    lv_obj_set_pos(card, 6, 50);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    for (i = 0U; i < COMM_SHOW; i++)
    {
        s_lblLine[i] = lv_label_create(card);
        lv_label_set_text(s_lblLine[i], "");
        lv_obj_set_style_text_font(s_lblLine[i], BSP_Font_Mono8x16(), 0);
        lv_obj_set_pos(s_lblLine[i], 8, (int16_t)(2 + i * 16));
    }

    /*底部三键：HOLD/RESUME 同键 / CLR / BACK（样稿 96×24 @192，真机底边距同口径）*/
    s_btnHold = Comm_CreateKey(s_commScr, 6, 196, 96, 24, "HOLD", CommHoldEventCb);
    (void)Comm_CreateKey(s_commScr, 110, 196, 96, 24, "CLR", CommClrEventCb);
    (void)Comm_CreateKey(s_commScr, 214, 196, 96, 24, "BACK", CommBackEventCb);

    Comm_FillLines(s_commCh);
    Comm_RefreshStat();

    /*轮询定时器：500ms 刷行 + 1s 刷速率（常驻，回调里按当前屏过滤）*/
    (void)lv_timer_create(CommRefreshTimerCb, 500U, NULL);
    (void)lv_timer_create(CommFpsTimerCb, 1000U, NULL);
}

/**
  * 功    能：主屏第四颗药丸 COMM：点进通信监视页
  * 参    数：scr  主屏对象
  * 返 回 值：无
  * 补    充：页面已在 GuiTask 初始化时预建，这里只建入口并绑切屏
  */
static void CommEntryEventCb(lv_event_t *event)
{
    (void)event;
    lv_scr_load_anim(s_commScr, LV_SCR_LOAD_ANIM_FADE_ON, 250, 0, false);
}

void GUI_CreateCommEntry(lv_obj_t *scr)
{
    lv_obj_t *btn = lv_btn_create(scr);
    lv_obj_t *lbl;

    lv_obj_remove_style_all(btn);
    lv_obj_add_style(btn, &Gui_Styles()->pill, 0);
    lv_obj_add_style(btn, &Gui_Styles()->pressed, LV_STATE_PRESSED);
    lv_obj_set_size(btn, GUI_PILL_W, GUI_PILL_H);
    lv_obj_set_pos(btn, GUI_PILL_X(3), GUI_PILL_Y);
    lv_obj_add_event_cb(btn, CommEntryEventCb, LV_EVENT_CLICKED, NULL);

    lbl = lv_label_create(btn);
    lv_label_set_text(lbl, "COMM");
    lv_obj_center(lbl);
}

