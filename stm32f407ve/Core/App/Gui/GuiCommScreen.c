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
 * 模式词表：AUTO（自动滚）/ HOLD +N（冻结，N=积压条数）/ 空态 (No data)。
 *
 * 交互补充 [2026-11-29]：
 *   点 tab = 切通道；再点一次当前 tab = 过滤档 ALL → T(只看发) → R(只看收) 循环，
 *   当前档位显示在状态行（不新增按钮，LVGL 池已用 87%）。
 *
 * 增强包 [2026-11-30]（巡检回信 §四-2）：
 *   ① 页面全部文本改 lv_label_set_text_static，指向本文件 static 缓冲与字符串常量，
 *      刷新时不再从 LVGL 池 malloc/free（原 8 行 label 每次 set_text 都重新分配）；
 *   ② 轮询 500ms → 150ms，切页淡入 250ms → 150ms（DESIGN §6 定档）；
 *   ③ 行首补年龄列 "%3us "（取自 CommLogItem.tick10），正文截 31 字符，
 *      整行仍是 36 字符 288px，不顶出卡内 300px 可用宽；
 *   ④ 只有 seq 变化才重新 Snapshot；年龄列在 150ms tick 里用已有快照重算，
 *      不重复拷环（临界区只在新帧时进一次）。
 */

#include "cmsis_os2.h"
#include "lvgl.h"
#include "GuiCommon.h"
#include "comm_log.h"
#include <stdio.h>
#include <string.h>

static const char *const s_chName[3] = {"CAN", "485", "MQTT"};
static const char *const s_filterName[3] = {"ALL", "T", "R"};

#define COMM_SHOW   8U                   /*屏上显示行数（308x136 卡内 8x16 等宽）*/
#define COMM_AGE_W  5U                   /*行首年龄列 "%3us " 占 5 字符 = 40px*/
#define COMM_BODY_MAX (COMMLOG_LEN - 1U - COMM_AGE_W)  /*正文截 31 字符，整行仍 <=36 字符*/
#define COMM_LINE_MAX (COMM_AGE_W + COMMLOG_LEN)       /*含收尾 0 的整行缓存（42B）*/

static lv_obj_t *s_commScr;              /*通信页屏对象*/
static lv_obj_t *s_tab[3];               /*三个通道 tab 按钮*/
static lv_obj_t *s_lblStat;              /*状态行：通道 速率 drop 过滤档 模式*/
static lv_obj_t *s_lblLine[COMM_SHOW];   /*日志行缓存 label*/
static lv_obj_t *s_btnHold;              /*HOLD/RESUME 同键切换*/
static uint8_t   s_commCh = 0U;          /*当前通道 0=CAN 1=485 2=MQTT*/
static uint8_t   s_follow = 1U;          /*1=AUTO 自动滚 0=HOLD 冻结*/
static uint16_t  s_lastSeq = 0U;         /*上次刷新采样 seq（判新帧）*/
static uint16_t  s_fpsLastSeq = 0U;      /*1s 速率采样上一次 seq*/
static uint16_t  s_fpsVal = 0U;          /*最近 1s 入环条数（CAN 满载可上千，不能用 uint8）*/
static CommLogItem s_snap[COMMLOG_DEPTH]; /*快照缓存：放静态区，别在 GuiTask 栈上开整环 */
static uint16_t  s_snapCnt;              /*s_snap 有效条数（最近一次 Snapshot 的结果）*/

/*[2026-11-29] 三处"少刷"的状态缓存：
 * s_filter     每通道各自的方向过滤档（0=ALL 1=只看发 2=只看收），点当前 tab 循环切换
 * s_lineTxt    每行上次写入的文本，内容没变就不 set_text（LVGL 每次 set 都会重排+重绘）
 * s_statTxt    状态行上次写入的文本，同理；HOLD 时 +N 在涨，所以它仍会按需刷新 */
static uint8_t s_filter[COMMLOG_CH_N] = {0U, 0U, 0U};
static char    s_lineTxt[COMM_SHOW][COMM_LINE_MAX];  /*同时也是 label 的静态文本缓冲*/
static uint8_t s_lineTx[COMM_SHOW];      /*该行上次的颜色编码：0xFF 灰 / 1 发 / 0 收 */
static uint8_t s_lineShown[COMM_SHOW];   /*该行当前是否可见，重复 add/clear 也是白开销 */
static char    s_statTxt[56];

/*[2026-11-29] 临时消息层：长按 CLR 导出时在状态行位置显示 "saving.../saved CM11290.CSV"，
 * 到期后自动让位给正常状态行；不新增控件（池子紧），也不打断 150ms 刷新节奏。
 * s_clrLong 用来吃掉长按抬手后紧跟的 CLICKED —— 否则长按会先导出再清屏。*/
static uint32_t s_msgUntil;
static char     s_msg[28];
static uint8_t  s_clrLong;

/**
  * 功    能：临时消息是否还在有效期内（lv_tick 32 位回绕安全）
  * 参    数：无
  * 返 回 值：1=有效期内，0=已过期
  */
static uint8_t Comm_MsgActive(void)
{
    return (uint8_t)(((uint32_t)(lv_tick_get() - s_msgUntil) >= 0x80000000U) ? 1U : 0U);
}

/**
  * 功    能：在状态行位置显示一条临时消息
  * 参    数：msg  文本（ASCII）；holdMs  显示时长 ms
  * 返 回 值：无
  * 补    充：清空 s_statTxt，让消息过期后状态行一定重写一次（否则会被差量刷新跳过）；
  *            s_msg 是 static 缓冲，label 用 set_text_static 指过来，消息层零堆分配
  */
static void Comm_SetMsg(const char *msg, uint32_t holdMs)
{
    (void)strncpy(s_msg, msg, sizeof(s_msg) - 1U);
    s_msg[sizeof(s_msg) - 1U] = '\0';
    s_msgUntil = lv_tick_get() + holdMs;
    lv_label_set_text_static(s_lblStat, s_msg);
    s_statTxt[0] = '\0';
}

/**
  * 功    能：按"变了才写"的规则更新一行日志
  * 参    数：i   行号 0~7；txt  NULL=隐藏该行；tx  0xFF=灰字(空态) 1=发 0=收
  * 返 回 值：无
  * 补    充：落地为 lv_label_set_text_static，label 始终指 s_lineTxt[i]，
  *            先拷文本再刷 label（static 文本是按指针读的，拷完再 set 才显示新值）
  */
static void Comm_SetLine(uint8_t i, const char *txt, uint8_t tx)
{
    if (txt == NULL)
    {
        if (s_lineShown[i] != 0U)
        {
            lv_obj_add_flag(s_lblLine[i], LV_OBJ_FLAG_HIDDEN);
            s_lineShown[i] = 0U;
        }
        return;
    }

    if (s_lineShown[i] == 0U)
    {
        lv_obj_clear_flag(s_lblLine[i], LV_OBJ_FLAG_HIDDEN);
        s_lineShown[i] = 1U;
        s_lineTx[i] = 0xFEU;              /*刚显示：强制走"内容变了"分支，补一次文字与颜色*/
    }

    if ((s_lineTx[i] != tx) || (strncmp(s_lineTxt[i], txt, COMM_LINE_MAX) != 0))
    {
        (void)strncpy(s_lineTxt[i], txt, COMM_LINE_MAX - 1U);
        s_lineTxt[i][COMM_LINE_MAX - 1U] = '\0';
        lv_label_set_text_static(s_lblLine[i], s_lineTxt[i]);
        lv_obj_set_style_text_color(s_lblLine[i],
                                    (tx == 0xFFU) ? COLOR_AL_TEXT2 :
                                    ((tx != 0U) ? COLOR_AL_TX : COLOR_AL_LINK), 0);
        s_lineTx[i] = tx;
    }
}

/**
  * 功    能：取一次通道快照（唯一的拷环入口，只在新帧/切页/清屏时调用）
  * 参    数：ch  通道号
  * 返 回 值：无
  * 补    充：Snapshot 会推进 readSeq（drop 统计口径见 comm_log.h），所以 150ms 轮的
  *            年龄重算绝不能顺手再 Snapshot 一次，否则 HOLD 的积压语义会被打乱
  */
static void Comm_Snapshot(uint8_t ch)
{
    s_snapCnt = CommLog_Snapshot(ch, s_snap);
}

/**
  * 功    能：按当前快照 + 当前时刻重算并落到 8 行 label 上
  * 参    数：ch  通道号（只用于取过滤档）
  * 返 回 值：无
  * 补    充：行首年龄列每 150ms 重算一次（秒级量化，文本没变时 Comm_SetLine 会跳过）；
  *            正文截到 31 字符，保证 "  12s " + 正文 = 36 字符 = 288px <= 卡内 300px
  */
static void Comm_RenderLines(uint8_t ch)
{
    uint16_t pick[COMMLOG_DEPTH];     /*通过过滤的条目下标（64B 栈上，够小）*/
    uint16_t m = 0U;
    uint16_t n;
    uint16_t base;
    uint16_t k;
    uint16_t now10;
    uint8_t  i;
    uint8_t  f = s_filter[ch];
    char     disp[COMM_LINE_MAX];

    now10 = (uint16_t)(lv_tick_get() / 10U);   /*与 comm_log 的 tick10 同源（都是 FreeRTOS tick）*/

    /*[2026-11-29] 必须先按方向过滤挑下标，再取最后 8 条。
     *反过来"先截最后 8 条再过滤"会在只剩收帧时把发帧挤掉，屏上大片空白*/
    for (k = 0U; k < s_snapCnt; k++)
    {
        if ((f == 0U) ||
            ((f == 1U) && (s_snap[k].tx != 0U)) ||
            ((f == 2U) && (s_snap[k].tx == 0U)))
        {
            pick[m++] = k;
        }
    }

    n    = (m > COMM_SHOW) ? COMM_SHOW : m;
    base = (uint16_t)(m - n);

    for (i = 0U; i < COMM_SHOW; i++)
    {
        if (n == 0U)
        {
            /*空态/过滤后无匹配，都在第一行写灰字 (No data) */
            Comm_SetLine(i, (i == 0U) ? "(No data)" : NULL,
                         (i == 0U) ? 0xFFU : 0U);
        }
        else if (i < n)
        {
            const CommLogItem *it = &s_snap[pick[base + i]];
            uint32_t ageMs = (uint32_t)(uint16_t)(now10 - it->tick10) * 10U;
            uint16_t sec   = (ageMs >= 999000U) ? 999U : (uint16_t)(ageMs / 1000U);

            (void)snprintf(disp, sizeof(disp), "%3us %.*s",
                           (unsigned)sec, (int)COMM_BODY_MAX, it->text);
            Comm_SetLine(i, disp, it->tx);
        }
        else
        {
            Comm_SetLine(i, NULL, 0U);
        }
    }
}

/**
  * 功    能：取新快照并整屏重填（切通道/清屏/RESUME 补刷用）
  * 参    数：ch  通道号
  * 返 回 值：无
  */
static void Comm_FillLines(uint8_t ch)
{
    Comm_Snapshot(ch);
    Comm_RenderLines(ch);
}

/**
  * 功    能：刷新状态行 "CAN 3/s drop:0 ALL AUTO"
  * 参    数：无
  * 返 回 值：无
  * 补    充：HOLD 时追加 "+N"（自冻结起积压了多少条，点 RESUME 前先知道要不要看）；
  *            内容与上次相同就不写 label —— 静止画面下这行原来每 500ms 也重排一次
  */
static void Comm_RefreshStat(void)
{
    char     buf[56];
    char     mode[16];
    uint16_t backlog;

    /*临时消息（导出进度）优先显示，过期再回到常规状态行*/
    if (Comm_MsgActive() != 0U)
    {
        return;
    }

    /*HOLD 期间 s_lastSeq 故意不动，seq 差就是"冻结后攒下的条数"，正好当积压量*/
    backlog = (uint16_t)(CommLog_Seq(s_commCh) - s_lastSeq);
    if (s_follow != 0U)
    {
        (void)snprintf(mode, sizeof(mode), "AUTO");
    }
    else
    {
        (void)snprintf(mode, sizeof(mode), "HOLD +%u", (unsigned)backlog);
    }

    (void)snprintf(buf, sizeof(buf), "%s %u/s drop:%u %s %s",
                   s_chName[s_commCh], (unsigned)s_fpsVal,
                   (unsigned)CommLog_Dropped(s_commCh),
                   s_filterName[s_filter[s_commCh]], mode);

    if (strncmp(s_statTxt, buf, sizeof(s_statTxt)) != 0)
    {
        (void)strncpy(s_statTxt, buf, sizeof(s_statTxt) - 1U);
        s_statTxt[sizeof(s_statTxt) - 1U] = '\0';
        lv_label_set_text_static(s_lblStat, s_statTxt);
    }
}

/**
  * 功    能：150ms 轮询：AUTO 有新帧才重取快照，年龄列每轮重算；HOLD 只刷状态行
  * 参    数：timer  LVGL 定时器句柄，未使用
  * 返 回 值：无
  * 补    充：常驻定时器，非当前屏直接返回（一次 seq 读，开销可忽略）；
  *            [2026-11-30] 加密到 150ms 后仍然只在 seq 变化时 Snapshot，
  *            否则每轮拷整环会让 drop 统计永远归零、HOLD 语义失真
  */
void CommRefreshTimerCb(lv_timer_t *timer)
{
    uint16_t seq;
    (void)timer;

    if (lv_scr_act() != s_commScr)
    {
        return;
    }

    /*导出结果回显：请求在长按里发出，真正写卡在 SdCardTask，这里只取结果*/
    {
        uint16_t rows = 0U;
        char     nm[14];
        uint8_t  st;

        nm[0] = '\0';
        st = CommDump_Poll(&rows, nm, (uint8_t)sizeof(nm));
        if (st == COMMDUMP_ST_OK)
        {
            char m[28];
            (void)snprintf(m, sizeof(m), "saved %u %s", (unsigned)rows, nm);
            Comm_SetMsg(m, 3000U);
        }
        else if (st == COMMDUMP_ST_FAIL)
        {
            Comm_SetMsg("export FAIL", 3000U);
        }
    }

    if (s_follow != 0U)
    {
        seq = CommLog_Seq(s_commCh);
        if (seq != s_lastSeq)
        {
            s_lastSeq = seq;
            Comm_Snapshot(s_commCh);
        }
        Comm_RenderLines(s_commCh);       /*年龄列按 150ms 走字，无新帧也要重算*/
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
  * 功    能：通道 tab 点击：切通道并立即重渲染；再点一次当前通道 = 切换过滤档
  * 参    数：event  LVGL 事件，user_data 存通道号
  * 返 回 值：无
  * 补    充：[2026-11-29] 过滤档 ALL→T→R→ALL 挂在"重复点当前 tab"上，不新增按钮：
  *            池子已用 87%，4 个键改 5 个键要多占对象且挤占底部间距。
  *            当前档位显示在状态行，屏内零中文的前提下比加图标省事
  */
static void CommTabEventCb(lv_event_t *event)
{
    uint8_t ch = (uint8_t)(uint32_t)(intptr_t)lv_event_get_user_data(event);
    uint8_t i;

    if (ch == s_commCh)
    {
        /*同通道再点：只看发 → 只看收 → 全部 */
        s_filter[ch] = (uint8_t)((s_filter[ch] + 1U) % COMMLOG_CH_N);
        Comm_FillLines(ch);
        Comm_RefreshStat();
        return;
    }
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
    /*键面两个状态都是字符串常量，用 static 文本，切 HOLD 不触发池分配*/
    lbl = lv_obj_get_child(s_btnHold, 0);
    lv_label_set_text_static(lbl, (s_follow != 0U) ? "HOLD" : "RESUME");

    if (s_follow != 0U)
    {
        /* 恢复自动跟随：先把攒下的最新 8 行补上，再把采样 seq 对齐到当前值，
         * 否则下一次 150ms tick 会因 seq 未变而跳过刷新 */
        Comm_FillLines(s_commCh);
        s_lastSeq = CommLog_Seq(s_commCh);
    }
    Comm_RefreshStat();
}

/**
  * 功    能：长按 CLR：把当前通道环形导出成 CSV（写卡交给 SdCardTask）
  * 参    数：event  未使用
  * 返 回 值：无
  * 补    充：本回调只做"受理 + 显示 saving..."，绝不在这里碰 FatFs：
  *            写一张卡要几十到上百 ms，放在 GUI 线程会直接卡住画面与触摸。
  *            结果由 150ms 定时器 Poll 回来，成功显示 "saved N CM11290.CSV"。
  */
static void CommClrLongEventCb(lv_event_t *event)
{
    uint8_t rc;
    (void)event;

    s_clrLong = 1U;                       /*吃掉抬手时紧跟的 CLICKED*/
    rc = CommDump_Request(s_commCh);
    if (rc == COMMDUMP_OK)
    {
        Comm_SetMsg("saving...", 4000U);
    }
    else if (rc == COMMDUMP_NOSD)
    {
        Comm_SetMsg("no SD card", 2000U);
    }
    else
    {
        Comm_SetMsg("busy", 1500U);
    }
}

/**
  * 功    能：CLR：清当前通道环形并立即显示空态
  * 参    数：event  未使用
  * 返 回 值：无
  */
static void CommClrEventCb(lv_event_t *event)
{
    (void)event;

    /*长按导出的抬手也会派发一次 CLICKED：这里吃掉，长按不算清屏*/
    if (s_clrLong != 0U)
    {
        s_clrLong = 0U;
        return;
    }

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
    lv_label_set_text_static(lbl, text);        /*调用方传的都是字符串常量*/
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
        lv_label_set_text_static(lbl, s_chName[i]);     /*常量字符串，零堆*/
        lv_obj_set_style_text_font(lbl, BSP_Font_Ui12(), 0);
        lv_obj_center(lbl);

        lv_obj_set_style_bg_color(s_tab[i], COLOR_AL_CARD, 0);
        lv_obj_set_style_text_color(lbl, COLOR_AL_TEXT, 0);
    }

    /*状态行*/
    s_lblStat = lv_label_create(s_commScr);
    lv_label_set_text_static(s_lblStat, s_statTxt);     /*空串 static 缓冲，不占池*/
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
        lv_label_set_text_static(s_lblLine[i], s_lineTxt[i]);  /*label 指向行缓存，文本零堆*/
        lv_obj_set_style_text_font(s_lblLine[i], BSP_Font_Mono8x16(), 0);
        lv_obj_set_pos(s_lblLine[i], 8, (int16_t)(2 + i * 16));
    }

    /*底部三键：HOLD/RESUME 同键 / CLR / BACK（样稿 96×24 @192，真机底边距同口径）
     *CLR 额外挂长按：导出当前通道到 CSV（短按仍是清屏）*/
    s_btnHold = Comm_CreateKey(s_commScr, 6, 196, 96, 24, "HOLD", CommHoldEventCb);
    {
        lv_obj_t *btnClr = Comm_CreateKey(s_commScr, 110, 196, 96, 24, "CLR", CommClrEventCb);
        lv_obj_add_event_cb(btnClr, CommClrLongEventCb, LV_EVENT_LONG_PRESSED, NULL);
    }
    (void)Comm_CreateKey(s_commScr, 214, 196, 96, 24, "BACK", CommBackEventCb);

    Comm_FillLines(s_commCh);
    Comm_RefreshStat();

    /*轮询定时器：150ms 刷行 + 1s 刷速率（常驻，回调里按当前屏过滤）*/
    (void)lv_timer_create(CommRefreshTimerCb, 150U, NULL);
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
    lv_scr_load_anim(s_commScr, LV_SCR_LOAD_ANIM_FADE_ON, 150, 0, false);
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
    lv_label_set_text_static(lbl, "COMM");
    lv_obj_center(lbl);
}

