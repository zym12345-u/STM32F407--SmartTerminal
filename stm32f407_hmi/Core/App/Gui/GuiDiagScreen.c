/* GuiDiagScreen.c
 * 诊断页（原"通信监视页"改造，2026-12-09）：
 * 上半屏是系统/链路状态卡，下半屏才是原始帧列表。
 *
 * ── 为什么改 ──
 *   原页面把原始 hex 帧摆在主屏一级入口上，那是工程师抓包器的界面：操作员看不懂
 *   "T351|A4010203"，也拿它做不了任何决定。工控 HMI 的同级页面先回答三个问题：
 *   设备健康吗、哪条链路断了、为什么重启。原始帧只是证据，不是结论。
 *   所以把"结论"提到上半屏，"证据"压到下半屏。
 *
 * ── 上半屏六行（等宽 8x16，单行 <=36 字符 = 288px，卡内可用 292px）──
 *   r0 CAN 总线状态 + TEC/REC + 入环速率
 *   r1 CAN 丢弃/发送错误计数
 *   r2 485 发送/接收速率 + 距上次回包的秒数
 *   r3 WiFi / MQTT / TF 卡链路状态
 *   r4 FreeRTOS 堆余量 + LVGL 池占用 + 运行时长
 *   r5 复位原因（有导出提示时被临时消息占用 3s）
 *
 * ── 下半屏四行原始帧（原 8 行，让出 4 行给诊断卡）──
 *   行格式、配色、过滤档、HOLD/CLR/BACK 语义全部沿用原实现。
 *   原来那条"状态行"让位给诊断卡，它承载的三件事改挂到别的控件上：
 *     过滤档  → tab 文字后缀（"CAN" / "CAN T" / "CAN R"）
 *     积压量  → HOLD 键文字（"HOLD" / "RESUME+12"）
 *     导出结果→ 诊断卡 r5 行（临时消息）
 *
 * ── 屏内坐标账（1x，全部落在 320×240 内）──
 *   诊断卡  (6,2)   308×100，6 行 x 16px，行内起点 (8, 2+16i)
 *   三 tab  (6,104) 100×20，间距 2 → 6/108/210
 *   日志卡  (6,126) 308×68，4 行 x 16px，行内起点 (8, 1+16i)
 *   三键    (6,196) 96×24，间距 8 → 6/110/214，底边余 20px
 *
 * ── 上下文 ──
 *   所有 lv_* 只在 GuiTask 线程调用；诊断数据只读，写方是各任务/ISR（CAN_GetStats、
 *   CommLog_Seq、Mqtt_IsConnected 等都是单写多读，不加锁）。
 *   刷新全部"变了才写 label"，文本走 set_text_static 指向本文件静态缓冲，零堆分配。
 */

#include "cmsis_os2.h"
#include "FreeRTOS.h"                  /*xPortGetFreeHeapSize*/
#include "lvgl.h"
#include "GuiCommon.h"
#include "comm_log.h"
#include "bsp_CAN.h"                   /*CAN_GetStats / CanStats_t*/
#include "bsp_Mqtt.h"                  /*Mqtt_IsConnected*/
#include "bsp_SDCard.h"                /*SDCard_IsReady*/
#include "WifiNet.h"                   /*Wifi_IsConnected*/
#include "SysDiag.h"                   /*g_sysResetCause*/
#include <stdio.h>
#include <string.h>

/* ── 版式常量：改版式只动这里 ── */
#define DIAG_CARD_X     6
#define DIAG_CARD_Y     2
#define DIAG_CARD_W     308
#define DIAG_CARD_H     100                    /*6 行 x 16px 行距，末行底 82+17=99，卡高必须 >=99*/
#define DIAG_ROW_N      6U
#define DIAG_ROW_TXT    40U                    /*单行文本缓冲 = 39 字符 + 收尾*/
#define DIAG_ROW_Y(i)   ((int16_t)(2 + 16 * (i)))

#define LOG_TAB_Y       104
#define LOG_TAB_H       20
#define LOG_CARD_Y      126
#define LOG_CARD_H      68                     /*4 行：末行底 49+17=66*/
#define LOG_SHOW        4U                     /*原 8 行，让出 4 行给诊断卡*/
#define LOG_AGE_W       5U                     /*行首年龄列 "%3us " 占 5 字符 = 40px*/
#define LOG_BODY_MAX    (COMMLOG_LEN - 1U - LOG_AGE_W)   /*正文截 31 字符，整行仍 <=36 字符*/
#define LOG_LINE_MAX    (LOG_AGE_W + COMMLOG_LEN)        /*含收尾 0 的整行缓存（42B）*/

/*诊断行颜色编码：只存编码不存 lv_color_t，比较与赋值都便宜*/
enum
{
    DC_TEXT = 0U,     /*主文字*/
    DC_MUTED,         /*次级灰*/
    DC_GREEN,         /*正常*/
    DC_RED,           /*异常*/
    DC_WARN           /*警告*/
};

static const char *const s_chName[3]     = {"CAN", "485", "MQTT"};
static const char *const s_filterTag[3]  = {"", " T", " R"};
static const char *const s_canState[4]   = {"OK  ", "WARN", "PASV", "OFF "};
static const char *const s_rstName[5]    = {"POR/NRST", "IWDG", "WWDG", "SOFTWARE", "LOWPOWER"};

static lv_obj_t *s_diagScr;                    /*诊断页屏对象*/
static lv_obj_t *s_tab[3];                     /*三通道 tab*/
static lv_obj_t *s_lblDiag[DIAG_ROW_N];        /*诊断卡六行*/
static lv_obj_t *s_lblLine[LOG_SHOW];          /*原始帧四行*/
static lv_obj_t *s_btnHold;                    /*HOLD/RESUME 同键切换*/

static uint8_t   s_commCh = 0U;                /*当前通道 0=CAN 1=485 2=MQTT*/
static uint8_t   s_follow = 1U;                /*1=AUTO 自动滚 0=HOLD 冻结*/
static uint16_t  s_lastSeq;                    /*HOLD 基准 seq / 上次快照 seq*/
static uint16_t  s_snapCnt;                    /*s_snap 有效条数*/

/*诊断行的"变了才写"缓存*/
static char    s_diagTxt[DIAG_ROW_N][DIAG_ROW_TXT];   /*同时是 label 的静态文本缓冲*/
static uint8_t s_diagCol[DIAG_ROW_N];                 /*该行上次颜色编码（DC_*）*/

/*日志行的"变了才写"缓存*/
static uint8_t s_filter[COMMLOG_CH_N] = {0U, 0U, 0U}; /*0=ALL 1=只看发 2=只看收*/
static char    s_lineTxt[LOG_SHOW][LOG_LINE_MAX];     /*同时是 label 的静态文本缓冲*/
static uint8_t s_lineTx[LOG_SHOW];                    /*0xFF 灰 / 1 发 / 0 收*/
static uint8_t s_lineShown[LOG_SHOW];                 /*该行当前是否可见*/

/*通道速率：1s 定时器算一次，诊断卡直接读*/
static uint16_t s_frameRate[COMMLOG_CH_N];      /*全部入环条数/秒*/
static uint16_t s_rxRate[COMMLOG_CH_N];         /*收方向条数/秒*/
static uint16_t s_seqPrev[COMMLOG_CH_N];
static uint16_t s_rxPrev[COMMLOG_CH_N];
static uint32_t s_lastRxMs[COMMLOG_CH_N];       /*上次收到回包的时刻（判 idle）*/

static char     s_tabTxt[3][10];                /*tab 静态文本：CAN / CAN T / CAN R ...*/
static char     s_holdTxt[14];                  /*按键静态文本：HOLD / RESUME+12*/
static char     s_heapTxt[10];
static char     s_upTxt[10];

static CommLogItem s_snap[COMMLOG_DEPTH];       /*快照缓存：放静态区，别在 GuiTask 栈上开整环*/

/*临时消息层：长按 CLR 导出时在 r5 行显示 "saving.../saved CM11290.CSV"，
 *到期自动让位给复位原因行。s_clrLong 用来吃掉长按抬手后紧跟的 CLICKED*/
static uint32_t s_msgUntil;
static char     s_msg[DIAG_ROW_TXT];
static uint8_t  s_clrLong;

/**
  * 功    能：诊断行的颜色编码 -> LVGL 颜色
  * 参    数：code  DC_* 之一
  * 返 回 值：对应颜色（白底可读的档位）
  */
static lv_color_t Diag_Color(uint8_t code)
{
    switch (code)
    {
        case DC_GREEN: return COLOR_AL_GREEN;
        case DC_RED:   return COLOR_AL_RED;
        case DC_WARN:  return COLOR_AL_YELLOW;
        case DC_MUTED: return COLOR_AL_TEXT2;
        default:       return COLOR_AL_TEXT;
    }
}

/**
  * 功    能：把计数压成 4~5 字符：<10000 原样，否则 "12.3K"
  * 参    数：out/n 输出缓冲；v  计数值
  * 返 回 值：无
  */
static void Diag_FmtCnt(char *out, size_t n, uint32_t v)
{
    if (v < 10000U)
    {
        (void)snprintf(out, n, "%lu", (unsigned long)v);
    }
    else
    {
        (void)snprintf(out, n, "%lu.%luK", (unsigned long)(v / 1000U),
                       (unsigned long)((v % 1000U) / 100U));
    }
}

/**
  * 功    能：运行时长格式化：<60 分钟显示 "37m"，否则 "1h02m"
  * 参    数：out/n 输出缓冲；minutes  开机以来的分钟数
  * 返 回 值：无
  */
static void Diag_FmtUptime(char *out, size_t n, uint32_t minutes)
{
    if (minutes < 60U)
    {
        (void)snprintf(out, n, "%lum", (unsigned long)minutes);
    }
    else
    {
        (void)snprintf(out, n, "%luh%02lum", (unsigned long)(minutes / 60U),
                       (unsigned long)(minutes % 60U));
    }
}

/**
  * 功    能：按"变了才写"的规则更新一行诊断文字
  * 参    数：i  行号 0~5；txt  文本；code  颜色编码 DC_*
  * 返 回 值：无
  * 补    充：文本先拷进 s_diagTxt[i] 再 set_text_static —— static 文本按指针读，
  *            拷完再 set 才会显示新值；内容与颜色都没变就完全不碰控件
  */
static void Diag_SetRow(uint8_t i, const char *txt, uint8_t code)
{
    if (strncmp(s_diagTxt[i], txt, sizeof(s_diagTxt[i])) != 0)
    {
        (void)strncpy(s_diagTxt[i], txt, sizeof(s_diagTxt[i]) - 1U);
        s_diagTxt[i][sizeof(s_diagTxt[i]) - 1U] = '\0';
        lv_label_set_text_static(s_lblDiag[i], s_diagTxt[i]);
    }

    if (s_diagCol[i] != code)
    {
        lv_obj_set_style_text_color(s_lblDiag[i], Diag_Color(code), 0);
        s_diagCol[i] = code;
    }
}

/**
  * 功    能：临时消息是否还在有效期内（lv_tick 32 位回绕安全）
  * 参    数：无
  * 返 回 值：1=有效期内，0=已过期
  */
static uint8_t Diag_MsgActive(void)
{
    return (uint8_t)(((uint32_t)(lv_tick_get() - s_msgUntil) >= 0x80000000U) ? 1U : 0U);
}

/**
  * 功    能：在 r5 行显示一条临时消息（导出进度/结果）
  * 参    数：msg  文本（ASCII）；holdMs  显示时长 ms
  * 返 回 值：无
  * 补    充：s_msg 是静态缓冲，label 用 set_text_static 指过来，零堆分配；
  *            消息过期后 500ms 定时器会把 r5 重新写成复位原因行
  */
static void Diag_SetMsg(const char *msg, uint32_t holdMs)
{
    (void)strncpy(s_msg, msg, sizeof(s_msg) - 1U);
    s_msg[sizeof(s_msg) - 1U] = '\0';
    s_msgUntil = lv_tick_get() + holdMs;
    Diag_SetRow(5U, s_msg, DC_TEXT);
}

/**
  * 功    能：按"变了才写"的规则更新一行原始帧
  * 参    数：i   行号 0~3；txt  NULL=隐藏该行；tx  0xFF=灰字(空态) 1=发 0=收
  * 返 回 值：无
  */
static void Diag_SetLine(uint8_t i, const char *txt, uint8_t tx)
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

    if ((s_lineTx[i] != tx) || (strncmp(s_lineTxt[i], txt, LOG_LINE_MAX) != 0))
    {
        (void)strncpy(s_lineTxt[i], txt, LOG_LINE_MAX - 1U);
        s_lineTxt[i][LOG_LINE_MAX - 1U] = '\0';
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
static void Diag_Snapshot(uint8_t ch)
{
    s_snapCnt = CommLog_Snapshot(ch, s_snap);
}

/**
  * 功    能：按当前快照 + 当前时刻重算并落到 4 行 label 上
  * 参    数：ch  通道号（只用于取过滤档）
  * 返 回 值：无
  * 补    充：行首年龄列每 150ms 重算一次（秒级量化，文本没变时 Diag_SetLine 会跳过）
  */
static void Diag_RenderLines(uint8_t ch)
{
    uint16_t pick[COMMLOG_DEPTH];     /*通过过滤的条目下标（64B 栈上，够小）*/
    uint16_t m = 0U;
    uint16_t n;
    uint16_t base;
    uint16_t k;
    uint16_t now10;
    uint8_t  i;
    uint8_t  f = s_filter[ch];
    char     disp[LOG_LINE_MAX];

    now10 = (uint16_t)(lv_tick_get() / 10U);   /*与 comm_log 的 tick10 同源（都是 FreeRTOS tick）*/

    /*必须先按方向过滤挑下标，再取最后 4 条。
     *反过来"先截最后 4 条再过滤"会在只剩收帧时把发帧挤掉，屏上大片空白*/
    for (k = 0U; k < s_snapCnt; k++)
    {
        if ((f == 0U) ||
            ((f == 1U) && (s_snap[k].tx != 0U)) ||
            ((f == 2U) && (s_snap[k].tx == 0U)))
        {
            pick[m++] = k;
        }
    }

    n    = (m > LOG_SHOW) ? LOG_SHOW : m;
    base = (uint16_t)(m - n);

    for (i = 0U; i < LOG_SHOW; i++)
    {
        if (n == 0U)
        {
            /*空态/过滤后无匹配，都在第一行写灰字*/
            Diag_SetLine(i, (i == 0U) ? "(No data)" : NULL,
                         (i == 0U) ? 0xFFU : 0U);
        }
        else if (i < n)
        {
            const CommLogItem *it = &s_snap[pick[base + i]];
            uint32_t ageMs = (uint32_t)(uint16_t)(now10 - it->tick10) * 10U;
            uint16_t sec   = (ageMs >= 999000U) ? 999U : (uint16_t)(ageMs / 1000U);

            (void)snprintf(disp, sizeof(disp), "%3us %.*s",
                           (unsigned)sec, (int)LOG_BODY_MAX, it->text);
            Diag_SetLine(i, disp, it->tx);
        }
        else
        {
            Diag_SetLine(i, NULL, 0U);
        }
    }
}

/**
  * 功    能：取新快照并整屏重填（切通道/清屏/RESUME 补刷用）
  * 参    数：ch  通道号
  * 返 回 值：无
  */
static void Diag_FillLines(uint8_t ch)
{
    Diag_Snapshot(ch);
    Diag_RenderLines(ch);
}

/**
  * 功    能：刷新 tab 文字，把过滤档挂在后缀上（"" / " T" / " R"）
  * 参    数：ch  通道号
  * 返 回 值：无
  * 补    充：原来过滤档显示在状态行，状态行让位给诊断卡后挂到 tab 上——
  *            屏内零中文，比加图标省事，也不占 LVGL 池
  */
static void Diag_UpdateTabLabel(uint8_t ch)
{
    (void)snprintf(s_tabTxt[ch], sizeof(s_tabTxt[ch]), "%s%s",
                   s_chName[ch], s_filterTag[s_filter[ch]]);
    lv_label_set_text_static(lv_obj_get_child(s_tab[ch], 0), s_tabTxt[ch]);
}

/**
  * 功    能：刷新 HOLD 键文字：AUTO 时 "HOLD"，冻结时 "RESUME+积压条数"
  * 参    数：无
  * 返 回 值：无
  * 补    充：积压量原来在状态行显示，现在压在键面上（"RESUME+12" 9 字符 = 54px，
  *            96px 键宽放得下）；超过 99 封顶，避免文字撑出按键
  */
static void Diag_UpdateHoldLabel(void)
{
    char b[sizeof(s_holdTxt)];

    if (s_follow != 0U)
    {
        (void)snprintf(b, sizeof(b), "HOLD");
    }
    else
    {
        /*HOLD 期间 s_lastSeq 故意不动，seq 差就是"冻结后攒下的条数"*/
        uint16_t backlog = (uint16_t)(CommLog_Seq(s_commCh) - s_lastSeq);
        if (backlog > 99U)
        {
            backlog = 99U;
        }
        (void)snprintf(b, sizeof(b), "RESUME+%u", (unsigned)backlog);
    }

    if (strncmp(b, s_holdTxt, sizeof(s_holdTxt)) != 0)
    {
        (void)strncpy(s_holdTxt, b, sizeof(s_holdTxt) - 1U);
        s_holdTxt[sizeof(s_holdTxt) - 1U] = '\0';
        lv_label_set_text_static(lv_obj_get_child(s_btnHold, 0), s_holdTxt);
    }
}

/**
  * 功    能：重算诊断卡六行（500ms 一次；不在本页时调用方已提前返回）
  * 参    数：无
  * 返 回 值：无
  * 补    充：数据源都是单写多读，直接读不加锁：
  *            CAN_GetStats（ISR/CanTask 写）、CommLog_Seq（各通信任务写）、
  *            Wifi_IsConnected / Mqtt_IsConnected / SDCard_IsReady（各任务写标志）
  */
static void Diag_RefreshRows(void)
{
    CanStats_t can;
    lv_mem_monitor_t mon;
    char     b[DIAG_ROW_TXT];
    uint8_t  st;
    uint8_t  wifi;
    uint8_t  mqtt;
    uint8_t  sd;
    uint32_t idleS;
    uint8_t  rst;

    /*r0 CAN 总线状态：BOFF > PASV/WARN > OK，tec/rec 是 CAN 自己的错误计数*/
    CAN_GetStats(&can);
    st = (can.state <= CAN_BUS_OFF) ? (uint8_t)can.state : (uint8_t)CAN_BUS_OFF;
    (void)snprintf(b, sizeof(b), "CAN %s TEC:%-3u REC:%-3u %u/s",
                   s_canState[st], (unsigned)can.tec, (unsigned)can.rec,
                   (unsigned)s_frameRate[0]);
    Diag_SetRow(0U, b, (st == (uint8_t)CAN_BUS_OK) ? DC_GREEN :
                       ((st == (uint8_t)CAN_BUS_WARNING) ? DC_WARN : DC_RED));

    /*r1 CAN 丢弃/发送错误：这三个数只要非 0 就说明链路或负载有问题。
     *过万压成 "12.3K"，否则长跑之后 10 位数会把行顶出卡片*/
    {
        char c[3][10];
        Diag_FmtCnt(c[0], sizeof(c[0]), can.rx_drop);
        Diag_FmtCnt(c[1], sizeof(c[1]), can.tx_drop);
        Diag_FmtCnt(c[2], sizeof(c[2]), can.tx_error);
        (void)snprintf(b, sizeof(b), "CAN drop rx:%s tx:%s err:%s",
                       c[0], c[1], c[2]);
    }
    Diag_SetRow(1U, b,
                ((can.rx_drop != 0U) || (can.tx_drop != 0U) || (can.tx_error != 0U))
                    ? DC_WARN : DC_MUTED);

    /*r2 485：收/发速率分开列。主站轮询时发送照常入环，光看总流量拔掉从站也一直是 1/s；
     *收发并列就能一眼看出"有请求发出去、没有回应回来"这种断链形态。
     *idle = 距上次收到回包的秒数，5s 没回包算可疑*/
    idleS = (uint32_t)(lv_tick_get() - s_lastRxMs[1]) / 1000U;
    if (idleS > 9999U)                /*封顶四位数，别让长跑后的秒数撑出行宽*/
    {
        idleS = 9999U;
    }
    (void)snprintf(b, sizeof(b), "485 tx %u/s rx %u/s idle %lus",
                   (unsigned)s_frameRate[1], (unsigned)s_rxRate[1],
                   (unsigned long)idleS);
    Diag_SetRow(2U, b, (idleS > 5U) ? DC_WARN : DC_MUTED);

    /*r3 上层链路：WiFi / MQTT / 存储*/
    wifi = Wifi_IsConnected();
    mqtt = Mqtt_IsConnected();
    sd   = SDCard_IsReady();
    (void)snprintf(b, sizeof(b), "NET WiFi:%s MQTT:%s SD:%s",
                   (wifi != 0U) ? "UP" : "DN", (mqtt != 0U) ? "UP" : "DN",
                   (sd != 0U) ? "OK" : "NO");
    Diag_SetRow(3U, b,
                ((wifi != 0U) && (mqtt != 0U) && (sd != 0U)) ? DC_GREEN : DC_WARN);

    /*r4 内存与时长：LVGL 池是本工程最紧的资源（定档 87%），到 90% 标红*/
    lv_mem_monitor(&mon);
    Diag_FmtCnt(s_heapTxt, sizeof(s_heapTxt), (uint32_t)xPortGetFreeHeapSize());
    Diag_FmtUptime(s_upTxt, sizeof(s_upTxt), lv_tick_get() / 60000U);
    (void)snprintf(b, sizeof(b), "SYS heap %sB lvgl %u%% up %s",
                   s_heapTxt, (unsigned)mon.used_pct, s_upTxt);
    Diag_SetRow(4U, b, (mon.used_pct >= 90U) ? DC_RED : DC_MUTED);

    /*r5 复位原因：看门狗复位说明系统不稳定，标红；导入提示期间被临时消息占用*/
    if (Diag_MsgActive() != 0U)
    {
        Diag_SetRow(5U, s_msg, DC_TEXT);
    }
    else
    {
        rst = g_sysResetCause;
        if (rst > (uint8_t)SYS_RST_LPWR)
        {
            rst = (uint8_t)SYS_RST_POR;
        }
        (void)snprintf(b, sizeof(b), "RST cause: %s", s_rstName[rst]);
        Diag_SetRow(5U, b, (rst == (uint8_t)SYS_RST_IWDG) ? DC_RED : DC_MUTED);
    }
}

/**
  * 功    能：150ms 轮询：AUTO 有新帧才重取快照，年龄列每轮重算；HOLD 只取导出结果
  * 参    数：timer  LVGL 定时器句柄，未使用
  * 返 回 值：无
  * 补    充：常驻定时器，非当前屏直接返回（一次指针比较，开销可忽略）；
  *            仍然只在 seq 变化时 Snapshot，否则每轮拷整环会让 drop 统计永远归零
  */
static void DiagLogTimerCb(lv_timer_t *timer)
{
    uint16_t seq;
    (void)timer;

    if (lv_scr_act() != s_diagScr)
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
            char m[DIAG_ROW_TXT];
            (void)snprintf(m, sizeof(m), "saved %u %s", (unsigned)rows, nm);
            Diag_SetMsg(m, 3000U);
        }
        else if (st == COMMDUMP_ST_FAIL)
        {
            Diag_SetMsg("export FAIL", 3000U);
        }
    }

    if (s_follow != 0U)
    {
        seq = CommLog_Seq(s_commCh);
        if (seq != s_lastSeq)
        {
            s_lastSeq = seq;
            Diag_Snapshot(s_commCh);
        }
        Diag_RenderLines(s_commCh);       /*年龄列按 150ms 走字，无新帧也要重算*/
    }
}

/**
  * 功    能：500ms 刷新诊断卡 + HOLD 键积压量
  * 参    数：timer  未使用
  * 返 回 值：无
  * 补    充：诊断数据变化慢，500ms 足够；不在本页直接返回，回页时由入口回调补刷一次
  */
static void DiagStatusTimerCb(lv_timer_t *timer)
{
    (void)timer;

    if (lv_scr_act() != s_diagScr)
    {
        return;
    }
    Diag_RefreshRows();
    Diag_UpdateHoldLabel();
}

/**
  * 功    能：1s 定时器：算三通道的入环速率和收帧速率，并记录各通道最近一次回包时刻
  * 参    数：timer  未使用
  * 返 回 值：无
  * 补    充：不按"当前通道"算——三通道都要显示在诊断卡上；6 次 16 位读，开销可忽略。
  *            不判断当前页，离开页面期间也保持基准连续，回来立刻就是对的数
  */
static void DiagRateTimerCb(lv_timer_t *timer)
{
    uint8_t  i;
    uint16_t seq;
    uint16_t rx;
    uint16_t oldRx;
    (void)timer;

    for (i = 0U; i < COMMLOG_CH_N; i++)
    {
        seq   = CommLog_Seq(i);
        rx    = CommLog_RxSeq(i);
        oldRx = s_rxPrev[i];

        s_frameRate[i] = (uint16_t)(seq - s_seqPrev[i]);
        s_rxRate[i]    = (uint16_t)(rx - oldRx);
        s_seqPrev[i]   = seq;
        s_rxPrev[i]    = rx;

        if (rx != oldRx)
        {
            s_lastRxMs[i] = lv_tick_get();
        }
    }
}

/**
  * 功    能：通道 tab 点击：切通道并立即重渲染；再点一次当前通道 = 切换过滤档
  * 参    数：event  LVGL 事件，user_data 存通道号
  * 返 回 值：无
  * 补    充：过滤档 ALL→T→R→ALL 挂在"重复点当前 tab"上，不新增按钮（池子紧）；
  *            当前档位显示在 tab 文字后缀，用户点一下就能看见自己触发了什么
  */
static void DiagTabEventCb(lv_event_t *event)
{
    uint8_t ch = (uint8_t)(uint32_t)(intptr_t)lv_event_get_user_data(event);
    uint8_t i;

    if (ch == s_commCh)
    {
        s_filter[ch] = (uint8_t)((s_filter[ch] + 1U) % COMMLOG_CH_N);
        Diag_UpdateTabLabel(ch);
        Diag_FillLines(ch);
        return;
    }

    s_commCh  = ch;
    s_lastSeq = CommLog_Seq(ch);            /*切通道以当前 seq 为基准，直接显示*/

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

    Diag_FillLines(ch);
    Diag_UpdateHoldLabel();
}

/**
  * 功    能：HOLD/RESUME 同键切换：冻结/恢复自动滚动
  * 参    数：event  未使用
  * 返 回 值：无
  * 补    充：HOLD 只冻结屏显，环形仍在记；切回 AUTO 时必须立刻补刷一次最新 4 行，
  *            再把采样 seq 对齐到当前值，否则下一次 150ms tick 会因 seq 未变而跳过刷新
  */
static void DiagHoldEventCb(lv_event_t *event)
{
    (void)event;

    s_follow = (s_follow != 0U) ? 0U : 1U;

    if (s_follow != 0U)
    {
        Diag_FillLines(s_commCh);
        s_lastSeq = CommLog_Seq(s_commCh);
    }
    Diag_UpdateHoldLabel();
}

/**
  * 功    能：长按 CLR：把当前通道环形导出成 CSV（写卡交给 SdCardTask）
  * 参    数：event  未使用
  * 返 回 值：无
  * 补    充：本回调只做"受理 + 显示 saving..."，绝不在这里碰 FatFs：
  *            写一张卡要几十到上百 ms，放在 GUI 线程会直接卡住画面与触摸。
  *            结果由 150ms 定时器 Poll 回来，成功显示 "saved N CM11290.CSV"。
  */
static void DiagClrLongEventCb(lv_event_t *event)
{
    uint8_t rc;
    (void)event;

    s_clrLong = 1U;                       /*吃掉抬手时紧跟的 CLICKED*/
    rc = CommDump_Request(s_commCh);
    if (rc == COMMDUMP_OK)
    {
        Diag_SetMsg("saving...", 4000U);
    }
    else if (rc == COMMDUMP_NOSD)
    {
        Diag_SetMsg("no SD card", 2000U);
    }
    else
    {
        Diag_SetMsg("busy", 1500U);
    }
}

/**
  * 功    能：CLR：清当前通道环形并立即显示空态
  * 参    数：event  未使用
  * 返 回 值：无
  * 补    充：清环会把 seq/rxSeq 归零，速率基准必须同步归零，否则下一次 1s 采样
  *            会拿"归零后的小数"减"清零前的大数"，差出 6 万多帧的假峰值
  */
static void DiagClrEventCb(lv_event_t *event)
{
    (void)event;

    /*长按导出的抬手也会派发一次 CLICKED：这里吃掉，长按不算清屏*/
    if (s_clrLong != 0U)
    {
        s_clrLong = 0U;
        return;
    }

    CommLog_Clear(s_commCh);
    s_lastSeq              = 0U;
    s_seqPrev[s_commCh]    = 0U;
    s_rxPrev[s_commCh]     = 0U;
    s_frameRate[s_commCh]  = 0U;
    s_rxRate[s_commCh]     = 0U;
    s_lastRxMs[s_commCh]   = lv_tick_get();
    Diag_FillLines(s_commCh);
    Diag_UpdateHoldLabel();
}

/**
  * 功    能：BACK：回主屏
  * 参    数：event  未使用
  * 返 回 值：无
  */
static void DiagBackEventCb(lv_event_t *event)
{
    (void)event;
    Gui_ShowMainScr();
}

/**
  * 功    能：建一个底部命令键（pill 白底 + pressed 态），返回按钮对象
  * 参    数：scr  页面对象；x/y/w/h 位置尺寸；text  键面文字；cb  点击回调
  * 返 回 值：按钮对象指针
  */
static lv_obj_t *Diag_CreateKey(lv_obj_t *scr, int16_t x, int16_t y,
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
  * 功    能：一次性搭建诊断页（GuiTask 初始化时调用一次）
  * 参    数：无
  * 返 回 值：无
  */
void GUI_CreateDiagScreen(void)
{
    lv_obj_t *card;
    uint8_t   i;

    s_diagScr = lv_obj_create(NULL);
    lv_obj_remove_style_all(s_diagScr);
    lv_obj_add_style(s_diagScr, &Gui_Styles()->bg, 0);

    /*── 上半屏：诊断卡六行 ──*/
    card = lv_obj_create(s_diagScr);
    lv_obj_remove_style_all(card);
    lv_obj_add_style(card, &Gui_Styles()->cardWhite, 0);
    lv_obj_set_size(card, DIAG_CARD_W, DIAG_CARD_H);
    lv_obj_set_pos(card, DIAG_CARD_X, DIAG_CARD_Y);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    for (i = 0U; i < DIAG_ROW_N; i++)
    {
        s_lblDiag[i] = lv_label_create(card);
        lv_label_set_text_static(s_lblDiag[i], s_diagTxt[i]);   /*空串，零堆*/
        lv_obj_set_style_text_font(s_lblDiag[i], BSP_Font_Mono8x16(), 0);
        lv_obj_set_style_text_color(s_lblDiag[i], COLOR_AL_TEXT2, 0);
        lv_obj_set_pos(s_lblDiag[i], 8, DIAG_ROW_Y(i));
        s_diagCol[i] = DC_MUTED;                                /*与初值颜色对齐，免得首刷多设一次*/
    }

    /*── 三通道 tab（点当前 tab 切过滤档，档位显示在文字后缀）──*/
    for (i = 0U; i < 3U; i++)
    {
        lv_obj_t *lbl;

        s_tab[i] = lv_btn_create(s_diagScr);
        lv_obj_remove_style_all(s_tab[i]);
        /*tab 用无阴影的普通键样式：阴影只留给主屏药丸（DESIGN §3）*/
        lv_obj_add_style(s_tab[i], &Gui_Styles()->btnWifi, 0);
        lv_obj_add_style(s_tab[i], &Gui_Styles()->pressed, LV_STATE_PRESSED);
        lv_obj_set_size(s_tab[i], 100, LOG_TAB_H);
        lv_obj_set_pos(s_tab[i], (int16_t)(6 + i * 102), LOG_TAB_Y);
        lv_obj_add_event_cb(s_tab[i], DiagTabEventCb, LV_EVENT_CLICKED,
                            (void *)(uint32_t)i);

        lbl = lv_label_create(s_tab[i]);
        lv_obj_set_style_text_font(lbl, BSP_Font_Ui12(), 0);
        lv_obj_center(lbl);

        lv_obj_set_style_bg_color(s_tab[i], COLOR_AL_CARD, 0);
        lv_obj_set_style_text_color(lbl, COLOR_AL_TEXT, 0);

        Diag_UpdateTabLabel(i);         /*写 s_tabTxt[i] 并让 label 指过去*/
    }
    /*默认选中 CAN：与 s_commCh=0 一致*/
    lv_obj_set_style_bg_color(s_tab[0], COLOR_AL_TEXT, 0);
    lv_obj_set_style_border_color(s_tab[0], COLOR_AL_TEXT, 0);
    lv_obj_set_style_text_color(lv_obj_get_child(s_tab[0], 0), COLOR_AL_CARD, 0);

    /*── 下半屏：原始帧白卡（4 行等宽）──*/
    card = lv_obj_create(s_diagScr);
    lv_obj_remove_style_all(card);
    lv_obj_add_style(card, &Gui_Styles()->cardWhite, 0);
    lv_obj_set_size(card, 308, LOG_CARD_H);
    lv_obj_set_pos(card, 6, LOG_CARD_Y);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    for (i = 0U; i < LOG_SHOW; i++)
    {
        s_lblLine[i] = lv_label_create(card);
        lv_label_set_text_static(s_lblLine[i], s_lineTxt[i]);   /*label 指向行缓存，文本零堆*/
        lv_obj_set_style_text_font(s_lblLine[i], BSP_Font_Mono8x16(), 0);
        lv_obj_set_pos(s_lblLine[i], 8, (int16_t)(1 + i * 16));
    }

    /*── 底部三键：HOLD/RESUME / CLR / BACK ──
     *CLR 额外挂长按：导出当前通道到 CSV（短按仍是清屏）*/
    s_btnHold = Diag_CreateKey(s_diagScr, 6, 196, 96, 24, "HOLD", DiagHoldEventCb);
    {
        lv_obj_t *btnClr = Diag_CreateKey(s_diagScr, 110, 196, 96, 24, "CLR", DiagClrEventCb);
        lv_obj_add_event_cb(btnClr, DiagClrLongEventCb, LV_EVENT_LONG_PRESSED, NULL);
    }
    (void)Diag_CreateKey(s_diagScr, 214, 196, 96, 24, "BACK", DiagBackEventCb);

    /*速率/回包基准取建页时刻的值：不这么做，第一个 1s 采样会把"开机以来的全部条数"
     *算成 1s 内的速率，屏上闪一下假峰值*/
    for (i = 0U; i < COMMLOG_CH_N; i++)
    {
        s_seqPrev[i]  = CommLog_Seq(i);
        s_rxPrev[i]   = CommLog_RxSeq(i);
        s_lastRxMs[i] = lv_tick_get();
    }

    Diag_FillLines(s_commCh);
    Diag_RefreshRows();
    Diag_UpdateHoldLabel();

    /*三个常驻定时器：150ms 刷帧 / 500ms 刷诊断卡 / 1s 算速率*/
    (void)lv_timer_create(DiagLogTimerCb, 150U, NULL);
    (void)lv_timer_create(DiagStatusTimerCb, 500U, NULL);
    (void)lv_timer_create(DiagRateTimerCb, 1000U, NULL);
}

/**
  * 功    能：主屏第四颗药丸 DIAG：点进诊断页
  * 参    数：event  未使用
  * 返 回 值：无
  * 补    充：页面已在 GuiTask 初始化时预建，这里只建入口并绑切屏；
  *            进页前补刷一次，避免离开期间 500ms 定时器早退导致首帧是旧数据
  */
static void DiagEntryEventCb(lv_event_t *event)
{
    (void)event;
    Diag_RefreshRows();
    Diag_UpdateHoldLabel();
    lv_scr_load_anim(s_diagScr, LV_SCR_LOAD_ANIM_FADE_ON, 150, 0, false);
}

void GUI_CreateDiagEntry(lv_obj_t *scr)
{
    lv_obj_t *btn = lv_btn_create(scr);
    lv_obj_t *lbl;

    lv_obj_remove_style_all(btn);
    lv_obj_add_style(btn, &Gui_Styles()->pill, 0);
    lv_obj_add_style(btn, &Gui_Styles()->pressed, LV_STATE_PRESSED);
    lv_obj_set_size(btn, GUI_PILL_W, GUI_PILL_H);
    lv_obj_set_pos(btn, GUI_PILL_X(3), GUI_PILL_Y);
    lv_obj_add_event_cb(btn, DiagEntryEventCb, LV_EVENT_CLICKED, NULL);

    lbl = lv_label_create(btn);
    lv_label_set_text_static(lbl, "DIAG");
    lv_obj_center(lbl);
}
