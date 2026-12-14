/* GuiCommon.h
 * GUI 模块公共接口：颜色宏、样式对象、屏幕创建与轮询回调。
 * 拆分后各文件只通过本头文件交互，禁止 extern 其它文件的 static 控件。
 */
#ifndef __GUI_COMMON_H
#define __GUI_COMMON_H

#include <stdint.h>
#include "lvgl.h"
#include "bsp_font_mono.h"
#include "bsp_font_ui.h"

/*配色方案（RGB565）
 * 旧名字保留成语义别名，值统一指向下面的 Apple 浅色 token——四个页面共用一套色板，
 * 各页代码里出现的老名字不必动，改色只改 token 一处。*/
#define COLOR_BG_TOP         COLOR_AL_BG        /* 屏幕底（旧"渐变顶"，渐变已取消） */
#define COLOR_BG_BOT         COLOR_AL_BG        /* 屏幕底/密码弹层底（旧"渐变底"） */
#define COLOR_CARD           COLOR_AL_CARD      /* 卡片面 */
#define COLOR_CARD_BORDER    COLOR_AL_HAIRLINE  /* 卡片边/进度条底 */
#define COLOR_TEXT           COLOR_AL_TEXT      /* 主文字 */
#define COLOR_TEXT_MUTED     COLOR_AL_TEXT2     /* 次要文字 */
#define COLOR_CARD_TEXT_DARK COLOR_AL_TEXT2     /* 卡片标签文字 */

#define COLOR_ACCENT_GREEN   COLOR_AL_GREEN     /* 成功/LED 绿 */
#define COLOR_ACCENT_GREEN_D lv_color_hex(0x248a3d) /* 白底上可读的深绿（正常告警文字） */
#define COLOR_ACCENT_BLUE    COLOR_AL_BLUE      /* 交互强调蓝 */
#define COLOR_ACCENT_BLUE_D  lv_color_hex(0x0055b3) /* 蓝的深色档 */
#define COLOR_ACCENT_TEMP    COLOR_AL_RED       /* 历史命名，实际语义=异常/告警红 */
#define COLOR_ACCENT_HUMI    COLOR_AL_BLUE      /* 湿度点 */
#define COLOR_ACCENT_LIGHT   COLOR_AL_YELLOW    /* 光照点 */

/*──────────────── Apple 浅色 token（DESIGN_项目GUI_Apple浅色320 §1，唯一色板）────────────────
 * 上来这几行是"屏幕、白卡、文字"三级；带 AL_ 前缀是为了和上面旧深色板共存，
 * 其余四页迁完（DESIGN §6 收尾）后旧板整段删除，届时统一去掉 AL_ 前缀。
 * 注释里的 rgba 是设计稿原值，括号内是本屏 TN 屏上等效的实心色（LVGL 只有实心色）。 */
#define COLOR_AL_BG         lv_color_hex(0xececf0)   /* --bg        屏幕底（原 #f5f5f7 与白卡分不开，加深） */
#define COLOR_AL_CARD       lv_color_hex(0xffffff)   /* --card      白卡面 */
#define COLOR_AL_TEXT       lv_color_hex(0x1d1d1f)   /* --text      主文字 */
#define COLOR_AL_TEXT2      lv_color_hex(0x666666)   /* --text2     rgba(0,0,0,.60) 叠白≈#666，次级文字 */
#define COLOR_AL_TEXT80     lv_color_hex(0x333333)   /* --text80    rgba(0,0,0,.80) 叠白≈#333，正文 */
#define COLOR_AL_BLUE       lv_color_hex(0x0071e3)   /* --blue      唯一交互强调色 */
#define COLOR_AL_LINK       lv_color_hex(0x0066cc)   /* --link      收方向(R) 数据编码 */
#define COLOR_AL_TX         lv_color_hex(0xc93400)   /* --tx        发方向(T) 数据编码（深橙，白底可读） */
#define COLOR_AL_ORANGE     lv_color_hex(0xc93400)   /* --orange    温度数据点；与 --tx 同值但语义不同，禁互相引用 */
#define COLOR_AL_RED        lv_color_hex(0xff3b30)   /* --red       异常/失败 */
#define COLOR_AL_GREEN      lv_color_hex(0x34c759)   /* --green     成功/LED 绿 */
#define COLOR_AL_YELLOW     lv_color_hex(0xb8a000)   /* --yellow    光照点（原样稿私造 #b8a000 提为 token） */
#define COLOR_AL_HAIRLINE   lv_color_hex(0xd0d0d4)   /* --hairline  rgba(0,0,0,.18) 叠白≈#d0d0d4，1px 边 */
#define COLOR_AL_TRACK      lv_color_hex(0xd4d4d7)   /* --track     rgba(120,120,128,.32) 叠白，开关关态轨 */
#define COLOR_AL_PRESSED    lv_color_hex(0xe2e4ea)   /* --pressed   按压态 */

/* ── 主屏底部药丸键几何（四颗 WiFi/BMS/OTA/DIAG，入口各自文件建）── */
#define GUI_PILL_N      4                               /* 药丸颗数（DESIGN §4 四药丸，样稿口径） */
#define GUI_PILL_W      72                              /* 药丸宽 = (306 - 3*6) / 4 */
#define GUI_PILL_H      28                              /* 药丸高（触摸目标 ≥20px） */
#define GUI_PILL_Y      186                             /* 药丸顶边 y，底边余 26px 呼吸区 */
#define GUI_PILL_X(i)   (7 + (GUI_PILL_W + 6) * (i))    /* 第 i 颗（0~3）左边 x：7/85/163/241 */

/* 可复用样式对象：由 GuiTask.c 初始化，其他 GUI 文件只读使用 */
typedef struct
{
  lv_style_t bg;        /* 全屏底色（Apple 浅灰，旧各页共用） */
  lv_style_t card;      /* 白卡：radius 8、内边距 8、无边框无阴影 */
  lv_style_t cardLabel; /* 卡片数值文字（16px） */
  lv_style_t cardSub;   /* 卡片标签文字（12px 次级灰） */
  lv_style_t btnGreen;  /* 成功色按钮（实心绿 + 白字） */
  lv_style_t btnBlue;   /* 强调色按钮（实心蓝 + 白字） */
  lv_style_t btnWifi;   /* 普通按钮（白底 + hairline 描边 + 深色字） */
  lv_style_t status;    /* 状态/注解文字（12px 次级灰） */
  lv_style_t accentBar; /* 卡片左侧色条 */

  /* ── Apple 浅色组（主屏及后续新页复用，勿另起一套）── */
  lv_style_t cardWhite; /* 白卡：radius 8，内边距 0（主屏按绝对坐标排） */
  lv_style_t hairline;  /* 1px 分隔线（唯一允许的"边"） */
  lv_style_t txtMuted;  /* 次级文字 ui12（4bpp SemiBold） */
  lv_style_t txtTitle;  /* 标题/正文 ui16（4bpp SemiBold） */
  lv_style_t txtMono;   /* 数据等宽 8x16（固定网格/hex） */
  lv_style_t txtValue;  /* 大号读数 等宽 10x20（主屏数值） */
  lv_style_t pill;      /* 药丸键：白底 + hairline 描边 + 全项目唯一保留的阴影 */
  lv_style_t pressed;   /* 按压态底色 --pressed */
  lv_style_t swTrack;   /* 开关轨（关态） */
  lv_style_t swKnobLt;  /* 开关滑块：白色 + 1px hairline 描边，无阴影 */
} GuiStyles_t;

GuiStyles_t *Gui_Styles(void);

void Gui_ShowMainScr(void);
void GUI_GetFwVersion(uint8_t *major, uint8_t *minor, uint8_t *fromMeta);

void GUI_CreateMainScreen(void);
void GUI_CreateWifiScreen(void);
void GUI_CreateOtaScreen(void);
void GUI_CreateBmsScreen(void);
void GUI_CreateWifiEntry(lv_obj_t *scr);
void GUI_CreateUpdateEntry(lv_obj_t *scr);
void GUI_CreateBmsEntry(lv_obj_t *scr);

void GUI_RefreshMainOtaEntry(void);

void SensorRefreshTimerCb(lv_timer_t *timer);
void WifiEventTimerCb(lv_timer_t *timer);
void OtaStatusTimerCb(lv_timer_t *timer);

/* 诊断页（2026-12-09 由通信监视页改造）：预建于 GuiTask 初始化，入口药丸在主屏。
 * 上半屏链路健康/错误计数/复位原因，下半屏 CAN/485/MQTT 原始帧 */
void GUI_CreateDiagScreen(void);          /* 一次性搭建诊断页（诊断卡 + 4 行原始帧 + HOLD/CLR/BACK） */
void GUI_CreateDiagEntry(lv_obj_t *scr);  /* 主屏第四颗药丸 DIAG */

/* 报警页（2026-12-14）：主屏状态栏报警胶囊进入，活动报警列表 + 全部确认 + 返回 */
void GUI_CreateAlarmScreen(void);         /* 一次性搭建报警页 */
void GUI_ShowAlarmScreen(void);           /* 切换动画进入报警页 */
void GUI_RefreshAlarmScreen(void);        /* 用报警快照刷新列表（1s） */
void GUI_RefreshAlarmChip(void);          /* 刷新主屏状态栏的报警胶囊（1s） */

#endif /* __GUI_COMMON_H */
