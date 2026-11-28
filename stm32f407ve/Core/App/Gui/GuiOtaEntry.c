/* GuiOtaEntry.c
 * 主屏底部 OTA 药丸：按钮创建、新版本高亮、点击进入 OTA 页。
 * 所有 lv_* 只在 GuiTask 线程调用。
 */

#include "lvgl.h"
#include "OtaData.h"
#include "GuiCommon.h"
#include "GuiOtaInternal.h"

/* 主屏 OTA 入口按钮：检查到新版本时这颗药丸换成 --blue，避免新开弹窗 */
static lv_obj_t *s_btnMainOta;
static lv_obj_t *s_lblMainOta;

/**
  * 功    能：点主屏 Upgrade 按钮：进入 OTA 页并按结果自动检查
  * 参    数：event LVGL 事件，原样转给页面入口
  * 返 回 值：无
  */
static void OtaEntryEventCb(lv_event_t *event)
{
  GuiOta_EnterPage(event);
}

/**
  * 功    能：主屏底部第三颗药丸 OTA：点进去自动检查更新
  * 参    数：scr 主屏对象
  * 返 回 值：无
  * 补    充：原来「FW Update + OTA」两个按钮已合并——检查、确认、备份、下载都在同一条
  *            流程里；串口 IAP 收进 OTA 页标题栏的 Serial
  */
void GUI_CreateUpdateEntry(lv_obj_t *scr)
{
  s_btnMainOta = lv_btn_create(scr);
  lv_obj_remove_style_all(s_btnMainOta);
  lv_obj_add_style(s_btnMainOta, &Gui_Styles()->pill, 0);
  lv_obj_add_style(s_btnMainOta, &Gui_Styles()->pressed, LV_STATE_PRESSED);
  lv_obj_set_size(s_btnMainOta, GUI_PILL_W, GUI_PILL_H);
  lv_obj_set_pos(s_btnMainOta, GUI_PILL_X(2), GUI_PILL_Y);
  lv_obj_add_event_cb(s_btnMainOta, OtaEntryEventCb, LV_EVENT_CLICKED, NULL);

  s_lblMainOta = lv_label_create(s_btnMainOta);
  lv_label_set_text(s_lblMainOta, "OTA");
  lv_obj_center(s_lblMainOta);
}

/**
  * 功    能：主屏 OTA 药丸高亮：检查到新版本就整颗变 --blue，下载成功（checkVer 清零）后恢复
  * 参    数：无
  * 返 回 值：无
  * 补    充：只改局部样式，不动共享的 Gui_Styles()->pill，避免影响另外三颗药丸
  */
void GUI_RefreshMainOtaEntry(void)
{
  if (s_btnMainOta != NULL)
  {
    static uint8_t otaHi = 0U;
    uint8_t hi = (g_otaStatus.checkVer != 0U) ? 1U : 0U;

    if (hi != otaHi)
    {
      otaHi = hi;
      lv_obj_set_style_bg_color(s_btnMainOta,
                                (hi != 0U) ? COLOR_AL_BLUE : COLOR_AL_CARD, 0);
      lv_obj_set_style_border_color(s_btnMainOta,
                                    (hi != 0U) ? COLOR_AL_BLUE : COLOR_AL_HAIRLINE, 0);
      lv_obj_set_style_shadow_color(s_btnMainOta,
                                    (hi != 0U) ? COLOR_AL_BLUE : lv_color_black(), 0);
      lv_obj_set_style_text_color(s_lblMainOta,
                                  (hi != 0U) ? lv_color_hex(0xffffff) : COLOR_AL_TEXT, 0);
    }
  }
}
