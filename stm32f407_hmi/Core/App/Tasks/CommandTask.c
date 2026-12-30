/* USER CODE BEGIN Header */
/* CommandTask.c
 * 串口命令解析：从 CommandQueue 取 USART1 字节，组帧校验后把每对 {颜色,状态}
 * 投递 LEDQueue，由 LEDTask 点灯。
 */
/* 协议帧 [0xAA][LEN][COLOR1][STATE1]...[CHECKSUM]
 * 字段        长度  含义              取值                 谁写谁读
 * HEAD        1B    包头              0xAA                 上位机写，本任务读
 * LEN         1B    整帧长度(含头尾)  4~30                 上位机写，本任务读
 * COLOR/STATE 2B    颜色与状态成对    COLOR 1~3，STATE 0/1 上位机写，本任务读
 * CHECKSUM    1B    前 LEN-1 字节累加 0~255(uint8 截断)    上位机写，本任务读
 * COLOR 1=红 2=绿 3=蓝，本板只有绿/蓝，红被忽略；STATE 0=灭 1=亮
 */
/* USER CODE END Header */

#include "cmsis_os2.h"
#include "main.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "lvgl.h"
#include "bsp_IWDG.h"
#include "bsp_OtaCfg.h"
#include "bsp_MqttCfg.h"
#include "bsp_LogFile.h"
#include "LEDType.h"
#include "PowerMgr.h"
#include "WifiNet.h"
#include "BmsData.h"
#include "BmsSim.h"
#include "BmsProto.h"           /*真板模式控制子命令 BMS_CTRL_* 定义*/
#include "BmsMaster.h"          /*真板模式控制入口：投递给 BMS 主站任务*/
#include "comm_log.h"
#include "bsp_SDCard.h"
#include "bsp_History.h"
#include "bsp_Power.h"
#include "bsp_RS485.h"          /*BMS_SOURCE_RS485：判断仿真注入是否有效*/
#include "AlarmMgr.h"           /*bms status 附带报警快照，供回归脚本断言*/
#include "ParamStore.h"         /*param 命令：参数双备份查看/修改/故障注入*/
#include "bsp_24C02.h"          /*param raw：直接看 EEPROM 原始字节（排查持久化）*/
#include "PerfLat.h"            /*perf 命令：DWT 测中断响应与任务切换耗时*/
#include "bsp_LCD_ILI9341.h"
#include <stdio.h>
#include <string.h>

/*队列句柄由 freertos.c 创建*/
extern osMessageQueueId_t CommandQueueHandle;
extern osMessageQueueId_t LEDQueueHandle;

/*协议常量*/
#define CMD_FRAME_HEAD      0xAAU   /*包头*/
#define CMD_FRAME_MIN_LEN   4U      /*整帧长度下限 4 字节*/
#define CMD_FRAME_BUF_SIZE  30U     /*接收缓冲大小，也是整帧最大长度*/

/*协议颜色码到 LEDColor 映射，不支持的颜色返回 0xFF*/
#define CMD_COLOR_RED       1U
#define CMD_COLOR_GREEN     2U
#define CMD_COLOR_BLUE      3U
#define CMD_COLOR_INVALID   0xFFU

/*文本行命令缓冲：otacfg/mqttcfg <host> [port]，与 0xAA 二进制帧共用 USART1*/
#define CMD_LINE_BUF_SIZE   80U

static char    s_line[CMD_LINE_BUF_SIZE];
static uint8_t s_lineLen = 0U;

/**
  * 功    能：处理 bms 调试命令，用于没有真实 AFE 时注入电压/电流/温度并观察保护
  * 参    数：arg  子命令：status / cell <1-5> <mv> / cur <ma> / temp <1-2> <c10> / link <0|1> / clear / mos <chg> <dsg>
  * 返 回 值：无
  * 补    充：只操作 BmsSim，不碰真实硬件；接真 AFE 后这些命令可以保留为测试入口。
  *            BMS_SOURCE_RS485=1（真板模式）下 BmsSim 不初始化，注入会被明确拒绝、只放行 status
  */
static void Command_HandleBms(const char *arg)
{
  int a;
  int b;
  BmsData_t d;
  AlarmSnapshot_t alm;

#if BMS_SOURCE_RS485
  /*真板模式：控制命令经 BmsMasterTask 以 FUN=04 下发给 BMS（命令低频，入队即返回，
   *实际结果看任务随后回读 FUN=03 打印的 chg/dsg）；其余注入类命令仍拒绝*/
  if ((strncmp(arg, "chg ", 4U) == 0U) && (sscanf(arg, "chg %d", &a) == 1))
  {
    if ((a == 0) || (a == 1))
    {
      uint8_t busy = BmsMaster_PostCtrl((a != 0) ? BMS_CTRL_CHG_ON : BMS_CTRL_CHG_OFF);
      UART_Printf("[BMS] ctrl chg=%d %s\r\n", a, (busy == 0U) ? "queued" : "queue busy");
    }
    else
    {
      UART_Printf("[CMD] usage: bms chg <0|1>\r\n");
    }
    return;
  }
  if ((strncmp(arg, "dsg ", 4U) == 0U) && (sscanf(arg, "dsg %d", &a) == 1))
  {
    if ((a == 0) || (a == 1))
    {
      uint8_t busy = BmsMaster_PostCtrl((a != 0) ? BMS_CTRL_DSG_ON : BMS_CTRL_DSG_OFF);
      UART_Printf("[BMS] ctrl dsg=%d %s\r\n", a, (busy == 0U) ? "queued" : "queue busy");
    }
    else
    {
      UART_Printf("[CMD] usage: bms dsg <0|1>\r\n");
    }
    return;
  }
  if (strcmp(arg, "clr") == 0)
  {
    uint8_t busy = BmsMaster_PostCtrl(BMS_CTRL_CLEAR_ALERT);
    UART_Printf("[BMS] ctrl clear alert %s\r\n", (busy == 0U) ? "queued" : "queue busy");
    return;
  }
  if (strcmp(arg, "ship") == 0)
  {
    uint8_t busy = BmsMaster_PostCtrl(BMS_CTRL_ENTER_SHIP);
    UART_Printf("[BMS] ctrl ship %s (BMS will power off)\r\n", (busy == 0U) ? "queued" : "queue busy");
    return;
  }
  /*真板模式下 freertos.c 不调用 BmsSim_Init，注入进去也没人发布。
   *这里必须明说，否则看起来像"命令坏了"——只有 status 在真板模式下有意义*/
  if (strcmp(arg, "status") != 0)
  {
    UART_Printf("[BMS] injection ignored: BMS_SOURCE_RS485=1, rebuild with 0 to inject\r\n");
    return;
  }
#endif

  if (strcmp(arg, "status") == 0)
  {
    Bms_GetSnapshot(&d);
    UART_Printf("[BMS] pack=%umV cur=%ldmA soc=%u%% state=%u pf=0x%04X\r\n",
                (unsigned)d.packMv, (long)d.currentMa, (unsigned)d.soc,
                (unsigned)d.state, (unsigned)d.protectFlags);
    UART_Printf("[BMS] cell: %u %u %u %u %u mV, max=%u min=%u dV=%u\r\n",
                (unsigned)d.cellMv[0], (unsigned)d.cellMv[1],
                (unsigned)d.cellMv[2], (unsigned)d.cellMv[3],
                (unsigned)d.cellMv[4],
                (unsigned)d.maxCellMv, (unsigned)d.minCellMv, (unsigned)d.deltaMv);
    UART_Printf("[BMS] temp=%d,%d Cx10 chg=%u dsg=%u bal=0x%02X\r\n",
                (int)d.tempC10[0], (int)d.tempC10[1],
                (unsigned)d.mosChg, (unsigned)d.mosDsg, (unsigned)d.balanceMask);

    /*报警快照单独一行：回归脚本靠 alm= 这一行做位判定，比解析异步 [ALM] 日志稳*/
    Alarm_GetSnapshot(&alm);
    UART_Printf("[BMS] alm=0x%04X unack=0x%04X lv=%u il=0x%02X dtc=0x%04X\r\n",
                (unsigned)alm.activeMask, (unsigned)alm.unackedMask,
                (unsigned)alm.highestLevel, (unsigned)alm.interlockMask,
                (unsigned)alm.primaryDtc);
#if BMS_SOURCE_RS485
    UART_Printf("[BMS] seq=%u src=RS485 (link sim n/a)\r\n", (unsigned)d.updateSeq);
#else
    UART_Printf("[BMS] seq=%u sim=%s\r\n", (unsigned)d.updateSeq,
                (BmsSim_GetLinkUp() != 0U) ? "link-up" : "link-DOWN");
#endif
    return;
  }

  if (sscanf(arg, "cell %d %d", &a, &b) == 2)
  {
    if (BmsSim_SetCellMv((uint8_t)a, (uint16_t)b) != 0U)
    {
      UART_Printf("[BMS] cell %d = %d mV\r\n", a, b);
    }
    else
    {
      UART_Printf("[CMD] usage: bms cell <1-5> <2500-4500>\r\n");
    }
    return;
  }

  if (sscanf(arg, "cur %d", &a) == 1)
  {
    BmsSim_SetCurrentMa(a);
    UART_Printf("[BMS] current = %d mA\r\n", a);
    return;
  }

  if (sscanf(arg, "temp %d %d", &a, &b) == 2)
  {
    if (BmsSim_SetTempC10((uint8_t)a, (int16_t)b) != 0U)
    {
      UART_Printf("[BMS] temp%d = %d x10C\r\n", a, b);
    }
    else
    {
      UART_Printf("[CMD] usage: bms temp <1-2> <-400-1000>\r\n");
    }
    return;
  }

  if (sscanf(arg, "link %d", &a) == 1)
  {
    BmsSim_SetLinkUp((uint8_t)((a != 0) ? 1U : 0U));
    if (a != 0)
    {
      UART_Printf("[BMS] link = up\r\n");
    }
    else
    {
      UART_Printf("[BMS] link = DOWN, expect ALM_BMS_OFFLINE in 3s\r\n");
    }
    return;
  }

  if (strcmp(arg, "clear") == 0)
  {
    BmsSim_ClearFaults();
    UART_Printf("[BMS] faults cleared\r\n");
    return;
  }

  if (sscanf(arg, "mos %d %d", &a, &b) == 2)
  {
    BmsSim_SetMos((uint8_t)a, (uint8_t)b);
    UART_Printf("[BMS] mos request chg=%d dsg=%d\r\n", a, b);
    return;
  }

#if BMS_SOURCE_RS485
  UART_Printf("[CMD] usage: bms status|chg <0|1>|dsg <0|1>|clr|ship\r\n");
#else
  UART_Printf("[CMD] usage: bms status|cell <1-5> <mv>|cur <ma>|temp <1-2> <c10>|link <0|1>|clear|mos <chg> <dsg>\r\n");
#endif
}

/**
  * 功    能：参数双备份调试命令：查看两份副本状态、改 Modbus 地址、注入单份损坏
  * 参    数：arg  子命令：空/show | addr <1-247> | fault <a|b>
  * 返 回 值：无
  * 补    充：只允许本任务（CommandTask）写 24C02 参数区——ParamStore 单写者约定
  */
static void Command_HandleParam(const char *arg)
{
  ParamStoreInfo_t info;
  int a;
  char ch;
  uint8_t slot;

  if ((arg[0] == '\0') || (strcmp(arg, "show") == 0))
  {
    ParamStore_GetInfo(&info);
    UART_Printf("[PARAM] addr=%u seq=%lu active=%c A:%s(seq=%lu) B:%s(seq=%lu)\r\n",
                (unsigned)info.mbAddr, (unsigned long)info.seq,
                (info.active == 0U) ? 'A' : 'B',
                (info.validA != 0U) ? "ok" : "BAD", (unsigned long)info.seqA,
                (info.validB != 0U) ? "ok" : "BAD", (unsigned long)info.seqB);
    return;
  }
  if (strcmp(arg, "raw") == 0)
  {
    uint8_t ra[8] = {0};
    uint8_t rb[8] = {0};
    uint8_t i;

    if (AT24C02_ReadBytes(0x00U, ra, 8U) != 0U)
    {
      UART_Printf("[PARAM] rawA read fail\r\n");
      return;
    }
    if (AT24C02_ReadBytes(0x20U, rb, 8U) != 0U)
    {
      UART_Printf("[PARAM] rawB read fail\r\n");
      return;
    }
    UART_Printf("[PARAM] rawA:");
    for (i = 0U; i < 8U; i++)
    {
      UART_Printf(" %02X", (unsigned)ra[i]);
    }
    UART_Printf("\r\n[PARAM] rawB:");
    for (i = 0U; i < 8U; i++)
    {
      UART_Printf(" %02X", (unsigned)rb[i]);
    }
    UART_Printf("\r\n");
    return;
  }
  if (sscanf(arg, "addr %d", &a) == 1)
  {
    if ((a < (int)PARAM_MB_ADDR_MIN) || (a > (int)PARAM_MB_ADDR_MAX))
    {
      UART_Printf("[CMD] usage: param addr <1-247>\r\n");
      return;
    }
    if (ParamStore_SetModbusAddr((uint8_t)a) != 0U)
    {
      UART_Printf("[PARAM] addr=%d saved\r\n", a);
    }
    else
    {
      UART_Printf("[PARAM] addr=%d save FAIL (EEPROM write)\r\n", a);
    }
    return;
  }
  if (sscanf(arg, "fault %c", &ch) == 1)
  {
    if ((ch == 'a') || (ch == 'A'))
    {
      slot = 0U;
    }
    else if ((ch == 'b') || (ch == 'B'))
    {
      slot = 1U;
    }
    else
    {
      slot = 0xFFU;
    }
    if (slot > 1U)
    {
      UART_Printf("[CMD] usage: param fault <a|b>\r\n");
      return;
    }
    if (ParamStore_DebugCorrupt(slot) == 0U)
    {
      UART_Printf("[PARAM] fault injected: slot %c CRC broken, reboot to see recovery\r\n",
                  (slot == 0U) ? 'A' : 'B');
    }
    else
    {
      UART_Printf("[PARAM] fault inject FAIL\r\n");
    }
    return;
  }
  UART_Printf("[CMD] usage: param | param addr <1-247> | param fault <a|b>\r\n");
}

/**
  * 功    能：解析一行文本命令；支持 otacfg / mqttcfg 与调试用 at <原始指令>
  * 参    数：line  以 '\0' 结尾的一行
  * 返 回 值：无
  * 补    充：这里只解析并投队列，写文件由 WifiTask 完成；
  *            绝不能在本任务直接调用 OTA_Config_Set()/Mqtt_Config_Set()（LittleFS 单写者）
  */
static void Command_HandleLine(const char *line)
{
  char host[64];
  unsigned int port = 0U;
  int n;
  OtaServerCfg_t cfg;
  MqttBrokerCfg_t mqttCfg;

  /*BMS 仿真调试：没有 AFE 硬件时用串口注入电压/电流/温度*/
  if ((strncmp(line, "bms", 3U) == 0) && ((line[3] == '\0') || (line[3] == ' ')))
  {
    Command_HandleBms((line[3] == ' ') ? (line + 4) : "");
    PowerMgr_Feed();
    return;
  }

  /*参数双备份：param [show] | param addr <1-247> | param fault <a|b>*/
  if ((strncmp(line, "param", 5U) == 0U) && ((line[5] == '\0') || (line[5] == ' ')))
  {
    Command_HandleParam((line[5] == ' ') ? (line + 6) : "");
    PowerMgr_Feed();
    return;
  }

  if ((strncmp(line, "comm", 4U) == 0U) && ((line[4] == '\0') || (line[4] == ' ')))
  {
    /*通信日志导出：和长按 CLR 走同一条路径，串口里也能触发（现场没法点屏时用）
     *写法：comm dump [0|1|2]  0=CAN 1=485 2=MQTT，缺省 0*/
    unsigned int ch = 0U;
    uint8_t      rc;
    const char  *arg = (line[4] == ' ') ? (line + 5) : "";

    if ((strncmp(arg, "dump", 4U) != 0) || ((arg[4] != '\0') && (arg[4] != ' ')))
    {
      UART_Printf("[CMD] usage: comm dump [0|1|2]\r\n");
      return;
    }
    if (arg[4] == ' ')
    {
      (void)sscanf(arg + 5, "%u", &ch);
    }
    if (ch >= 3U) { ch = 0U; }
    rc = CommDump_Request((uint8_t)ch);
    UART_Printf("[CMD] comm dump ch=%u -> %s\r\n", ch,
                (rc == COMMDUMP_OK) ? "accepted" :
                ((rc == COMMDUMP_NOSD) ? "no SD" : "busy"));
    return;
  }

  if ((strncmp(line, "file", 4U) == 0U) && (line[4] == ' '))
  {
    /*串口取文件：file ls / file cat <8.3 文件名>
     *读卡动作在 SdCardTask 里做（FatFs 非线程安全），这里只置请求*/
    const char *arg = line + 5;

    if (strcmp(arg, "ls") == 0)
    {
      uint8_t rc = SDCard_RequestList();
      UART_Printf("[CMD] file ls -> %s\r\n", (rc == SDCARD_REQ_OK) ? "accepted" :
                  ((rc == SDCARD_REQ_NOSD) ? "no SD" : "busy"));
      return;
    }
    if (strcmp(arg, "hist") == 0)
    {
      /*HIST.CSV 被写句柄常年占着，只能走 History 自己的导出*/
      (void)History_RequestDump();
      UART_Printf("[CMD] file hist -> accepted (stream starts in ~20ms)\r\n");
      return;
    }
    if (strncmp(arg, "cat ", 4U) == 0)
    {
      uint8_t rc = SDCard_RequestCat(arg + 4);
      UART_Printf("[CMD] file cat %s -> %s\r\n", arg + 4,
                  (rc == SDCARD_REQ_OK)     ? "accepted" :
                  (rc == SDCARD_REQ_NOSD)   ? "no SD" :
                  (rc == SDCARD_REQ_NAME)   ? "bad name (8.3 only)" : "busy");
      return;
    }
    UART_Printf("[CMD] usage: file ls | file cat <NAME.EXT>\r\n");
    return;
  }

  if ((strncmp(line, "otacfg", 6U) == 0) && (line[6] == ' '))
  {
    n = sscanf(line + 7, "%63s %u", host, &port);
    if(n < 1)
    {
      UART_Printf("[CMD] usage: otacfg <host> [port]\r\n");
      return;
    }
    if(n == 1)
    {
      /*没给端口就沿用当前生效值*/
      OTA_Config_Get(&cfg);
      port = cfg.port;
    }
    if((port < 1U) || (port > 65535U))
    {
      UART_Printf("[CMD] usage: otacfg <host> [port]\r\n");
      return;
    }

    Wifi_PostSetOtaCfg(host, (uint16_t)port);
    UART_Printf("[CMD] otacfg queued: %s:%u\r\n", host, port);
    PowerMgr_Feed();
    return;
  }

  if ((strncmp(line, "mqttcfg", 7U) == 0) && (line[7] == ' '))
  {
    n = sscanf(line + 8, "%63s %u", host, &port);
    if(n < 1)
    {
      UART_Printf("[CMD] usage: mqttcfg <host> [port]\r\n");
      return;
    }
    if(n == 1)
    {
      /*没给端口就沿用当前生效值*/
      Mqtt_Config_Get(&mqttCfg);
      port = mqttCfg.port;
    }
    if((port < 1U) || (port > 65535U))
    {
      UART_Printf("[CMD] usage: mqttcfg <host> [port]\r\n");
      return;
    }

    Wifi_PostSetMqttCfg(host, (uint16_t)port);
    UART_Printf("[CMD] mqttcfg queued: %s:%u\r\n", host, port);
    PowerMgr_Feed();
    return;
  }

  /*调试：at <原始指令>，由 WifiTask 转发给 ESP8266 并打印应答*/
  if ((strncmp(line, "at ", 3U) == 0) && (line[3] != '\0'))
  {
    Wifi_PostAtProbe(line + 3);
    UART_Printf("[CMD] at queued: %s\r\n", line + 3);
    PowerMgr_Feed();
    return;
  }

  /*调试：perf 用 DWT 周期计数器实测中断响应延迟与任务切换耗时（不依赖示波器）*/
  if (strcmp(line, "perf") == 0)
  {
    PerfLat_Run();
    PowerMgr_Feed();
    return;
  }

  /*调试：mem 打印此刻的内存账（FreeRTOS 堆 + LVGL 池），给在线取证留出口。
   *[MEM] 体检任务只在开机 20s/120s 各打一轮就自删，OTA 下载、命令风暴这些
   *晚于 120s 的场景没有现场，所以补这条按需查询*/
  if (strcmp(line, "mem") == 0)
  {
    lv_mem_monitor_t mon;

    /*LVGL 不是线程安全的：遍历分配块时不能让 GUI 任务插进来 lv_mem_alloc，
     *拷结构体进临界区；打印留区外（UART_Printf 要等互斥锁与 DMA）*/
    taskENTER_CRITICAL();
    lv_mem_monitor(&mon);
    taskEXIT_CRITICAL();

    UART_Printf("[MEM] heap: free=%u min_ever=%u total=%u\r\n",
                (unsigned)xPortGetFreeHeapSize(),
                (unsigned)xPortGetMinimumEverFreeHeapSize(),
                (unsigned)configTOTAL_HEAP_SIZE);
    UART_Printf("[MEM] lvgl: total=%u free=%u used_pct=%u%% big_free=%u frag=%u%%\r\n",
                (unsigned)mon.total_size, (unsigned)mon.free_size,
                (unsigned)mon.used_pct, (unsigned)mon.free_biggest_size,
                (unsigned)mon.frag_pct);
    PowerMgr_Feed();
    return;
  }

  /*调试：pwr 打印供电/背光/息屏状态；pwr bl <0~100> 直接调背光，
   *用来对比不同亮度下的整板电流（配合 USB 电流表或后续 INA219）*/
  if ((strncmp(line, "pwr", 3U) == 0U) && ((line[3] == '\0') || (line[3] == ' ')))
  {
    const char *arg = (line[3] == ' ') ? &line[4] : "";

    if (strncmp(arg, "bl ", 3U) == 0)
    {
      int v = -1;

      if ((sscanf(&arg[3], "%d", &v) == 1) && (v >= 0) && (v <= 100))
      {
        LCD_BacklightSet((uint8_t)v);
        UART_Printf("[PWR] backlight=%d%%\r\n", v);
      }
      else
      {
        UART_Printf("[PWR] usage: pwr bl 0~100\r\n");
      }
      return;      /*调亮度不重置息屏计时，否则连续调参永远不息屏*/
    }

    {
      uint16_t mv  = Power_ReadVddMv();
      uint8_t  bl  = LCD_BacklightGet();
      uint16_t ma  = Power_EstimateMa(bl, Wifi_IsConnected(), SDCard_IsReady());
      uint32_t mw  = (3300UL * (uint32_t)ma) / 1000UL;
      /*4S 2Ah 锂电 = 29.6Wh，按 90% 降压效率折 26.64Wh；用 0.1h 单位算，避免浮点*/
      uint32_t run = (mw == 0UL) ? 0UL : (266400UL / mw);

      UART_Printf("[PWR] vdd=%umV bl=%u%% sleep=%u up=%lus\r\n",
                  (unsigned)mv, (unsigned)bl,
                  (unsigned)PowerMgr_IsSleeping(),
                  (unsigned long)(HAL_GetTick() / 1000UL));
      UART_Printf("[PWR] est=%umA@3V3 %lumW run=~%lu.%luh (4S2Ah/90%%)\r\n",
                  (unsigned)ma, (unsigned long)mw,
                  (unsigned long)(run / 10UL), (unsigned long)(run % 10UL));
    }
    PowerMgr_Feed();
    return;
  }

  /*调试：把 TF 卡上的日志文件回传到串口，电脑端无需读卡器*/
  if (strcmp(line, "logdump") == 0)
  {
    if (LogFile_RequestDump() != 0U)
    {
      UART_Printf("[CMD] logdump queued\r\n");
    }
    else
    {
      /*日志没打开（如卡没插/没格式化）必须说出来，别让人对着不存在的输出等*/
      UART_Printf("[CMD] logdump rejected: log not open\r\n");
    }
    PowerMgr_Feed();
    return;
  }
}

/**
  * 功    能：把串口协议里的颜色码（1~3）翻成 LED 枚举
  * 参    数：code  协议颜色码，取值 1~3
  * 返 回 值：绿/蓝对应枚举，红及其它值返回 (LEDColor)0xFF
  */
static LEDColor Command_MapColor(uint8_t code)
{
  LEDColor color;

  switch(code)
  {
    case CMD_COLOR_GREEN:
      color = LEDColor_Green;
      break;
    case CMD_COLOR_BLUE:
      color = LEDColor_Blue;
      break;
    default:
      color = (LEDColor)CMD_COLOR_INVALID;   /*红色等不支持的颜色，忽略*/
      break;
  }
  return color;
}

/**
  * 功    能：串口命令任务：从 CommandQueue 取字节拼成一条命令，解析后执行（点灯等）
  * 参    数：argument  未使用，任务参数
  * 返 回 值：无
  * 补    充：取消息带 1s 超时，所以即使没命令进来也会定期报心跳
  */
void StartCommandTask(void *argument)
{
  (void)argument;

  uint8_t receive = 0U;
  uint8_t command[CMD_FRAME_BUF_SIZE];
  uint8_t commandIndex = 0U;    /*已存入字节数*/
  uint8_t commandLength = 0U;   /*本帧总长度*/

  /*打开 USART1 中断接收*/
  UART1_Receive_Start();

  for(;;)
  {
    Watchdog_Heartbeat(WDT_TASK_COMMAND);

    /*最多等 1s 就回来喂心跳，不能改 portMAX_DELAY，否则无命令时被判卡死*/
    if(osMessageQueueGet(CommandQueueHandle, &receive, NULL, 1000U) != osOK)
    {
      continue;
    }

    /*文本行命令分流：帧空闲时，非 0xAA 的可打印字节按行累积；
     *半行文本被 0xAA 打断就丢弃，接下来交给帧状态机*/
    if((commandIndex == 0U) && (receive != CMD_FRAME_HEAD))
    {
      if((receive == '\r') || (receive == '\n'))
      {
        if(s_lineLen > 0U)
        {
          s_line[s_lineLen] = '\0';
          Command_HandleLine(s_line);
          s_lineLen = 0U;
        }
      }
      else if((receive >= 0x20U) && (receive <= 0x7EU))
      {
        if(s_lineLen < (CMD_LINE_BUF_SIZE - 1U))
        {
          s_line[s_lineLen++] = (char)receive;
        }
        else
        {
          s_lineLen = 0U;   /*超长行整体丢弃，等下一条换行*/
        }
      }
      continue;
    }

    if(commandIndex == 0U)
    {
      /*找包头*/
      if(receive == CMD_FRAME_HEAD)
      {
        s_lineLen = 0U;     /*帧头打断半行文本，避免残字串到下一条命令*/
        command[commandIndex++] = receive;
      }
    }
    else if(commandIndex == 1U)
    {
      /*第二字节为整帧长度，越界丢弃*/
      if((receive < CMD_FRAME_MIN_LEN) || (receive > (uint8_t)sizeof(command)))
      {
        commandIndex = 0U;   /*长度越界，重新找包头*/
        continue;
      }
      commandLength = receive;
      command[commandIndex++] = receive;
    }
    else
    {
      /*依次收负载与校验字节*/
      command[commandIndex++] = receive;

      if(commandIndex == commandLength)
      {
        /*整帧收完，累加前 LEN-1 字节*/
        uint8_t checksum = 0U;
        for(uint8_t i = 0U; i < (uint8_t)(commandLength - 1U); i++)
        {
          checksum += command[i];
        }

        if(checksum == command[commandLength - 1U])
        {
          /*合法命令算用户活动，刷新息屏计时*/
          PowerMgr_Feed();
          for(uint8_t i = 2U; i < (uint8_t)(commandLength - 2U); i += 2U)   /*步长 2，{颜色,状态} 成对*/
          {
            LEDColor color = Command_MapColor(command[i]);
            if(color == (LEDColor)CMD_COLOR_INVALID)
            {
              continue;   /*不支持的颜色，跳过这一对*/
            }

            LEDMessage message;             /*[2026-11-27 规约④] 8B 按值入队，不再堆分配*/
            message.color = color;
            message.state = (command[i + 1U] != 0U) ? LEDState_On : LEDState_Off;
            /*0 tick 投递，队列满就丢弃，消息在栈上无需释放*/
            (void)osMessageQueuePut(LEDQueueHandle, &message, 0U, 0U);
          }
        }

        /*帧尾不论校验结果都复位状态机*/
        commandIndex = 0U;
        commandLength = 0U;
      }
    }
  }
}
