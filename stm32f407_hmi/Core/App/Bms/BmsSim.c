/* BmsSim.c
 * 虚拟 AFE 与保护状态机：默认 5 串 3.70V、25℃、0A、SOC 80%。
 * 每 200ms 重算总压/压差/保护标志，并通过 g_bmsData 发布。
 * 只做学习与联调用的仿真，不替代真实 BQ76920 的模拟特性。
 */
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

#include "BmsData.h"
#include "BmsSim.h"
#include "BmsState.h"      /* P1-2 五态状态机：IDLE/CHARGE/DISCHARGE/PROTECT/RECOVER */
#include "AlarmMgr.h"      /* P1-3 联锁：读报警快照的 interlockMask */
#include "Filter.h"        /* P1-7 温度采样：3 点中值 + 一阶低通 */
#include "usart.h"
#include <string.h>

#define BMS_SIM_PERIOD_MS       200U
#define BMS_CELL_DEFAULT_MV     3700U
#define BMS_CELL_MIN_MV         2500U
#define BMS_CELL_MAX_MV         4500U
#define BMS_OV_MV               4250U       /* 过压阈值 */
#define BMS_UV_MV               3000U       /* 欠压阈值 */
#define BMS_OC_DISCHARGE_MA     10000       /* 放电过流 10A */
#define BMS_OC_CHARGE_MA        8000        /* 充电过流 8A */
#define BMS_OT_C10              550         /* 过温 55.0℃ */
#define BMS_UT_C10              (-100)      /* 低温 -10.0℃ */
#define BMS_IMBALANCE_MV        300U        /* 压差告警 300mV */
#define BMS_BALANCE_START_MV    30U         /* 压差超过 30mV 开始均衡 */
#define BMS_BALANCE_DIFF_MV     20U         /* 高于最低节 20mV 的参与均衡 */
#define BMS_CAPACITY_MAH        5000.0f

volatile BmsData_t g_bmsData;

static uint16_t s_cellMv[BMS_CELL_MAX];
static uint8_t  s_cellCount = BMS_CELL_MAX;
static int32_t  s_currentMa;
static int16_t  s_tempC10[BMS_TEMP_MAX];
static MedianIir_t s_tempFilter[BMS_TEMP_MAX];   /* 每通道独立滤波器（P1-7） */
static float    s_socF = 80.0f;
static uint8_t  s_mosChgReq = 1U;
static uint8_t  s_mosDsgReq = 1U;
static uint8_t  s_linkUp = 1U;      /* 链路模拟：0=停止发布，给 OFFLINE 报警做用例 */
static uint16_t s_lastFlags;
static osTimerId_t s_timer;

/**
  * 功    能：按当前输入重算总压、压差、保护标志、SOC、MOS 与均衡状态
  * 参    数：无
  * 返 回 值：无
  * 补    充：只在定时器任务里调用，写 g_bmsData 时关中断保护
  */
static void BmsSim_Recalc(void)
{
    uint8_t  i;
    int16_t  tempFilt[BMS_TEMP_MAX];
    uint16_t sum = 0U;
    uint16_t maxMv = 0U;
    uint16_t minMv = 0xFFFFU;
    uint16_t flags = 0U;
    uint8_t  balance = 0U;
    uint8_t  chg;
    uint8_t  dsg;
    uint8_t  inhibit;
    uint8_t  faultActive;
    uint8_t  st;
    AlarmSnapshot_t alm;

    for (i = 0U; i < s_cellCount; i++)
    {
        uint16_t mv = s_cellMv[i];

        sum = (uint16_t)(sum + mv);
        if (mv > maxMv) maxMv = mv;
        if (mv < minMv) minMv = mv;

        if (mv > BMS_OV_MV) flags |= BMS_PF_OV;
        if (mv < BMS_UV_MV) flags |= BMS_PF_UV;
    }

    if (s_currentMa > BMS_OC_DISCHARGE_MA)
    {
        flags |= BMS_PF_OC;
    }
    if (s_currentMa < -BMS_OC_CHARGE_MA)
    {
        flags |= BMS_PF_OC;
    }

    /* 温度先过滤再判定：注入的 s_tempC10 是"传感器原始值"，保护与发布都用滤波输出 */
    for (i = 0U; i < BMS_TEMP_MAX; i++)
    {
        tempFilt[i] = (int16_t)Filter_Update(&s_tempFilter[i], (int32_t)s_tempC10[i]);
        if (tempFilt[i] > BMS_OT_C10) flags |= BMS_PF_OT;
        if (tempFilt[i] < BMS_UT_C10) flags |= BMS_PF_UT;
    }

    if ((uint16_t)(maxMv - minMv) > BMS_IMBALANCE_MV)
    {
        flags |= BMS_PF_IMBALANCE;
    }

    /* 均衡：压差够大且不在大电流放电时，对高于最低节的单体开启 */
    if (((uint16_t)(maxMv - minMv) > BMS_BALANCE_START_MV) && (s_currentMa < 500))
    {
        for (i = 0U; i < s_cellCount; i++)
        {
            if (s_cellMv[i] > (uint16_t)(minMv + BMS_BALANCE_DIFF_MV))
            {
                balance |= (uint8_t)(1U << i);
            }
        }
    }

    /* 保护动作：过压只关充电，欠压只开放电，过流/过温两边都关 */
    chg = s_mosChgReq;
    dsg = s_mosDsgReq;
    if ((flags & (BMS_PF_OV | BMS_PF_OC | BMS_PF_OT | BMS_PF_UT)) != 0U) chg = 0U;
    if ((flags & (BMS_PF_UV | BMS_PF_OC | BMS_PF_OT | BMS_PF_UT)) != 0U) dsg = 0U;

    /* 软件联锁（P1-3）：严重报警按映射表提前禁止充/放，BmsSim 用它拉低 MOS 输出。
     * 与上面 AFE 硬保护是两道防线：联锁阈值更早，硬保护是最后一道。
     * 真板模式下 BMS 板自己执行保护；F407 的联锁位经 Modbus 0x0034 对外输出。 */
    Alarm_GetSnapshot(&alm);
    inhibit = alm.interlockMask;
    if ((inhibit & ALM_INHIBIT_CHG) != 0U) chg = 0U;
    if ((inhibit & ALM_INHIBIT_DSG) != 0U) dsg = 0U;

    /* 状态机（P1-2）：故障定义 = AFE 硬保护动作位（不含只告警的压差位）
     * 或软件联锁动作位；故障优先于充放方向判定。 */
    faultActive = (uint8_t)((((flags & (uint16_t)0x001FU) != 0U) ||
                             (inhibit != ALM_INHIBIT_NONE)) ? 1U : 0U);
    st = BmsState_Eval(faultActive, s_currentMa, (uint32_t)osKernelGetTickCount());

    /* RECOVER 恢复观察期内保持 MOS 关断，等 2s 稳定期满回 IDLE 后下一拍再放开；
     * 防止故障刚清除时带载/带充立刻把条件打回去造成反复打嗝 */
    if (st == (uint8_t)BMS_ST_RECOVER)
    {
        chg = 0U;
        dsg = 0U;
    }

    /* SOC 安时积分：放电减少、充电增加，容量按 5Ah 估算 */
    s_socF -= ((float)s_currentMa * ((float)BMS_SIM_PERIOD_MS / 1000.0f)
               / 3600.0f / BMS_CAPACITY_MAH) * 100.0f;
    if (s_socF > 100.0f) s_socF = 100.0f;
    if (s_socF < 0.0f)   s_socF = 0.0f;

    taskENTER_CRITICAL();
    g_bmsData.cellCount   = s_cellCount;
    for (i = 0U; i < s_cellCount; i++)
    {
        g_bmsData.cellMv[i] = s_cellMv[i];
    }
    g_bmsData.packMv      = sum;
    g_bmsData.maxCellMv   = maxMv;
    g_bmsData.minCellMv   = minMv;
    g_bmsData.deltaMv     = (uint16_t)(maxMv - minMv);
    g_bmsData.currentMa   = s_currentMa;
    for (i = 0U; i < BMS_TEMP_MAX; i++)
    {
        g_bmsData.tempC10[i] = tempFilt[i];
    }
    g_bmsData.tempValid   = 1U;     /* 仿真两路温度都有效，不显示 NTC 未接警告 */
    g_bmsData.soc         = (uint8_t)(s_socF + 0.5f);
    g_bmsData.soh         = 100U;
    g_bmsData.protectFlags = flags;
    g_bmsData.balanceMask  = balance;
    g_bmsData.mosChg      = chg;
    g_bmsData.mosDsg      = dsg;
    g_bmsData.state       = st;
    g_bmsData.updateSeq++;      /* 供报警管理判断"数据还在更新" */
    taskEXIT_CRITICAL();

    /* 只在新故障出现时打印，避免 200ms 刷屏 */
    if ((flags & (uint16_t)~s_lastFlags) != 0U)
    {
        UART_Printf("[BMS] protect flags=0x%04X chg=%u dsg=%u\r\n",
                    (unsigned)flags, (unsigned)chg, (unsigned)dsg);
    }
    s_lastFlags = flags;
}

/**
  * 功    能：仿真定时器回调，200ms 重算一次
  * 参    数：argument  未使用
  * 返 回 值：无
  */
static void BmsSim_TimerCb(void *argument)
{
    (void)argument;

    /* 链路模拟断开：整帧不发布，g_bmsData 停在最后一帧、updateSeq 停走，
     * 3s 后 AlarmMgr 判 ALM_BMS_OFFLINE —— 与真板拔掉 485 线走同一条判定路径 */
    if (s_linkUp == 0U)
    {
        return;
    }
    BmsSim_Recalc();
}

/**
  * 功    能：初始化默认数据并启动 200ms 仿真定时器
  * 参    数：无
  * 返 回 值：无
  */
void BmsSim_Init(void)
{
    uint8_t i;

    memset((void *)&g_bmsData, 0, sizeof(g_bmsData));

    for (i = 0U; i < BMS_CELL_MAX; i++)
    {
        s_cellMv[i] = BMS_CELL_DEFAULT_MV;
    }
    s_cellCount = BMS_CELL_MAX;
    s_currentMa = 0;
    s_tempC10[0] = 250;
    s_tempC10[1] = 248;
    Filter_Init(&s_tempFilter[0], s_tempC10[0]);
    Filter_Init(&s_tempFilter[1], s_tempC10[1]);
    s_socF = 80.0f;
    s_mosChgReq = 1U;
    s_mosDsgReq = 1U;
    s_linkUp = 1U;
    s_lastFlags = 0U;

    BmsSim_Recalc();

    s_timer = osTimerNew(BmsSim_TimerCb, osTimerPeriodic, NULL, NULL);
    if (s_timer != NULL)
    {
        (void)osTimerStart(s_timer, BMS_SIM_PERIOD_MS);
    }
}

/**
  * 功    能：取一份 BMS 快照，临界区保证多字段一致性
  * 参    数：out  输出快照，不可为 NULL
  * 返 回 值：无
  */
void Bms_GetSnapshot(BmsData_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = *(BmsData_t *)&g_bmsData;
    taskEXIT_CRITICAL();
}

/**
  * 功    能：注入单体电压，编号从 1 开始
  * 参    数：idx1  单体编号 1~BMS_CELL_MAX；mv  电压 2500~4500
  * 返 回 值：1=成功，0=参数非法
  */
uint8_t BmsSim_SetCellMv(uint8_t idx1, uint16_t mv)
{
    if ((idx1 < 1U) || (idx1 > s_cellCount))
    {
        return 0U;
    }
    if ((mv < BMS_CELL_MIN_MV) || (mv > BMS_CELL_MAX_MV))
    {
        return 0U;
    }
    s_cellMv[idx1 - 1U] = mv;
    return 1U;
}

/**
  * 功    能：注入电流，正=放电，负=充电
  * 参    数：ma  电流 mA，范围 ±20000
  * 返 回 值：无
  */
void BmsSim_SetCurrentMa(int32_t ma)
{
    if (ma > 20000)  ma = 20000;
    if (ma < -20000) ma = -20000;
    s_currentMa = ma;
}

/**
  * 功    能：注入温度，编号从 1 开始
  * 参    数：idx1  温度通道 1~BMS_TEMP_MAX；c10  温度 ×10℃，-400~1000
  * 返 回 值：1=成功，0=参数非法
  */
uint8_t BmsSim_SetTempC10(uint8_t idx1, int16_t c10)
{
    if ((idx1 < 1U) || (idx1 > BMS_TEMP_MAX))
    {
        return 0U;
    }
    if ((c10 < -400) || (c10 > 1000))
    {
        return 0U;
    }
    s_tempC10[idx1 - 1U] = c10;
    return 1U;
}

/**
  * 功    能：清除保护标志，恢复 MOS 请求为全开
  * 参    数：无
  * 返 回 值：无
  */
void BmsSim_ClearFaults(void)
{
    s_mosChgReq = 1U;
    s_mosDsgReq = 1U;
    s_lastFlags = 0U;
}

/**
  * 功    能：手动设置 MOS 请求状态，保护触发时仍会被覆盖
  * 参    数：chg  1=请求开充电 MOS；dsg  1=请求开放电 MOS
  * 返 回 值：无
  */
void BmsSim_SetMos(uint8_t chg, uint8_t dsg)
{
    s_mosChgReq = (chg != 0U) ? 1U : 0U;
    s_mosDsgReq = (dsg != 0U) ? 1U : 0U;
}

/**
  * 功    能：模拟通信链路通/断
  * 参    数：up  0=断开（停止发布）；非 0=恢复
  * 返 回 值：无
  * 补    充：断开只是"不再产生新帧"，已有快照保持原样，
  *            这样读到的是最后一帧正常数据，正是真板掉线的表现
  */
void BmsSim_SetLinkUp(uint8_t up)
{
    s_linkUp = (up != 0U) ? 1U : 0U;
}

/**
  * 功    能：查询链路模拟状态
  * 参    数：无
  * 返 回 值：1=通，0=断
  */
uint8_t BmsSim_GetLinkUp(void)
{
    return s_linkUp;
}
