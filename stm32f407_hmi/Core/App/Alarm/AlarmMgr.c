/* AlarmMgr.c
 * 报警管理：把 BMS、传感器、通信链路的状态统一折算成一组报警位，
 * 负责置位/清除（带回差）、确认标志和变更日志。
 *
 * 设计约束：
 *   - 只依赖 g_bmsData / g_sensorData 契约，不关心数据来自真板还是 BmsSim；
 *   - 只有 MonitorTask 调用 Alarm_Poll，状态写者唯一；确认接口可能来自 GUI 任务，
 *     所以提交状态时进临界区；
 *   - 置位阈值和清除阈值分开（回差），避免在阈值附近来回抖动刷屏；
 *   - 日志只在报警集合变化时打印，500ms 周期不会刷屏。
 */
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "AlarmMgr.h"
#include "AlarmEvent.h"     /*P1-5 报警事件落盘（SET/CLR/ACK 写 ALM.CSV）*/
#include "BmsData.h"
#include "SensorData.h"
#include "usart.h"

#define ALM_POLL_MS          500U   /* 必须与 MonitorTask 的调用周期一致 */
#define ALM_LINK_TIMEOUT_MS  3000U  /* 连续 3s 没有新帧判链路断开 */

/* 回差阈值：SET=置位阈值，CLR=清除阈值，中间是死区。
 * 软件联锁线（本文件）不晚于 BmsSim 的 AFE 硬保护线；两者关系见
 * 对话文件/08_规格/报警联锁与编码统一_规格_2026-12-16/spec.md */
#define ALM_CELL_OV_SET_MV   4200U
#define ALM_CELL_OV_CLR_MV   4150U
#define ALM_CELL_UV_SET_MV   3100U  /* 低于此值置位；BmsSim 硬保护在 3000mV */
#define ALM_CELL_UV_CLR_MV   3200U  /* 高于此值清除 */
#define ALM_CELL_DV_SET_MV   100U
#define ALM_CELL_DV_CLR_MV   80U
#define ALM_TEMP_OT_SET_C10  550    /* 55.0℃ */
#define ALM_TEMP_OT_CLR_C10  500    /* 50.0℃ */
#define ALM_TEMP_UT_SET_C10  0      /* 0.0℃；BmsSim 硬保护在 -10.0℃ */
#define ALM_TEMP_UT_CLR_C10  30     /* 3.0℃ */
#define ALM_CURR_OC_SET_MA   5000   /* 2Ah 包约 2.5C，按需改；BmsSim 硬保护 10000/8000mA */
#define ALM_CURR_OC_CLR_MA   4500

/* 报警策略表：报警码 / protectFlags / DTC / 等级 / 联锁动作 的唯一事实来源 */
typedef struct
{
    uint16_t    code;       /* ALM_* 单个报警位 */
    uint16_t    protect;    /* 对应的 BMS_PF_* 位；0=无对应保护位 */
    uint16_t    dtc;        /* DTC_* 对外稳定编码 */
    uint8_t     level;      /* AlarmLevel_t */
    uint8_t     inhibit;    /* ALM_INHIBIT_* 联锁动作 */
    const char *name;       /* GUI / 日志短名 */
} AlarmPolicy_t;

/* 顺序即优先级：CRITICAL 在前，primaryDtc 取第一个命中项 */
static const AlarmPolicy_t s_policy[] =
{
    { ALM_BMS_OV,        BMS_PF_OV,        DTC_BMS_OV,        ALM_LV_CRITICAL, ALM_INHIBIT_CHG,  "OV"      },
    { ALM_BMS_UV,        BMS_PF_UV,        DTC_BMS_UV,        ALM_LV_CRITICAL, ALM_INHIBIT_DSG,  "UV"      },
    { ALM_BMS_OC,        BMS_PF_OC,        DTC_BMS_OC,        ALM_LV_CRITICAL, ALM_INHIBIT_BOTH, "OC"      },
    { ALM_BMS_OT,        BMS_PF_OT,        DTC_BMS_OT,        ALM_LV_CRITICAL, ALM_INHIBIT_BOTH, "OT"      },
    { ALM_BMS_UT,        BMS_PF_UT,        DTC_BMS_UT,        ALM_LV_CRITICAL, ALM_INHIBIT_BOTH, "UT"      },
    { ALM_BMS_OFFLINE,   0U,               DTC_BMS_OFFLINE,   ALM_LV_CRITICAL, ALM_INHIBIT_NONE, "OFFLINE" },
    { ALM_BMS_IMBALANCE, BMS_PF_IMBALANCE, DTC_BMS_IMBALANCE, ALM_LV_WARNING,  ALM_INHIBIT_NONE, "IMB"     },
    { ALM_SENSOR_FAULT,  0U,               DTC_SENSOR_FAULT,  ALM_LV_WARNING,  ALM_INHIBIT_NONE, "SENSOR"  }
};
#define ALARM_POLICY_N  (sizeof(s_policy) / sizeof(s_policy[0]))

static uint16_t s_active;           /* 当前活动报警 */
static uint16_t s_acked;            /* 已确认位，仅对活动位有意义 */
static uint16_t s_seq;              /* 报警集合版本号 */
static uint16_t s_lastUpdateSeq;    /* 上次看到的 BMS 发布序号 */
static uint16_t s_staleMs;          /* BMS 数据未更新的累计时长 */
static uint8_t  s_sensorSeen;       /* 传感器曾经有效过，才把后来的失效当故障 */

/**
  * 功    能：把某个报警位按"置位条件/清除条件"更新到局部集合里
  * 参    数：act       局部报警集合（指针，避免在临界区里做判定）
  *            code      报警码
  *            setNow    1=满足置位条件
  *            clearNow  1=满足清除条件
  * 返 回 值：无
  * 补    充：两个条件都不满足时保持原状态，这就是回差死区
  */
static void Alarm_EvalBit(uint16_t *act, uint16_t code, uint8_t setNow, uint8_t clearNow)
{
    if ((*act & code) == 0U)
    {
        if (setNow != 0U)
        {
            *act |= code;
        }
    }
    else
    {
        if (clearNow != 0U)
        {
            *act &= (uint16_t)~code;
        }
    }
}

/**
  * 功    能：按报警集合算最高等级
  * 参    数：mask  报警集合
  * 返 回 值：AlarmLevel_t
  * 补    充：过压/欠压/过流/过温/低温/链路断开算严重，其余算告警
  */
uint8_t Alarm_LevelOfMask(uint16_t mask)
{
    uint8_t i;
    uint8_t hasWarn = 0U;

    for (i = 0U; i < ALARM_POLICY_N; i++)
    {
        if ((mask & s_policy[i].code) == 0U)
        {
            continue;
        }
        if (s_policy[i].level == (uint8_t)ALM_LV_CRITICAL)
        {
            return (uint8_t)ALM_LV_CRITICAL;
        }
        hasWarn = 1U;
    }
    return (hasWarn != 0U) ? (uint8_t)ALM_LV_WARNING : (uint8_t)ALM_LV_NONE;
}

/**
  * 功    能：按报警集合算联锁动作：严重报警 → 禁充/禁放
  * 参    数：mask  报警集合
  * 返 回 值：ALM_INHIBIT_* 位组合
  */
uint8_t Alarm_InterlockOfMask(uint16_t mask)
{
    uint8_t i;
    uint8_t inh = ALM_INHIBIT_NONE;

    for (i = 0U; i < ALARM_POLICY_N; i++)
    {
        if ((mask & s_policy[i].code) != 0U)
        {
            inh = (uint8_t)(inh | s_policy[i].inhibit);
        }
    }
    return inh;
}

/**
  * 功    能：按报警集合算等价的 protectFlags 位
  * 参    数：mask  报警集合
  * 返 回 值：BMS_PF_* 位组合；OFFLINE/SENSOR_FAULT 无对应保护位
  */
uint16_t Alarm_ProtectMaskOf(uint16_t mask)
{
    uint8_t  i;
    uint16_t pf = 0U;

    for (i = 0U; i < ALARM_POLICY_N; i++)
    {
        if ((mask & s_policy[i].code) != 0U)
        {
            pf = (uint16_t)(pf | s_policy[i].protect);
        }
    }
    return pf;
}

/**
  * 功    能：按报警集合取最高优先级的 DTC
  * 参    数：mask  报警集合
  * 返 回 值：表中第一个命中的 DTC；无活动报警返回 DTC_NONE
  * 补    充：表按 CRITICAL 在前排序，所以"第一个"就是最高优先级
  */
uint16_t Alarm_PrimaryDtc(uint16_t mask)
{
    uint8_t i;

    for (i = 0U; i < ALARM_POLICY_N; i++)
    {
        if ((mask & s_policy[i].code) != 0U)
        {
            return s_policy[i].dtc;
        }
    }
    return DTC_NONE;
}

/**
  * 功    能：按单个报警位查 DTC
  * 参    数：code  单个 ALM_* 位
  * 返 回 值：DTC_*；未识别返回 DTC_NONE
  */
uint16_t Alarm_DtcOf(uint16_t code)
{
    uint8_t i;

    for (i = 0U; i < ALARM_POLICY_N; i++)
    {
        if (s_policy[i].code == code)
        {
            return s_policy[i].dtc;
        }
    }
    return DTC_NONE;
}

/**
  * 功    能：初始化报警状态，启动时调一次
  * 参    数：无
  * 返 回 值：无
  */
void Alarm_Init(void)
{
    s_active = 0U;
    s_acked = 0U;
    s_seq = 0U;
    s_lastUpdateSeq = 0U;
    s_staleMs = ALM_LINK_TIMEOUT_MS;   /* 启动即视为未收到数据，等第一帧来清 */
    s_sensorSeen = 0U;
}

/**
  * 功    能：周期判定：链路 → 传感器 → BMS 电压/温度/电流 → 提交并打印变更
  * 参    数：无
  * 返 回 值：无
  * 补    充：必须在任务上下文调用，周期 500ms
  */
void Alarm_Poll(void)
{
    BmsData_t b;
    uint8_t  tempValid;
    uint16_t act;
    uint16_t prev;
    uint16_t setBits;
    uint16_t clrBits;
    uint8_t  linkLost;
    uint8_t  i;

    taskENTER_CRITICAL();
    b = g_bmsData;
    tempValid = g_sensorData.temp_valid;
    act = s_active;
    taskEXIT_CRITICAL();

    /* ---- 链路：updateSeq 有变化就刷新计时，3s 不变判离线 ---- */
    if (b.updateSeq != s_lastUpdateSeq)
    {
        s_lastUpdateSeq = b.updateSeq;
        s_staleMs = 0U;
    }
    else if (s_staleMs < 0xFFFFU)
    {
        s_staleMs = (uint16_t)(s_staleMs + ALM_POLL_MS);
    }
    linkLost = (s_staleMs >= ALM_LINK_TIMEOUT_MS) ? 1U : 0U;
    Alarm_EvalBit(&act, ALM_BMS_OFFLINE, linkLost, (uint8_t)(linkLost == 0U));

    /* ---- 传感器：启动阶段先不算故障，等它有效过一次再判失效 ---- */
    if (tempValid != 0U)
    {
        s_sensorSeen = 1U;
    }
    Alarm_EvalBit(&act, ALM_SENSOR_FAULT,
                  (uint8_t)((s_sensorSeen != 0U) && (tempValid == 0U)),
                  (uint8_t)(tempValid != 0U));

    /* ---- BMS 数值类报警：链路断开时数据已过期，全部清掉，只保留离线 ---- */
    if ((linkLost == 0U) && (b.cellCount > 0U))
    {
        uint16_t vmax = 0U;
        uint16_t vmin = 0xFFFFU;
        uint16_t dv;
        int16_t  tmax = -32768;
        int16_t  tmin = 32767;
        uint8_t  tempCount = 0U;
        int32_t  iabs;
        uint8_t  ovSet;
        uint8_t  ovClr;
        uint8_t  uvSet;
        uint8_t  uvClr;

        for (i = 0U; (i < b.cellCount) && (i < BMS_CELL_MAX); i++)
        {
            if (b.cellMv[i] > vmax)
            {
                vmax = b.cellMv[i];
            }
            if (b.cellMv[i] < vmin)
            {
                vmin = b.cellMv[i];
            }
        }
        dv = (uint16_t)(vmax - vmin);

        for (i = 0U; i < BMS_TEMP_MAX; i++)
        {
            int16_t t = b.tempC10[i];

            /* 超出 -40~100℃ 视为未接或异常通道，不参与判定 */
            if ((t >= -400) && (t <= 1000))
            {
                if (t > tmax) { tmax = t; }
                if (t < tmin) { tmin = t; }
                tempCount++;
            }
        }

        /* 阈值判定与 protectFlags 取"或"：真板给出保护位时以它为准，不给也能靠数值判 */
        ovSet = (uint8_t)((vmax > ALM_CELL_OV_SET_MV) || ((b.protectFlags & BMS_PF_OV) != 0U));
        ovClr = (uint8_t)((vmax < ALM_CELL_OV_CLR_MV) && ((b.protectFlags & BMS_PF_OV) == 0U));
        uvSet = (uint8_t)((vmin < ALM_CELL_UV_SET_MV) || ((b.protectFlags & BMS_PF_UV) != 0U));
        uvClr = (uint8_t)((vmin > ALM_CELL_UV_CLR_MV) && ((b.protectFlags & BMS_PF_UV) == 0U));

        Alarm_EvalBit(&act, ALM_BMS_OV, ovSet, ovClr);
        Alarm_EvalBit(&act, ALM_BMS_UV, uvSet, uvClr);
        Alarm_EvalBit(&act, ALM_BMS_IMBALANCE,
                      (uint8_t)(dv > ALM_CELL_DV_SET_MV),
                      (uint8_t)(dv < ALM_CELL_DV_CLR_MV));

        if (tempCount > 0U)
        {
            Alarm_EvalBit(&act, ALM_BMS_OT,
                          (uint8_t)(tmax > ALM_TEMP_OT_SET_C10),
                          (uint8_t)(tmax < ALM_TEMP_OT_CLR_C10));
            Alarm_EvalBit(&act, ALM_BMS_UT,
                          (uint8_t)(tmin < ALM_TEMP_UT_SET_C10),
                          (uint8_t)(tmin > ALM_TEMP_UT_CLR_C10));
        }
        else
        {
            /* 温度通道全部无效（如 TS1 未接）：直接清过温/低温，避免陈旧告警残留 */
            Alarm_EvalBit(&act, ALM_BMS_OT, 0U, 1U);
            Alarm_EvalBit(&act, ALM_BMS_UT, 0U, 1U);
        }

        iabs = (b.currentMa >= 0) ? b.currentMa : -b.currentMa;
        Alarm_EvalBit(&act, ALM_BMS_OC,
                      (uint8_t)(iabs > ALM_CURR_OC_SET_MA),
                      (uint8_t)(iabs < ALM_CURR_OC_CLR_MA));
    }
    else
    {
        Alarm_EvalBit(&act, ALM_BMS_OV, 0U, 1U);
        Alarm_EvalBit(&act, ALM_BMS_UV, 0U, 1U);
        Alarm_EvalBit(&act, ALM_BMS_OC, 0U, 1U);
        Alarm_EvalBit(&act, ALM_BMS_OT, 0U, 1U);
        Alarm_EvalBit(&act, ALM_BMS_UT, 0U, 1U);
        Alarm_EvalBit(&act, ALM_BMS_IMBALANCE, 0U, 1U);
    }

    /* ---- 提交：只有集合变化才动 seq；新出现的报警清掉确认位 ---- */
    taskENTER_CRITICAL();
    prev = s_active;
    setBits = (uint16_t)(act & (uint16_t)~prev);
    clrBits = (uint16_t)(prev & (uint16_t)~act);
    if (act != prev)
    {
        s_seq++;
    }
    s_active = act;
    s_acked &= act;                 /* 已消失的报警不再保留确认位 */
    s_acked &= (uint16_t)~setBits;  /* 新报警必须重新确认 */
    taskEXIT_CRITICAL();

    if ((setBits != 0U) || (clrBits != 0U))
    {
        AlarmSnapshot_t snap;

        Alarm_GetSnapshot(&snap);
        UART_Printf("[ALM] +0x%04X -0x%04X active=0x%04X lv=%u\r\n",
                    (unsigned)setBits, (unsigned)clrBits,
                    (unsigned)snap.activeMask, (unsigned)snap.highestLevel);

        /* 事件落盘：先 SET 后 CLR，与串口行顺序一致；队列满只丢事件不阻塞报警 */
        if (setBits != 0U)
        {
            AlarmEvent_Push(ALM_EVT_SET, setBits, snap.activeMask,
                            snap.unackedMask, snap.highestLevel);
        }
        if (clrBits != 0U)
        {
            AlarmEvent_Push(ALM_EVT_CLR, clrBits, snap.activeMask,
                            snap.unackedMask, snap.highestLevel);
        }
    }
}

/**
  * 功    能：确认指定报警，只清未确认标志，不影响仍存在的报警
  * 参    数：mask  要确认的报警位
  * 返 回 值：无
  * 补    充：只有真的清掉了未确认位才打印/记事件，重复确认同一批报警不刷日志
  */
void Alarm_Ack(uint16_t mask)
{
    uint16_t newly;

    taskENTER_CRITICAL();
    newly = (uint16_t)(s_active & mask & (uint16_t)~s_acked);
    s_acked |= (uint16_t)(s_active & mask);
    taskEXIT_CRITICAL();

    if (newly != 0U)
    {
        AlarmSnapshot_t snap;

        Alarm_GetSnapshot(&snap);
        UART_Printf("[ALM] ACK 0x%04X active=0x%04X unack=0x%04X\r\n",
                    (unsigned)newly, (unsigned)snap.activeMask,
                    (unsigned)snap.unackedMask);
        AlarmEvent_Push(ALM_EVT_ACK, newly, snap.activeMask,
                        snap.unackedMask, snap.highestLevel);
    }
}

/**
  * 功    能：确认全部活动报警
  * 参    数：无
  * 返 回 值：无
  */
void Alarm_AckAll(void)
{
    Alarm_Ack(ALM_ALL);
}

/**
  * 功    能：取报警快照
  * 参    数：out  输出缓冲，不能为空
  * 返 回 值：无
  */
void Alarm_GetSnapshot(AlarmSnapshot_t *out)
{
    uint16_t act;

    taskENTER_CRITICAL();
    act = s_active;
    out->unackedMask = (uint16_t)(act & (uint16_t)~s_acked);
    out->seq = s_seq;
    taskEXIT_CRITICAL();

    out->activeMask = act;
    out->highestLevel = Alarm_LevelOfMask(act);
    out->interlockMask = Alarm_InterlockOfMask(act);
    out->primaryDtc = Alarm_PrimaryDtc(act);
}

/**
  * 功    能：报警码转短名
  * 参    数：code  单个报警码
  * 返 回 值：静态字符串，未识别的位返回 "ALM"
  * 补    充：用英文短名而不是中文，避免小字号字库缺字导致空白
  */
const char *Alarm_Name(uint16_t code)
{
    uint8_t i;

    for (i = 0U; i < ALARM_POLICY_N; i++)
    {
        if (s_policy[i].code == code)
        {
            return s_policy[i].name;
        }
    }
    return "ALM";
}

/**
  * 功    能：统计报警集合里的活动个数
  * 参    数：mask  报警集合
  * 返 回 值：活动报警位数
  */
uint8_t Alarm_Count(uint16_t mask)
{
    uint8_t n = 0U;

    while (mask != 0U)
    {
        n = (uint8_t)(n + (mask & 0x1U));
        mask >>= 1U;
    }
    return n;
}
