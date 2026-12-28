/* BmsSoc.c
 * SOC 估算实现（参考厂家 soc.c，清理了负数温度容量分段和 OCV 边界越界问题）。
 * 上下文：仅主循环 200ms 周期调用，纯计算无阻塞。
 * 注意：
 *   - OCV 表 100 点，下标 0 对应 100%，下标 99 对应 1%，电压递减；
 *   - 静置 20min 才重新用 OCV 校正；充电到过压阈值附近强制 100%，
 *     非充电放到欠压阈值附近强制 0%，防止长期不校准跑偏；
 *   - 安时积分每个 200ms 周期累加 |电流|（0.01A 单位），2.0Ah 对应 3600000 单位。
 */
#include "BmsSoc.h"

#include "BmsConfig.h"
#include "BmsData.h"

#define BMS_SOC_MAX                 1000U   /* 100.0% */
#define BMS_SOC_TICKS_PER_HOUR      18000U  /* 1h / 200ms = 18000 周期 */
#define BMS_SOC_STANDBY_OCV_TICKS   6000U   /* 20min * 60s * 5Hz = 6000 周期 */
#define BMS_SOC_START_SKIP_TICKS    5U      /* 上电先等 5 个周期让电压稳定 */
#define BMS_SOC_TEMP_RATE_MAX       1050U
#define BMS_SOC_TEMP_RATE_MIN       750U
#define BMS_SOC_OCV_TEMP_STEP       10      /* 温度变化 ≥1.0℃ 才重算容量 */

/*
 * 三元锂 OCV-SOC 表（单位 mV），下标 i 对应 SOC = (1000 - 10*i) × 0.1%
 * 即下标 0=100.0%，10=90.0%，...，90=10.0%，99=1.0%；与厂家 OCV_Table 一致。
 */
static const uint16_t s_ocvTable[100] =
{
    4194U, 4171U, 4155U, 4142U, 4132U, 4124U, 4117U, 4111U, 4106U, 4100U, /* 100%~91% */
    4095U, 4089U, 4082U, 4074U, 4066U, 4056U, 4047U, 4036U, 4027U, 4016U, /* 90%~81% */
    4005U, 3995U, 3984U, 3974U, 3964U, 3954U, 3945U, 3936U, 3926U, 3918U, /* 80%~71% */
    3909U, 3900U, 3892U, 3883U, 3869U, 3856U, 3846U, 3836U, 3826U, 3815U, /* 70%~61% */
    3805U, 3793U, 3782U, 3770U, 3758U, 3746U, 3734U, 3723U, 3712U, 3702U, /* 60%~51% */
    3692U, 3683U, 3675U, 3667U, 3660U, 3654U, 3648U, 3643U, 3638U, 3633U, /* 50%~41% */
    3628U, 3624U, 3619U, 3615U, 3611U, 3607U, 3603U, 3597U, 3591U, 3586U, /* 40%~31% */
    3582U, 3577U, 3573U, 3568U, 3563U, 3557U, 3552U, 3546U, 3540U, 3533U, /* 30%~21% */
    3526U, 3518U, 3510U, 3501U, 3492U, 3482U, 3473U, 3461U, 3449U, 3436U, /* 20%~11% */
    3423U, 3409U, 3397U, 3387U, 3380U, 3371U, 3363U, 3353U, 3340U, 3292U  /* 10%~1%  */
};

static uint32_t s_ratedCap = 0UL;       /* 额定容量，单位 0.01A*200ms */
static uint32_t s_realCap = 0UL;        /* 温度修正后容量 */
static uint32_t s_remCap = 0UL;         /* 剩余容量 */
static int16_t  s_tempLastC10 = 0;      /* 上次容量修正时的温度 0.1℃ */
static uint16_t s_standbyTicks = 0U;    /* 连续静置周期计数 */
static uint8_t  s_startSkipTicks = 0U;  /* 上电跳过计数 */
static uint8_t  s_ocvFirst = 1U;        /* 1=还没做过首次 OCV 校正 */
static uint8_t  s_ovpArmed = 1U;        /* 1=下次充到满压可置 100% */
static uint8_t  s_uvpArmed = 1U;        /* 1=下次放到欠压可置 0% */

/* 按千分比缩放 32 位容量，拆分除法避免 *1000 溢出 */
static uint32_t BmsSoc_ScalePermille(uint32_t value, uint16_t permille)
{
    return ((value / 1000UL) * (uint32_t)permille)
           + (((value % 1000UL) * (uint32_t)permille) / 1000UL);
}

/* 剩余容量 / 实际容量 -> SOC 0~1000 */
static uint16_t BmsSoc_CapToSoc(uint32_t remCap, uint32_t realCap)
{
    uint32_t soc;

    if (realCap == 0UL)
    {
        return 0U;
    }
    soc = (remCap / realCap) * 1000UL
          + (((remCap % realCap) * 1000UL) / realCap);
    if (soc > BMS_SOC_MAX)
    {
        soc = BMS_SOC_MAX;
    }
    return (uint16_t)soc;
}

/* 最低单体电压 -> SOC 0~1000（OCV 表分段线性插值） */
static uint16_t BmsSoc_OcvToSoc(uint16_t cellMv)
{
    uint8_t i;
    uint32_t soc;
    uint32_t span;
    uint32_t diff;

    if (cellMv >= s_ocvTable[0])
    {
        return BMS_SOC_MAX;
    }
    if (cellMv <= s_ocvTable[99])
    {
        return 10U;     /* 厂家下限 1.0% */
    }
    for (i = 0U; i < 99U; i++)
    {
        if (cellMv >= s_ocvTable[i + 1U])
        {
            span = (uint32_t)s_ocvTable[i] - (uint32_t)s_ocvTable[i + 1U];
            diff = (uint32_t)s_ocvTable[i] - (uint32_t)cellMv;
            soc = BMS_SOC_MAX - ((uint32_t)i * 10UL) - ((diff * 10UL) / span);
            if (soc > BMS_SOC_MAX)
            {
                soc = BMS_SOC_MAX;
            }
            return (uint16_t)soc;
        }
    }
    return 10U;
}

/* 温度档位：≥25℃=1，10~25℃=2，0~10℃=3，-10~0℃=4，-20~-10℃=5，更低=6 */
static uint8_t BmsSoc_TempRatio(int16_t tempC10)
{
    if (tempC10 >= 250)
    {
        return 1U;
    }
    if (tempC10 >= 100)
    {
        return 2U;
    }
    if (tempC10 >= 0)
    {
        return 3U;
    }
    if (tempC10 >= -100)
    {
        return 4U;
    }
    if (tempC10 >= -200)
    {
        return 5U;
    }
    return 6U;
}

/* 温度每变 ≥1℃，按最低温档位修正实际可用容量 */
static void BmsSoc_UpdateTempCap(void)
{
    int32_t delta;
    int32_t rate;
    uint8_t ratio;
    uint32_t newReal;

    delta = (int32_t)g_bmsData.tempMinC10 - (int32_t)s_tempLastC10;
    if ((delta < BMS_SOC_OCV_TEMP_STEP) && (delta > -BMS_SOC_OCV_TEMP_STEP))
    {
        return;
    }
    s_tempLastC10 = g_bmsData.tempMinC10;
    ratio = BmsSoc_TempRatio(g_bmsData.tempMinC10);
    rate = 1000L + ((int32_t)ratio * ((int32_t)g_bmsData.tempMinC10 - 250L)) / 10L;
    if (rate > (int32_t)BMS_SOC_TEMP_RATE_MAX)
    {
        rate = (int32_t)BMS_SOC_TEMP_RATE_MAX;
    }
    if (rate < (int32_t)BMS_SOC_TEMP_RATE_MIN)
    {
        rate = (int32_t)BMS_SOC_TEMP_RATE_MIN;
    }
    newReal = BmsSoc_ScalePermille(s_ratedCap, (uint16_t)rate);
    s_realCap = newReal;
    s_remCap = BmsSoc_ScalePermille(s_realCap, g_bmsData.socPermille);
}

/* OCV 校正：首次立即校正；之后仅在静置满 20min 时校正 */
static void BmsSoc_UpdateOcv(void)
{
    uint16_t soc;

    if (s_ocvFirst != 0U)
    {
        s_ocvFirst = 0U;
        soc = BmsSoc_OcvToSoc(g_bmsData.cellMinMv);
        g_bmsData.socPermille = soc;
        s_remCap = BmsSoc_ScalePermille(s_realCap, soc);
        return;
    }
    if (g_bmsData.sysMode != BMS_MODE_STANDBY)
    {
        s_standbyTicks = 0U;
        return;
    }
    if (++s_standbyTicks >= BMS_SOC_STANDBY_OCV_TICKS)
    {
        s_standbyTicks = 0U;
        soc = BmsSoc_OcvToSoc(g_bmsData.cellMinMv);
        g_bmsData.socPermille = soc;
        s_remCap = BmsSoc_ScalePermille(s_realCap, soc);
    }
}

/* 安时积分 + 充放两端强制满/空 */
static void BmsSoc_UpdateCoulomb(void)
{
    uint16_t ovMv;
    uint16_t uvMv;
    uint32_t curr;
    uint16_t soc;

    if ((g_bmsData.sysMode == BMS_MODE_CHARGE) && (s_uvpArmed == 0U))
    {
        s_uvpArmed = 1U;
    }
    if ((g_bmsData.sysMode != BMS_MODE_CHARGE) && (s_ovpArmed == 0U))
    {
        s_ovpArmed = 1U;
    }

    ovMv = g_bmsConfig.ovThreshMv;
    uvMv = g_bmsConfig.uvThreshMv;

    /* 充电中单体到过压阈值 -2mV：强制 100% */
    if ((g_bmsData.cellMaxMv >= (uint16_t)(ovMv - 2U))
        && (g_bmsData.sysMode == BMS_MODE_CHARGE)
        && (s_ovpArmed != 0U))
    {
        s_ovpArmed = 0U;
        s_remCap = s_realCap;
        g_bmsData.socPermille = BMS_SOC_MAX;
        return;
    }

    /* 非充电时单体到欠压阈值 +2mV：强制 0% */
    if ((g_bmsData.cellMinMv <= (uint16_t)(uvMv + 2U))
        && (g_bmsData.sysMode != BMS_MODE_CHARGE)
        && (s_uvpArmed != 0U))
    {
        s_uvpArmed = 0U;
        s_remCap = 0UL;
        g_bmsData.socPermille = 0U;
        return;
    }

    if (g_bmsData.currentCs < 0)
    {
        curr = (uint32_t)(-(int32_t)g_bmsData.currentCs);
    }
    else
    {
        curr = (uint32_t)g_bmsData.currentCs;
    }

    if (g_bmsData.sysMode == BMS_MODE_CHARGE)
    {
        if ((s_remCap + curr) <= s_realCap)
        {
            s_remCap += curr;
        }
        else
        {
            s_remCap = s_realCap;
        }
    }
    else if (g_bmsData.sysMode == BMS_MODE_DISCHARGE)
    {
        if (s_remCap >= curr)
        {
            s_remCap -= curr;
        }
        else
        {
            s_remCap = 0UL;
        }
    }
    else
    {
        /* 静置/休眠不积分 */
    }

    soc = BmsSoc_CapToSoc(s_remCap, s_realCap);
    g_bmsData.socPermille = soc;
}

/**
  * 功    能：初始化容量模型与状态
  * 参    数：无
  * 返 回 值：无
  * 补    充：额定容量 = capaRate * 并联数 * 18000（0.01A*200ms 单位）
  */
void BmsSoc_Init(void)
{
    s_ratedCap = (uint32_t)g_bmsConfig.capaRate
                 * (uint32_t)g_bmsConfig.cellParallel
                 * BMS_SOC_TICKS_PER_HOUR;
    s_realCap = s_ratedCap;
    s_remCap = s_ratedCap;
    s_tempLastC10 = 0;
    s_standbyTicks = 0U;
    s_startSkipTicks = BMS_SOC_START_SKIP_TICKS;
    s_ocvFirst = 1U;
    s_ovpArmed = 1U;
    s_uvpArmed = 1U;
    g_bmsData.socPermille = BMS_SOC_MAX;
}

/**
  * 功    能：每 200ms 更新 SOC
  * 参    数：无
  * 返 回 值：无
  * 补    充：上电前 5 个周期只等不更新，之后依次算温度容量/OCV/安时积分
  */
void BmsSoc_Task(void)
{
    if (g_bmsData.initReady == 0U)
    {
        return;
    }
    if (s_startSkipTicks > 0U)
    {
        s_startSkipTicks--;
        return;
    }
    if (s_realCap == 0UL)
    {
        return;
    }
    BmsSoc_UpdateTempCap();
    BmsSoc_UpdateOcv();
    BmsSoc_UpdateCoulomb();
}
