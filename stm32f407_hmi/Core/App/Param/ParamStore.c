/* ParamStore.c
 * 系统参数双备份存储：24C02 EEPROM 内两份 32B 记录，CRC32 校验，掉电安全更新。
 * 调用方：SensorTask 启动调 ParamStore_Init；CommandTask 调 Set/DebugCorrupt；
 *         ModbusTask/CommandTask 只读 Get 系列。Set 仅 CommandTask 单写者。
 * 上下文：任务上下文调用，经 bsp_24C02 的 I2C 互斥锁串行化；ISR 不可调用。
 *
 * ── EEPROM 地址分配（256B，页 8B）──
 *   0x00~0x1F  参数副本 A（32B，4 页）
 *   0x20~0x3F  参数副本 B（32B，4 页）
 *   0x40~0xDF  预留
 *   0xE8~0xEF  OTA2 启动标志（bsp_bootflag）
 *   0xF0~0xF7  串口 IAP 进度页（BootLoader bsp_ee）
 *   0xF8~0xFF  24C02 上电自检页（bsp_24C02）
 *   E8/F0/F8 三个物理页是 BootLoader 与 App 两端的既定契约，不能挪。
 *
 * ── 单条记录（32B，小端）──
 *   偏移 长度 字段     说明
 *   0    4    magic    0x4D524150（字节序 'P','A','R','M'）
 *   4    2    fmt      格式版本 1
 *   6    2    len      参数正文长度，必须等于 PARAM_BLOB_SIZE(16)
 *   8    4    seq      保存序号，每保存一次 +1，越大越新
 *   12   16   payload  SysParam_t 正文（mbAddr / flags / reserved）
 *   28   4    crc32    对偏移 0~27 共 28 字节的 CRC-32/ISO-HDLC
 *                      （反射多项式 0xEDB88320，初值与结果异或 0xFFFFFFFF）
 *
 * ── 更新顺序（为什么能扛"写一半掉电"）──
 *   1) 先把新记录写到【非当前副本】（seq+1）并回读校验；
 *      此时若掉电：另一份仍是完整旧值，下次启动退回旧值，不丢数据。
 *   2) 再把同一份新记录写到【原当前副本】并回读校验；
 *      此时若掉电：第 1 步那份已是完整新值且 seq 更高，下次启动采用新值并修复另一份。
 *   3) 两步都成功：两份同 seq 同为最新值；之后任意单份位翻转/坏字节，
 *      启动校验另一份有效即可恢复原值，并把坏的那份重写修好。
 *   铁律：绝不先擦/写唯一的好副本 —— 双备份与双槽 OTA 的第一原则。
 *
 * ── 上电自检（ParamStore_Init）──
 *   读两份 → 校验 magic/fmt/len/CRC/字段范围 → 取有效且 seq 较新者生效；
 *   无效或落后的一份用好的那份原样重写修复；两份都无效则回默认值并写入两份。
 *   正常启动（两份都有效且同 seq）零写操作，不白白磨损 EEPROM。
 */
#include "ParamStore.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "bsp_24C02.h"
#include "usart.h"

#define PARAM_SLOT_A_ADDR    0x00U
#define PARAM_SLOT_SIZE      32U
#define PARAM_SLOT_B_ADDR    (PARAM_SLOT_A_ADDR + PARAM_SLOT_SIZE)
#define PARAM_REC_HDR_LEN    12U
#define PARAM_REC_CRC_OFF    (PARAM_REC_HDR_LEN + PARAM_BLOB_SIZE)
#define PARAM_REC_LEN        (PARAM_REC_CRC_OFF + 4U)
#define PARAM_MAGIC          0x4D524150UL
#define PARAM_FMT            1U
#define PARAM_SEQ_INIT       1UL

/* 单份副本的校验结论（日志里直接显示原因，便于区分空白/坏 magic/坏 CRC） */
typedef enum
{
    PARAM_SLOT_OK = 0,
    PARAM_SLOT_BLANK,
    PARAM_SLOT_BAD_MAGIC,
    PARAM_SLOT_BAD_FMT,
    PARAM_SLOT_BAD_CRC,
    PARAM_SLOT_BAD_FIELD,
    PARAM_SLOT_IO
} ParamSlotState_t;

static SysParam_t s_param = { PARAM_MB_ADDR_DEF, 0U, { 0U } };
static uint32_t    s_seq = 0UL;
static uint8_t     s_active = 0U;

/**
  * 功    能：16 位小端写入
  * 参    数：p  目标地址；v  数值
  * 返 回 值：无
  */
static void Param_PutU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

/**
  * 功    能：32 位小端写入
  * 参    数：p  目标地址；v  数值
  * 返 回 值：无
  */
static void Param_PutU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFUL);
    p[1] = (uint8_t)((v >> 8U) & 0xFFUL);
    p[2] = (uint8_t)((v >> 16U) & 0xFFUL);
    p[3] = (uint8_t)((v >> 24U) & 0xFFUL);
}

/**
  * 功    能：16 位小端读取
  * 参    数：p  源地址
  * 返 回 值：数值
  */
static uint16_t Param_GetU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8U));
}

/**
  * 功    能：32 位小端读取
  * 参    数：p  源地址
  * 返 回 值：数值
  */
static uint32_t Param_GetU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U);
}

/**
  * 功    能：CRC-32/ISO-HDLC：反射多项式 0xEDB88320，初值/结果异或 0xFFFFFFFF
  * 参    数：data  数据首地址；len  字节数
  * 返 回 值：32 位 CRC（"123456789" 的校验值是 0xCBF43926）
  * 补    充：按位算，参数记录只有 28 字节，几十微秒；不查表省 Flash
  */
static uint32_t Param_Crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i;
    uint8_t  j;

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint32_t)data[i];
        for (j = 0U; j < 8U; j++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1U;
            }
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

/**
  * 功    能：副本编号转 EEPROM 起始地址
  * 参    数：slot  0=A 1=B
  * 返 回 值：0x00 或 0x20
  */
static uint8_t Param_SlotAddr(uint8_t slot)
{
    if (slot != 0U)
    {
        return (uint8_t)PARAM_SLOT_B_ADDR;
    }
    return (uint8_t)PARAM_SLOT_A_ADDR;
}

/**
  * 功    能：副本编号转单字符名（日志/命令输出用）
  * 参    数：slot  0=A 1=B
  * 返 回 值：'A' / 'B'
  */
static char Param_SlotChar(uint8_t slot)
{
    if (slot != 0U)
    {
        return 'B';
    }
    return 'A';
}

/**
  * 功    能：副本校验结论转短名
  * 参    数：st  校验结论
  * 返 回 值：静态字符串
  */
static const char *Param_StateName(ParamSlotState_t st)
{
    switch (st)
    {
        case PARAM_SLOT_OK:
            return "ok";
        case PARAM_SLOT_BLANK:
            return "blank";
        case PARAM_SLOT_BAD_MAGIC:
            return "bad-magic";
        case PARAM_SLOT_BAD_FMT:
            return "bad-fmt";
        case PARAM_SLOT_BAD_CRC:
            return "bad-crc";
        case PARAM_SLOT_BAD_FIELD:
            return "bad-field";
        case PARAM_SLOT_IO:
            return "io-err";
        default:
            return "?";
    }
}

/**
  * 功    能：两份都无效时给日志一个合称：都是空白算 blank，其余算 bad
  * 参    数：a  A 副本结论；b  B 副本结论
  * 返 回 值："blank" / "bad"
  */
static const char *Param_BothName(ParamSlotState_t a, ParamSlotState_t b)
{
    if ((a == PARAM_SLOT_BLANK) && (b == PARAM_SLOT_BLANK))
    {
        return "blank";
    }
    return "bad";
}

/**
  * 功    能：把参数正文按固定布局拷进 payload 区
  * 参    数：blob  16B 正文起点；out  解码结果
  * 返 回 值：无
  */
static void Param_Decode(const uint8_t *blob, SysParam_t *out)
{
    uint8_t i;

    out->mbAddr = blob[0];
    out->flags  = blob[1];
    for (i = 0U; i < (uint8_t)sizeof(out->reserved); i++)
    {
        out->reserved[i] = blob[2U + i];
    }
}

/**
  * 功    能：按记录格式组包并计算 CRC32
  * 参    数：raw  输出 32B 缓冲；p  参数正文；seq  记录序号
  * 返 回 值：无
  */
static void Param_BuildRecord(uint8_t *raw, const SysParam_t *p, uint32_t seq)
{
    uint32_t crc;

    memset(raw, 0, PARAM_REC_LEN);
    Param_PutU32(&raw[0], PARAM_MAGIC);
    Param_PutU16(&raw[4], (uint16_t)PARAM_FMT);
    Param_PutU16(&raw[6], (uint16_t)PARAM_BLOB_SIZE);
    Param_PutU32(&raw[8], seq);
    raw[PARAM_REC_HDR_LEN]      = p->mbAddr;
    raw[PARAM_REC_HDR_LEN + 1U] = p->flags;
    memcpy(&raw[PARAM_REC_HDR_LEN + 2U], p->reserved, sizeof(p->reserved));
    crc = Param_Crc32(raw, PARAM_REC_CRC_OFF);
    Param_PutU32(&raw[PARAM_REC_CRC_OFF], crc);
}

/**
  * 功    能：校验并解析一条 32B 记录
  * 参    数：raw  原始字节；out  解析出的参数（可为 NULL）；seq  解析出的序号（可为 NULL）
  * 返 回 值：PARAM_SLOT_OK 或具体失败原因
  * 补    充：顺序是 magic → 格式 → CRC → 字段范围；CRC 在字段检查之前，
  *            保证字段值来自没被写坏的记录；magic 对但 CRC 错要能当场认出来
  */
static ParamSlotState_t Param_ParseRecord(const uint8_t *raw, SysParam_t *out, uint32_t *seq)
{
    uint32_t crcCalc;
    uint32_t crcRecv;
    SysParam_t p;
    uint8_t  i;
    uint8_t  blank = 1U;

    for (i = 0U; i < PARAM_REC_LEN; i++)
    {
        if (raw[i] != 0xFFU)
        {
            blank = 0U;
            break;
        }
    }
    if (blank != 0U)
    {
        return PARAM_SLOT_BLANK;
    }
    if (Param_GetU32(&raw[0]) != PARAM_MAGIC)
    {
        return PARAM_SLOT_BAD_MAGIC;
    }
    if ((Param_GetU16(&raw[4]) != (uint16_t)PARAM_FMT) ||
        (Param_GetU16(&raw[6]) != (uint16_t)PARAM_BLOB_SIZE))
    {
        return PARAM_SLOT_BAD_FMT;
    }
    crcRecv = Param_GetU32(&raw[PARAM_REC_CRC_OFF]);
    crcCalc = Param_Crc32(raw, PARAM_REC_CRC_OFF);
    if (crcRecv != crcCalc)
    {
        return PARAM_SLOT_BAD_CRC;
    }
    Param_Decode(&raw[PARAM_REC_HDR_LEN], &p);
    if ((p.mbAddr < PARAM_MB_ADDR_MIN) || (p.mbAddr > PARAM_MB_ADDR_MAX) ||
        (p.flags != 0U))
    {
        return PARAM_SLOT_BAD_FIELD;
    }
    if (out != NULL)
    {
        *out = p;
    }
    if (seq != NULL)
    {
        *seq = Param_GetU32(&raw[8]);
    }
    return PARAM_SLOT_OK;
}

/**
  * 功    能：读一个副本并校验
  * 参    数：slot  0=A 1=B；raw  输出原始字节；out  解析结果；seq  解析序号
  * 返 回 值：PARAM_SLOT_OK 或失败原因（含 PARAM_SLOT_IO 读总线失败）
  */
static ParamSlotState_t Param_ReadSlot(uint8_t slot, uint8_t *raw,
                                       SysParam_t *out, uint32_t *seq)
{
    if (AT24C02_ReadBytes(Param_SlotAddr(slot), raw, PARAM_REC_LEN) != 0U)
    {
        return PARAM_SLOT_IO;
    }
    return Param_ParseRecord(raw, out, seq);
}

/**
  * 功    能：写一个副本并回读逐字节比对（直接复用驱动层的带校验写）
  * 参    数：slot  0=A 1=B；raw  待写 32B 记录
  * 返 回 值：0 = 写入且回读一致；1 = 写失败/读失败/回读不一致
  * 补    充：32B = 4 页 ×8B，每页等 ACK 周期约 5ms，总耗时约 20ms
  */
static uint8_t Param_WriteVerify(uint8_t slot, const uint8_t *raw)
{
    if (AT24C02_WriteBytesVerify(Param_SlotAddr(slot), raw, PARAM_REC_LEN) != 0U)
    {
        return 1U;
    }
    return 0U;
}

void ParamStore_Init(void)
{
    uint8_t  rawA[PARAM_REC_LEN];
    uint8_t  rawB[PARAM_REC_LEN];
    uint8_t  rawNew[PARAM_REC_LEN];
    SysParam_t pA;
    SysParam_t pB;
    SysParam_t def;
    SysParam_t picked;
    uint32_t seqA = 0UL;
    uint32_t seqB = 0UL;
    uint32_t seq;
    ParamSlotState_t stA;
    ParamSlotState_t stB;
    ParamSlotState_t otherSt;
    uint32_t otherSeq;
    uint8_t  okA;
    uint8_t  okB;
    uint8_t  chosen;
    uint8_t  other;
    uint8_t  needRepair;
    uint8_t  repairOk;
    uint8_t  wrA;
    uint8_t  wrB;
    const uint8_t *goodRaw;

    memset(&pA, 0, sizeof(pA));
    memset(&pB, 0, sizeof(pB));
    stA = Param_ReadSlot(0U, rawA, &pA, &seqA);
    stB = Param_ReadSlot(1U, rawB, &pB, &seqB);
    okA = (stA == PARAM_SLOT_OK) ? 1U : 0U;
    okB = (stB == PARAM_SLOT_OK) ? 1U : 0U;

    if ((okA == 0U) && (okB == 0U) && ((stA == PARAM_SLOT_IO) || (stB == PARAM_SLOT_IO)))
    {
        /* EEPROM 读失败：分不清"没写过"还是"总线坏"，只留 RAM 默认值，不盲目写 */
        memset(&def, 0, sizeof(def));
        def.mbAddr = PARAM_MB_ADDR_DEF;
        taskENTER_CRITICAL();
        s_param = def;
        s_seq = 0UL;
        s_active = 0U;
        taskEXIT_CRITICAL();
        UART_Printf("[PARAM] boot: read fail (A=%s B=%s), RAM defaults addr=%u\r\n",
                    Param_StateName(stA), Param_StateName(stB), (unsigned)def.mbAddr);
        return;
    }

    if ((okA != 0U) || (okB != 0U))
    {
        /* 至少一份有效：序号用有符号差比较，32 位回绕也不会选错新旧 */
        if ((okA != 0U) && (okB != 0U))
        {
            chosen = ((int32_t)(seqA - seqB) >= 0) ? 0U : 1U;
        }
        else
        {
            chosen = (okA != 0U) ? 0U : 1U;
        }

        if (chosen == 0U)
        {
            picked = pA;
            seq = seqA;
            other = 1U;
            otherSt = stB;
            otherSeq = seqB;
            goodRaw = rawA;
        }
        else
        {
            picked = pB;
            seq = seqB;
            other = 0U;
            otherSt = stA;
            otherSeq = seqA;
            goodRaw = rawB;
        }

        taskENTER_CRITICAL();
        s_param = picked;
        s_seq = seq;
        s_active = chosen;
        taskEXIT_CRITICAL();

        needRepair = ((otherSt != PARAM_SLOT_OK) || (otherSeq != seq)) ? 1U : 0U;
        if (needRepair != 0U)
        {
            /* 另一份无效或序号落后：用有效副本原样重写过去，恢复双份冗余 */
            repairOk = (Param_WriteVerify(other, goodRaw) == 0U) ? 1U : 0U;
            UART_Printf("[PARAM] boot: A %s seq=%lu, B %s seq=%lu -> active=%c addr=%u, "
                        "repair %c %s\r\n",
                        Param_StateName(stA), (unsigned long)seqA,
                        Param_StateName(stB), (unsigned long)seqB,
                        Param_SlotChar(chosen), (unsigned)picked.mbAddr,
                        Param_SlotChar(other), (repairOk != 0U) ? "ok" : "FAIL");
        }
        else
        {
            UART_Printf("[PARAM] boot: A ok seq=%lu, B ok seq=%lu -> active=%c addr=%u\r\n",
                        (unsigned long)seqA, (unsigned long)seqB,
                        Param_SlotChar(chosen), (unsigned)picked.mbAddr);
        }
        return;
    }

    /* 两份都无效（首次空白或都损坏）：回默认值并写入两份 */
    memset(&def, 0, sizeof(def));
    def.mbAddr = PARAM_MB_ADDR_DEF;
    Param_BuildRecord(rawNew, &def, PARAM_SEQ_INIT);
    wrA = Param_WriteVerify(0U, rawNew);
    wrB = 1U;
    if (wrA == 0U)
    {
        wrB = Param_WriteVerify(1U, rawNew);
    }

    taskENTER_CRITICAL();
    s_param = def;
    s_active = 0U;
    s_seq = (wrA == 0U) ? PARAM_SEQ_INIT : 0UL;
    taskEXIT_CRITICAL();

    if ((wrA == 0U) && (wrB == 0U))
    {
        UART_Printf("[PARAM] boot: both %s (A:%s B:%s rawA=%02X%02X%02X%02X rawB=%02X%02X%02X%02X) "
                    "-> defaults addr=%u, save ok (seq=%lu)\r\n",
                    Param_BothName(stA, stB), Param_StateName(stA), Param_StateName(stB),
                    rawA[0], rawA[1], rawA[2], rawA[3], rawB[0], rawB[1], rawB[2], rawB[3],
                    (unsigned)def.mbAddr, (unsigned long)PARAM_SEQ_INIT);
    }
    else if (wrA == 0U)
    {
        UART_Printf("[PARAM] boot: both %s -> defaults addr=%u, save partial (B FAIL)\r\n",
                    Param_BothName(stA, stB), (unsigned)def.mbAddr);
    }
    else
    {
        UART_Printf("[PARAM] boot: both %s -> defaults addr=%u, save FAIL\r\n",
                    Param_BothName(stA, stB), (unsigned)def.mbAddr);
    }
}

void ParamStore_Get(SysParam_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = s_param;
    taskEXIT_CRITICAL();
}

uint8_t ParamStore_GetModbusAddr(void)
{
    uint8_t addr;

    taskENTER_CRITICAL();
    addr = s_param.mbAddr;
    taskEXIT_CRITICAL();
    return addr;
}

uint8_t ParamStore_Set(const SysParam_t *in)
{
    SysParam_t p;
    uint8_t  raw[PARAM_REC_LEN];
    uint8_t  oldSlot;
    uint8_t  target;
    uint32_t newSeq;

    if (in == NULL)
    {
        return 0U;
    }
    if ((in->mbAddr < PARAM_MB_ADDR_MIN) || (in->mbAddr > PARAM_MB_ADDR_MAX))
    {
        UART_Printf("[PARAM] set fail: addr out of range (1-247)\r\n");
        return 0U;
    }

    /* 规范化：flags/保留字节一律写 0，不让调用方的栈垃圾进记录 */
    memset(&p, 0, sizeof(p));
    p.mbAddr = in->mbAddr;

    newSeq = s_seq + 1UL;
    if (newSeq == 0UL)
    {
        newSeq = 1UL;               /* 0 留给"无记录"，回绕时跳过 */
    }
    Param_BuildRecord(raw, &p, newSeq);

    oldSlot = s_active;
    target = (uint8_t)(oldSlot ^ 1U);

    /* 第 1 步：先写非活动副本。这一步失败/掉电，原活动副本仍是完整旧值 */
    if (Param_WriteVerify(target, raw) != 0U)
    {
        UART_Printf("[PARAM] set fail: write %c fail\r\n", Param_SlotChar(target));
        return 0U;
    }

    /* 第 2 步：新值已安全落在 target 槽，再镜像回原活动槽 */
    if (Param_WriteVerify(oldSlot, raw) != 0U)
    {
        taskENTER_CRITICAL();
        s_param = p;
        s_seq = newSeq;
        s_active = target;
        taskEXIT_CRITICAL();
        UART_Printf("[PARAM] set: %c ok, mirror %c FAIL (single copy, next boot repairs)\r\n",
                    Param_SlotChar(target), Param_SlotChar(oldSlot));
        return 1U;
    }

    taskENTER_CRITICAL();
    s_param = p;
    s_seq = newSeq;
    s_active = target;
    taskEXIT_CRITICAL();

    UART_Printf("[PARAM] set ok: addr=%u seq=%lu copies=A+B\r\n",
                (unsigned)p.mbAddr, (unsigned long)newSeq);
    return 1U;
}

uint8_t ParamStore_SetModbusAddr(uint8_t addr)
{
    SysParam_t p;

    ParamStore_Get(&p);
    p.mbAddr = addr;
    return ParamStore_Set(&p);
}

void ParamStore_GetInfo(ParamStoreInfo_t *out)
{
    uint8_t  raw[PARAM_REC_LEN];
    SysParam_t tmp;
    uint32_t seqA = 0UL;
    uint32_t seqB = 0UL;
    ParamSlotState_t stA;
    ParamSlotState_t stB;

    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    memset(&tmp, 0, sizeof(tmp));

    /* 现场重读两份副本：param show / 用例可立即看到 fault 注入后的状态 */
    stA = Param_ReadSlot(0U, raw, &tmp, &seqA);
    stB = Param_ReadSlot(1U, raw, &tmp, &seqB);
    out->validA = (stA == PARAM_SLOT_OK) ? 1U : 0U;
    out->validB = (stB == PARAM_SLOT_OK) ? 1U : 0U;
    out->seqA = (out->validA != 0U) ? seqA : 0UL;
    out->seqB = (out->validB != 0U) ? seqB : 0UL;

    taskENTER_CRITICAL();
    out->active = s_active;
    out->mbAddr = s_param.mbAddr;
    out->seq = s_seq;
    taskEXIT_CRITICAL();
}

uint8_t ParamStore_DebugCorrupt(uint8_t slot)
{
    uint8_t raw[PARAM_REC_LEN];

    if (slot > 1U)
    {
        return 1U;
    }
    if (AT24C02_ReadBytes(Param_SlotAddr(slot), raw, PARAM_REC_LEN) != 0U)
    {
        return 1U;
    }
    /* 保留 magic/fmt/len 只翻正文 1 位：模拟写到一半/位翻转，
     * 让 CRC 成为唯一能抓到它的校验（只查 magic 会漏） */
    raw[PARAM_REC_HDR_LEN] ^= 0x01U;
    if (Param_WriteVerify(slot, raw) != 0U)
    {
        return 1U;
    }
    return 0U;
}
