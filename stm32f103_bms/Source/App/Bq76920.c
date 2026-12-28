/* Bq76920.c
 * BQ76920 驱动实现：软件 I2C + 每字节 CRC8（poly 0x07）。
 * 厂家协议要点（已在板子上验证）：写块首字节 CRC 覆盖 地址+寄存器+数据，
 * 后续每个数据字节的 CRC 只覆盖该字节本身；读块首字节 CRC 覆盖 读地址+数据，
 * 后续每字节 CRC 只覆盖该数据字节。
 * 上下文：仅主循环调用，阻塞式 I2C；传入 main 的配置后不再访问硬件之外的数据。
 * 注意：读写失败路径都会发 STOP 释放总线；读块 CRC 出错仍把整块读完再停，
 *       避免从机还在输出数据时主机发 STOP 把 SDA 卡死。
 */
#include "Bq76920.h"

#include <string.h>

#include "bsp_delay.h"
#include "bsp_gpio.h"
#include "bsp_i2c.h"

/* 阈值换算常量（与厂家 bq769xx.h 一致） */
#define BQ_OV_THRESH_BASE       0x2008UL
#define BQ_UV_THRESH_BASE       0x1000UL
#define BQ_OV_THRESH_MIN_MV     3150U
#define BQ_OV_THRESH_MAX_MV     4700U
#define BQ_UV_THRESH_MIN_MV     1580U
#define BQ_UV_THRESH_MAX_MV     3100U
#define BQ_GAIN_FALLBACK_UV     365U
#define BQ_CFG_WRITE_RETRY      5U

/* 寄存器缓存：下标与地址 0x00~0x0B 一一对应 */
static uint8_t  s_regBlock[BQ76920_CFG_BLOCK_LEN];
static uint16_t s_gainUv = BQ_GAIN_FALLBACK_UV;
static int8_t   s_offset = 0;

/* 单字节 CRC8 迭代（poly 0x07，MSB 先出），供块读写逐字节累计 */
static uint8_t Bq_Crc8Byte(uint8_t crc, uint8_t byte)
{
    uint8_t bit;

    crc ^= byte;
    for (bit = 0U; bit < 8U; bit++)
    {
        if ((crc & 0x80U) != 0U)
        {
            crc = (uint8_t)((crc << 1) ^ 0x07U);
        }
        else
        {
            crc = (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/**
  * 功    能：向 BQ 连续写寄存器块（每字节带 CRC8）
  * 参    数：regAddr  起始寄存器；data  待写数据；len  字节数，1~255
  * 返 回 值：0=全部 ACK；1=任一字节 NACK 或参数非法
  * 补    充：首字节 CRC 覆盖 写地址+寄存器+data[0]，后续 CRC 只覆盖单字节
  */
static uint8_t Bq_WriteBlock(uint8_t regAddr, const uint8_t *data, uint8_t len)
{
    uint8_t i;
    uint8_t crc;
    uint8_t addrW;

    if ((data == NULL) || (len == 0U))
    {
        return 1U;
    }

    addrW = (uint8_t)(BQ76920_I2C_ADDR << 1);
    I2CBus_Start();
    if (I2CBus_WriteByte(addrW) != 0U)
    {
        goto fail;
    }
    if (I2CBus_WriteByte(regAddr) != 0U)
    {
        goto fail;
    }

    crc = Bq_Crc8Byte(0U, addrW);
    crc = Bq_Crc8Byte(crc, regAddr);
    crc = Bq_Crc8Byte(crc, data[0]);
    if (I2CBus_WriteByte(data[0]) != 0U)
    {
        goto fail;
    }
    if (I2CBus_WriteByte(crc) != 0U)
    {
        goto fail;
    }

    for (i = 1U; i < len; i++)
    {
        crc = Bq_Crc8Byte(0U, data[i]);
        if (I2CBus_WriteByte(data[i]) != 0U)
        {
            goto fail;
        }
        if (I2CBus_WriteByte(crc) != 0U)
        {
            goto fail;
        }
    }

    I2CBus_Stop();
    return 0U;

fail:
    I2CBus_Stop();
    return 1U;
}

/**
  * 功    能：从 BQ 连续读寄存器块并逐字节校验 CRC8
  * 参    数：regAddr  起始寄存器；buf  输出缓冲；len  字节数，1~255
  * 返 回 值：0=读取且 CRC 全部正确；1=参数非法/I2C 异常/CRC 错
  * 补    充：即使中途发现 CRC 错也把剩余字节收完再 STOP，防止从机卡住 SDA
  */
static uint8_t Bq_ReadBlock(uint8_t regAddr, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    uint8_t addrW;
    uint8_t addrR;
    uint8_t dataByte;
    uint8_t crcByte;
    uint8_t calc;
    uint8_t crcOk = 1U;
    uint8_t last;

    if ((buf == NULL) || (len == 0U))
    {
        return 1U;
    }

    addrW = (uint8_t)(BQ76920_I2C_ADDR << 1);
    addrR = (uint8_t)(addrW | 0x01U);
    last = (uint8_t)(len - 1U);

    I2CBus_Start();
    if (I2CBus_WriteByte(addrW) != 0U)
    {
        goto fail;
    }
    if (I2CBus_WriteByte(regAddr) != 0U)
    {
        goto fail;
    }
    I2CBus_Start();
    if (I2CBus_WriteByte(addrR) != 0U)
    {
        goto fail;
    }

    for (i = 0U; i < len; i++)
    {
        /* 数据字节后回 ACK，CRC 字节后除最后一个外也回 ACK */
        dataByte = I2CBus_ReadByte(1U);
        crcByte = I2CBus_ReadByte((i == last) ? 0U : 1U);

        if (i == 0U)
        {
            calc = Bq_Crc8Byte(0U, addrR);
            calc = Bq_Crc8Byte(calc, dataByte);
        }
        else
        {
            calc = Bq_Crc8Byte(0U, dataByte);
        }
        if (calc != crcByte)
        {
            crcOk = 0U;
        }
        buf[i] = dataByte;
    }

    I2CBus_Stop();
    return (crcOk != 0U) ? 0U : 1U;

fail:
    I2CBus_Stop();
    return 1U;
}

/* 读单寄存器：读块 len=1 的特例 */
static uint8_t Bq_ReadReg(uint8_t regAddr, uint8_t *value)
{
    return Bq_ReadBlock(regAddr, value, 1U);
}

/**
  * 功    能：拉高 PB3 1s 再释放，唤醒 SHIP 中的 BQ76920
  * 参    数：无
  * 返 回 值：无
  * 补    充：阻塞 1s，需在 Delay_Init 之后调用
  */
void Bq76920_Wake(void)
{
    Gpio_SetWake(1U);
    Delay_Ms(1000U);
    Gpio_SetWake(0U);
}

/**
  * 功    能：读增益/偏置并写 8 字节保护配置，回读一致才算成功
  * 参    数：cfg  运行配置
  * 返 回 值：0=成功；1=失败
  * 补    充：失败会把缓存清零，供 FUN=03 看出异常；成功后清 OVRD_ALERT
  *           （清除失败不阻止初始化成功，状态任务开 MOS 前会重试）
  */
uint8_t Bq76920_Init(const BmsConfig_t *cfg)
{
    uint8_t gain1 = 0U;
    uint8_t gain2 = 0U;
    uint8_t offsetByte = 0U;
    uint8_t regs[8];
    uint8_t readback[8];
    uint8_t attempt;
    uint8_t match;
    uint8_t i;
    uint16_t gainUv;
    uint16_t ovMv;
    uint16_t uvMv;
    uint32_t ovRaw;
    uint32_t uvRaw;
    int32_t offsetValue;

    if (cfg == NULL)
    {
        return 1U;
    }

    /* 1. 读 ADC 增益与偏置，决定 OVTrip/UVTrip 换算 */
    if (Bq_ReadReg(BQ76920_REG_ADCGAIN1, &gain1) != 0U)
    {
        goto fail;
    }
    if (Bq_ReadReg(BQ76920_REG_ADCGAIN2, &gain2) != 0U)
    {
        goto fail;
    }
    if (Bq_ReadReg(BQ76920_REG_ADCOFFSET, &offsetByte) != 0U)
    {
        goto fail;
    }
    gainUv = (uint16_t)(BQ_GAIN_FALLBACK_UV
             + (((uint16_t)(gain1 & 0x0CU)) << 1)
             + (((uint16_t)(gain2 & 0xE0U)) >> 5));

    /* 2. 按厂家寄存器位定义组装 0x04~0x0B 八字节 */
    regs[0] = (uint8_t)(BQ76920_CTRL1_TEMP_SEL | BQ76920_CTRL1_ADC_EN);
    regs[1] = BQ76920_CTRL2_CC_EN;
    regs[2] = (uint8_t)(BQ76920_PROT1_RSNS
              | ((uint8_t)(cfg->scdDelay & 0x03U) << 3)
              | (uint8_t)(cfg->scdThresh & 0x07U));
    regs[3] = (uint8_t)(((uint8_t)(cfg->ocdDelay & 0x07U) << 4)
              | (uint8_t)(cfg->ocdThresh & 0x0FU));
    regs[4] = (uint8_t)(((uint8_t)(cfg->ovDelay & 0x03U) << 4)
              | ((uint8_t)(cfg->uvDelay & 0x03U) << 6));

    ovMv = BmsConfig_ClampU16(cfg->ovThreshMv, BQ_OV_THRESH_MIN_MV, BQ_OV_THRESH_MAX_MV);
    uvMv = BmsConfig_ClampU16(cfg->uvThreshMv, BQ_UV_THRESH_MIN_MV, BQ_UV_THRESH_MAX_MV);
    offsetValue = (int32_t)((int8_t)offsetByte);

    /* 原始值 = (阈值mV - 有符号偏移) * 1000 / 增益µV */
    ovRaw = ((uint32_t)((int32_t)ovMv - offsetValue) * 1000UL) / gainUv;
    uvRaw = ((uint32_t)((int32_t)uvMv - offsetValue) * 1000UL) / gainUv;
    if (ovRaw <= BQ_OV_THRESH_BASE)
    {
        regs[5] = 0U;
    }
    else
    {
        ovRaw = (ovRaw - BQ_OV_THRESH_BASE) >> 4;
        regs[5] = (uint8_t)((ovRaw > 255UL) ? 255UL : ovRaw);
    }
    if (uvRaw <= BQ_UV_THRESH_BASE)
    {
        regs[6] = 0U;
    }
    else
    {
        uvRaw = (uvRaw - BQ_UV_THRESH_BASE) >> 4;
        regs[6] = (uint8_t)((uvRaw > 255UL) ? 255UL : uvRaw);
    }
    regs[7] = BQ76920_CC_CFG_VALUE;

    /* 3. 写配置并回读校验，最多 5 次（上电时序抖动时靠重试跨过去） */
    match = 0U;
    for (attempt = 0U; attempt < BQ_CFG_WRITE_RETRY; attempt++)
    {
        if (Bq_WriteBlock(BQ76920_REG_SYS_CTRL1, regs, 8U) != 0U)
        {
            match = 0U;
            continue;
        }
        if (Bq_ReadBlock(BQ76920_REG_SYS_CTRL1, readback, 8U) != 0U)
        {
            match = 0U;
            continue;
        }
        match = 1U;
        for (i = 0U; i < 8U; i++)
        {
            if (readback[i] != regs[i])
            {
                match = 0U;
                break;
            }
        }
        if (match != 0U)
        {
            break;
        }
    }
    if (match == 0U)
    {
        goto fail;
    }

    /* 4. 配置成功：写缓存、记增益/偏移 */
    for (i = 0U; i < 8U; i++)
    {
        s_regBlock[BQ_IDX_SYS_CTRL1 + i] = readback[i];
    }
    s_gainUv = gainUv;
    s_offset = (int8_t)offsetByte;

    /* 清 OVRD_ALERT 锁存位（失败不判初始化失败，状态任务会再次清除） */
    (void)Bq76920_ClearStatus(BQ76920_STAT_OVRD_ALERT);
    return 0U;

fail:
    memset(s_regBlock, 0, sizeof(s_regBlock));
    return 1U;
}

/**
  * 功    能：读 12 字节状态/配置块到缓存
  * 参    数：无
  * 返 回 值：0=成功；1=失败（缓存不变）
  * 补    充：读到配置区实际值会覆盖 Init 写入的缓存，属预期行为
  */
uint8_t Bq76920_ReadConfig(void)
{
    uint8_t tmp[BQ76920_CFG_BLOCK_LEN];

    if (Bq_ReadBlock(BQ76920_REG_SYS_STAT, tmp, BQ76920_CFG_BLOCK_LEN) != 0U)
    {
        return 1U;
    }
    memcpy(s_regBlock, tmp, BQ76920_CFG_BLOCK_LEN);
    return 0U;
}

/**
  * 功    能：返回寄存器缓存首地址
  * 参    数：无
  * 返 回 值：只读指针
  * 补    充：无
  */
const uint8_t *Bq76920_GetRegBlock(void)
{
    return s_regBlock;
}

/**
  * 功    能：读 40 字节测量原始块
  * 参    数：raw  输出缓冲
  * 返 回 值：0=成功；1=失败
  * 补    充：无
  */
uint8_t Bq76920_ReadMeasRaw(uint8_t raw[BQ76920_MEAS_BLOCK_LEN])
{
    return Bq_ReadBlock(BQ76920_REG_VC1_HI, raw, BQ76920_MEAS_BLOCK_LEN);
}

/* 读实时 SYS_CTRL2 -> 改指定位 -> 写回并更新缓存 */
static uint8_t Bq_UpdateCtrl2(uint8_t bitMask, uint8_t on)
{
    uint8_t ctrl2;

    if (on > 1U)
    {
        return 1U;
    }
    if (Bq_ReadReg(BQ76920_REG_SYS_CTRL2, &ctrl2) != 0U)
    {
        return 1U;
    }
    if (on != 0U)
    {
        ctrl2 = (uint8_t)(ctrl2 | bitMask);
    }
    else
    {
        ctrl2 = (uint8_t)(ctrl2 & (uint8_t)(~bitMask));
    }
    if (Bq_WriteBlock(BQ76920_REG_SYS_CTRL2, &ctrl2, 1U) != 0U)
    {
        return 1U;
    }
    s_regBlock[BQ_IDX_SYS_CTRL2] = ctrl2;
    return 0U;
}

/**
  * 功    能：开关放电 MOS
  * 参    数：on  1=开，0=关
  * 返 回 值：0=成功；1=失败
  * 补    充：无
  */
uint8_t Bq76920_SetDsg(uint8_t on)
{
    return Bq_UpdateCtrl2(BQ76920_CTRL2_DSG_ON, on);
}

/**
  * 功    能：开关充电 MOS
  * 参    数：on  1=开，0=关
  * 返 回 值：0=成功；1=失败
  * 补    充：无
  */
uint8_t Bq76920_SetChg(uint8_t on)
{
    return Bq_UpdateCtrl2(BQ76920_CTRL2_CHG_ON, on);
}

/**
  * 功    能：清 SYS_STAT 指定位并回读确认
  * 参    数：mask  要清除的位
  * 返 回 值：0=已清除；1=失败
  * 补    充：无
  */
uint8_t Bq76920_ClearStatus(uint8_t mask)
{
    uint8_t readBack = 0U;

    if (Bq_WriteBlock(BQ76920_REG_SYS_STAT, &mask, 1U) != 0U)
    {
        return 1U;
    }
    if (Bq_ReadReg(BQ76920_REG_SYS_STAT, &readBack) != 0U)
    {
        return 1U;
    }
    s_regBlock[BQ_IDX_SYS_STAT] = readBack;
    return ((readBack & mask) == 0U) ? 0U : 1U;
}

/**
  * 功    能：写 CellBal1~3 并回读校验
  * 参    数：mask  15 位物理通道位图
  * 返 回 值：0=一致；1=失败
  * 补    充：每字节写操作带 CRC，写 3 字节连续块
  */
uint8_t Bq76920_SetBalanceMask(uint16_t mask)
{
    uint8_t regs[3];
    uint8_t readback[3];
    uint8_t i;

    regs[0] = (uint8_t)(mask & 0x1FU);
    regs[1] = (uint8_t)((mask >> 5) & 0x1FU);
    regs[2] = (uint8_t)((mask >> 10) & 0x1FU);

    if (Bq_WriteBlock(BQ76920_REG_CELLBAL1, regs, 3U) != 0U)
    {
        return 1U;
    }
    if (Bq_ReadBlock(BQ76920_REG_CELLBAL1, readback, 3U) != 0U)
    {
        return 1U;
    }
    for (i = 0U; i < 3U; i++)
    {
        if (readback[i] != regs[i])
        {
            return 1U;
        }
        s_regBlock[BQ_IDX_CELLBAL1 + i] = readback[i];
    }
    return 0U;
}

/**
  * 功    能：写 SHUT_B=1 再写 SHUT_A=1 进入船运模式
  * 参    数：无
  * 返 回 值：0=成功；1=失败
  * 补    充：两次写之间不清其它位，写后缓存 SysCtrl1 更新为 0x1A
  */
uint8_t Bq76920_EnterShip(void)
{
    uint8_t ctrl1;

    if (Bq_ReadReg(BQ76920_REG_SYS_CTRL1, &ctrl1) != 0U)
    {
        return 1U;
    }
    ctrl1 = (uint8_t)((ctrl1 | BQ76920_CTRL1_SHUT_B)
            & (uint8_t)(~BQ76920_CTRL1_SHUT_A));
    if (Bq_WriteBlock(BQ76920_REG_SYS_CTRL1, &ctrl1, 1U) != 0U)
    {
        return 1U;
    }
    ctrl1 = (uint8_t)((ctrl1 & (uint8_t)(~BQ76920_CTRL1_SHUT_B))
            | BQ76920_CTRL1_SHUT_A);
    if (Bq_WriteBlock(BQ76920_REG_SYS_CTRL1, &ctrl1, 1U) != 0U)
    {
        return 1U;
    }
    s_regBlock[BQ_IDX_SYS_CTRL1] = ctrl1;
    return 0U;
}

/**
  * 功    能：返回单体电压增益
  * 参    数：无
  * 返 回 值：µV/LSB
  * 补    充：无
  */
uint16_t Bq76920_GetGainUv(void)
{
    return s_gainUv;
}

/**
  * 功    能：返回 ADC 偏移
  * 参    数：无
  * 返 回 值：有符号偏移 counts
  * 补    充：无
  */
int8_t Bq76920_GetOffset(void)
{
    return s_offset;
}
