/* StorSink_Sd.c
 * SD 卡记录后端：把 FatFS 的 f_open/f_write/f_sync/f_close 收进 StorSink_t。
 * 每个实例自带 FIL 与 open 标志，同一套函数服务 LOG/HIST 等多个文件；
 * 本文件不建句柄、不加锁、不判断角色，实例由调用方静态分配。
 */
#include "StorSink_Sd.h"
#include <stddef.h>
#include <string.h>

/**
  * 功    能：把 FatFS 返回码映射成统一存储返回码
  * 参    数：fr  FatFS 结果；writing  1=写路径（用于区分空间不足）
  * 返 回 值：StorRet_t
  * 补    充：FR_DENIED 同时表示写保护和磁盘满，写路径按 STOR_FULL 上报
  */
static StorRet_t SdMapResult(FRESULT fr, uint8_t writing)
{
    switch (fr)
    {
    case FR_OK:
        return STOR_OK;
    case FR_NOT_READY:
    case FR_NO_FILESYSTEM:
        return STOR_NO_MEDIA;
    case FR_TIMEOUT:
    case FR_LOCKED:
        return STOR_BUSY;
    case FR_DENIED:
        return (writing != 0U) ? STOR_FULL : STOR_ERR;
    default:
        return STOR_ERR;
    }
}

/**
  * 功    能：从接口表取回适配器实例
  * 参    数：self  接口表指针
  * 返 回 值：实例指针；ctx 未初始化时返回 NULL
  */
static StorSinkSd_t *SdSelf(const StorSink_t *self)
{
    return (self != NULL) ? (StorSinkSd_t *)self->ctx : NULL;
}

/**
  * 功    能：打开/创建文件并定位写指针
  * 参    数：self 接口表；path 8.3 短名；append 1=追加到末尾，0=覆盖
  * 返 回 值：STOR_OK 或映射后的错误码
  * 补    充：重复 open 会先关旧句柄，避免 FatFS 句柄带着旧状态重开
  */
static StorRet_t SdOpen(const StorSink_t *self, const char *path, uint8_t append)
{
    StorSinkSd_t *sd = SdSelf(self);
    FRESULT fr;

    if ((sd == NULL) || (path == NULL))
    {
        return STOR_ERR;
    }

    if (sd->open != 0U)
    {
        (void)f_close(&sd->file);
        sd->open = 0U;
    }

    /*统一带 FA_READ：串口导出/回读功能可以复用同一个句柄，写路径不受影响*/
    if (append != 0U)
    {
        fr = f_open(&sd->file, path, FA_OPEN_ALWAYS | FA_READ | FA_WRITE);
        if (fr == FR_OK)
        {
            fr = f_lseek(&sd->file, f_size(&sd->file));
            if (fr != FR_OK)
            {
                (void)f_close(&sd->file);
            }
        }
    }
    else
    {
        fr = f_open(&sd->file, path, FA_CREATE_ALWAYS | FA_READ | FA_WRITE);
    }

    sd->lastFr = fr;
    if (fr != FR_OK)
    {
        return SdMapResult(fr, 0U);
    }

    sd->open = 1U;
    return STOR_OK;
}

/**
  * 功    能：向当前文件追加一段数据
  * 参    数：self 接口表；buf 数据首地址；len 字节数
  * 返 回 值：STOR_OK / STOR_FULL（只写进一部分）/ 映射后的错误码
  * 补    充：不在这里 f_sync，同步时机由调用方按掉电策略决定
  */
static StorRet_t SdWrite(const StorSink_t *self, const void *buf, uint32_t len)
{
    StorSinkSd_t *sd = SdSelf(self);
    UINT    bw = 0U;
    FRESULT fr;

    if ((sd == NULL) || (sd->open == 0U) || (buf == NULL) || (len == 0U))
    {
        return STOR_ERR;
    }

    fr = f_write(&sd->file, buf, (UINT)len, &bw);
    sd->lastFr = fr;
    if (fr != FR_OK)
    {
        return SdMapResult(fr, 1U);
    }

    return (bw == (UINT)len) ? STOR_OK : STOR_FULL;
}

/**
  * 功    能：把 FatFS 缓冲刷到卡上
  * 参    数：self 接口表
  * 返 回 值：STOR_OK（无打开文件时直接成功）或映射后的错误码
  * 补    充：掉电安全点；f_sync 失败不自动关文件，交给调用方决定是否重开
  */
static StorRet_t SdFlush(const StorSink_t *self)
{
    StorSinkSd_t *sd = SdSelf(self);

    if ((sd == NULL) || (sd->open == 0U))
    {
        return STOR_OK;
    }

    sd->lastFr = f_sync(&sd->file);
    return SdMapResult(sd->lastFr, 0U);
}

/**
  * 功    能：关闭文件
  * 参    数：self 接口表
  * 返 回 值：无
  * 补    充：重复调用安全
  */
static void SdClose(const StorSink_t *self)
{
    StorSinkSd_t *sd = SdSelf(self);

    if ((sd != NULL) && (sd->open != 0U))
    {
        sd->lastFr = f_close(&sd->file);
        sd->open = 0U;
    }
}

/**
  * 功    能：取当前文件大小
  * 参    数：self 接口表
  * 返 回 值：字节数；无打开文件返回 0
  * 补    充：直接读 FIL 字段，不访问卡，适合滚动判断
  */
static uint32_t SdSize(const StorSink_t *self)
{
    StorSinkSd_t *sd = SdSelf(self);

    if ((sd == NULL) || (sd->open == 0U))
    {
        return 0U;
    }

    return (uint32_t)f_size(&sd->file);
}

/**
  * 功    能：初始化一个 SD 记录后端实例
  * 参    数：sd  实例，必须 static/全局；name  实现名，NULL 时用 "sd"
  * 返 回 值：无
  * 补    充：只填函数表，不访问卡；之后用 Storage_Bind(role, &sd->sink) 绑定；
  *            重复调用只更新名字，不重置已打开的句柄
  */
void StorSinkSd_Init(StorSinkSd_t *sd, const char *name)
{
    if (sd == NULL)
    {
        return;
    }

    if (sd->sink.ctx == sd)
    {
        if (name != NULL)
        {
            sd->sink.name = name;
        }
        return;
    }

    (void)memset(&sd->file, 0, sizeof(sd->file));
    sd->lastFr = FR_OK;
    sd->open = 0U;

    sd->sink.name  = (name != NULL) ? name : "sd";
    sd->sink.ctx   = sd;
    sd->sink.open  = SdOpen;
    sd->sink.write = SdWrite;
    sd->sink.flush = SdFlush;
    sd->sink.close = SdClose;
    sd->sink.size  = SdSize;
}
