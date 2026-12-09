/* StorSink_Sd.h
 * SD 卡记录后端适配器：一个实例对应一个常开文件。
 * 实例必须 static/全局，内部 FIL 会跨调用保留；放任务栈会随栈帧失效（SdCardTask 只有 1280B）。
 */
#ifndef __STORSINK_SD_H
#define __STORSINK_SD_H

#include "Storage.h"
#include "ff.h"

typedef struct
{
    StorSink_t sink;    /*交给 Storage_Bind 的接口表，ctx 指回本结构体*/
    FIL        file;    /*FatFS 句柄，生命周期与实例一致*/
    FRESULT    lastFr;  /*最近一次 FatFS 返回码，只在失败排障时读*/
    uint8_t    open;    /*1 = file 有效*/
} StorSinkSd_t;

/**
  * 功    能：初始化一个 SD 记录后端实例
  * 参    数：sd  实例，必须 static/全局；name  实现名，NULL 时用 "sd"
  * 返 回 值：无
  * 补    充：只填函数表，不访问卡；之后用 Storage_Bind(role, &sd->sink) 绑定
  */
void StorSinkSd_Init(StorSinkSd_t *sd, const char *name);

#endif /* __STORSINK_SD_H */
