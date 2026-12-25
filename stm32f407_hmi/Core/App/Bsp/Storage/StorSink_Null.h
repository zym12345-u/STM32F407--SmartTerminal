/* StorSink_Null.h
 * 黑洞记录后端：无卡/无介质时的最后一级降级实现。
 * 接口全部返回成功，但数据被丢弃；size() 恒为 0，避免业务触发滚动。
 */
#ifndef __STORSINK_NULL_H
#define __STORSINK_NULL_H

#include "Storage.h"

typedef struct
{
    StorSink_t sink;          /*交给 Storage_Bind 的接口表，ctx 指回本结构体*/
    uint32_t   droppedBytes;  /*累计丢弃字节数，排障时读*/
} StorSinkNull_t;

/**
  * 功    能：初始化一个黑洞记录后端实例
  * 参    数：ns  实例，必须 static/全局；name  实现名，NULL 时用 "null"
  * 返 回 值：无
  * 补    充：只填函数表，不访问任何介质
  */
void StorSinkNull_Init(StorSinkNull_t *ns, const char *name);

/**
  * 功    能：读取累计丢弃字节数
  * 参    数：ns  实例
  * 返 回 值：累计字节数；ns 为 NULL 返回 0
  */
uint32_t StorSinkNull_DroppedBytes(const StorSinkNull_t *ns);

#endif /* __STORSINK_NULL_H */
