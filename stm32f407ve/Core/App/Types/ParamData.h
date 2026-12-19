/* ParamData.h
 * 系统参数数据契约：字段、合法范围与出厂默认值。
 * 存储格式与双备份机制在 Param/ParamStore.c；本头文件只放跨模块可见的定义。
 */
#ifndef __PARAM_DATA_H
#define __PARAM_DATA_H

#include <stdint.h>

#define PARAM_MB_ADDR_MIN    1U      /* Modbus 从站地址下限 */
#define PARAM_MB_ADDR_MAX    247U    /* Modbus RTU 单播地址上限(248~255 保留) */
#define PARAM_MB_ADDR_DEF    1U      /* 出厂默认从站地址，与旧固件硬编码值一致 */
#define PARAM_BLOB_SIZE      16U     /* 参数正文字节数：新增字段占用 reserved，不改记录长度 */

/* 系统运行参数：当前只有 Modbus 从站地址，其余字节保留 */
typedef struct
{
    uint8_t mbAddr;             /* Modbus RTU 从站地址 1~247 */
    uint8_t flags;              /* 保留，必须为 0 */
    uint8_t reserved[14];       /* 保留扩展，写 0，读出忽略 */
} SysParam_t;

#endif /* __PARAM_DATA_H */
