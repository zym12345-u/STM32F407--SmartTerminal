/* Storage.c
 * 存储后端注册表：只做"角色 → 实现"的绑定与查询，不含任何 IO，也不做并发控制。
 * A1 第 1 步只落接口与注册表；第 2 步由 StorSink_Sd 适配 bsp_History / 日志模块，
 * 两者在各自 Init 里绑定 LOG/HIST 角色，之后业务只通过角色取后端。
 * 上下文：Bind 只在启动阶段调；Get 可在任意任务调用（只读一个指针，无需加锁）。
 */

#include "Storage.h"
#include <stddef.h>

/*角色表：未绑定时是 NULL，业务必须判空*/
static const StorSink_t *s_sink[STOR_ROLE_N];

/*角色短名：串口输出统一 4 字符以内，方便对齐*/
static const char *const s_roleName[STOR_ROLE_N] =
{
    "LOG",
    "HIST",
    "CFG",
    "EVT"
};

/**
  * 功    能：把某个角色绑定到具体后端实现
  * 参    数：role  角色；sink  实现表指针，NULL 表示解除绑定
  * 返 回 值：无
  * 补    充：越界 role 直接忽略，不写内存；重复绑定以最后一次为准
  */
void Storage_Bind(StorRole_t role, const StorSink_t *sink)
{
    if ((uint32_t)role >= (uint32_t)STOR_ROLE_N)
    {
        return;
    }
    s_sink[role] = sink;
}

/**
  * 功    能：取某角色当前绑定的实现
  * 参    数：role  角色
  * 返 回 值：实现表指针；未绑定或越界返回 NULL
  * 补    充：只返回指针，调用方要自己保证不在别的任务里同时换绑
  */
const StorSink_t *Storage_Get(StorRole_t role)
{
    if ((uint32_t)role >= (uint32_t)STOR_ROLE_N)
    {
        return NULL;
    }
    return s_sink[role];
}

/**
  * 功    能：取角色短名，串口日志用
  * 参    数：role  角色
  * 返 回 值："LOG"/"HIST"/"CFG"/"EVT"；越界返回 "?"
  */
const char *Storage_RoleName(StorRole_t role)
{
    if ((uint32_t)role >= (uint32_t)STOR_ROLE_N)
    {
        return "?";
    }
    return s_roleName[role];
}
