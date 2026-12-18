#ifndef __STORAGE_H
#define __STORAGE_H

/* Storage.h
 * 存储后端抽象（两层设计里的第二层：记录后端）。业务只认"角色"——日志、历史、配置，
 * 不认介质；SD 卡、以及"什么都没有"的黑洞后端实现同一组接口（W25Q/LittleFS 预留但暂不实现），
 * 换介质不用改业务代码，这就是 C 里的多态：结构体存函数指针，调用方只拿指针。
 * 函数指针带 self 与 ctx：同一套实现可创建多个实例（LOG/HIST 各一个文件），
 * 实例状态由适配器自己持有，接口层仍然不知道介质细节。
 * 第一层（块设备：read/write/erase，给 W25Q 与 OTA 用）本期不做，OTA 已经直连 W25Q。
 *
 * 上下文约束（必须遵守）：
 *   1. 本层不加锁，也不做重入保护；同一角色只允许一个任务调用（现在 LOG/HIST 都在
 *      SdCardTask 上下文写），跨任务调用由调用方自己用队列串起来。
 *   2. 绑定关系在启动时确定，运行期不切换；要降级（无卡→黑洞）就在任务里换指针，
 *      但同一个角色同一时刻只能有一个写者。
 *   3. 实现里的 FIL/LFS 文件句柄必须是各自 .c 内的 static，不能放到调用方栈上
 *      （SdCardTask 只有 1280B 栈，B-011 的教训是别把大对象放栈上）。
 */

#include <stdint.h>

/*统一返回码：实现按介质语义映射，业务只判别这几档*/
typedef enum
{
    STOR_OK = 0,        /*成功*/
    STOR_ERR,           /*介质错误（SPI 错、坏块、FatFS 返回 FR_*）*/
    STOR_NO_MEDIA,      /*介质不在（没插卡、芯片没响应）*/
    STOR_FULL,          /*空间不足*/
    STOR_BUSY           /*上一次操作还没完成*/
} StorRet_t;

/*记录后端：以"打开一个文件 + 追加写 + 同步"为单位，对应 FatFS / LittleFS / 黑洞*/
typedef struct StorSink_s
{
    const char *name;                                   /*实现名，串口打印用，如 "sd"/"lfs"/"null"*/

    /*实现私有状态：适配器初始化时指回自己的实例结构体。
     *方法首参 self 是 C 版的 this；实现用 self->ctx 强转回实例，
     *这样同一套函数能服务 LOG/HIST 多个文件，不用给每个角色复制代码*/
    void *ctx;

    /*打开：path 用 8.3 短名（_USE_LFN=0）；append=1 追加，0 覆盖*/
    StorRet_t (*open)(const struct StorSink_s *self, const char *path, uint8_t append);

    /*写一段连续数据；返回 STOR_ERR 时调用方决定是否重试*/
    StorRet_t (*write)(const struct StorSink_s *self, const void *buf, uint32_t len);

    /*把缓冲刷到介质：SD 是 f_sync，LittleFS 是 lfs_file_sync；掉电安全点在这里*/
    StorRet_t (*flush)(const struct StorSink_s *self);

    /*关闭；重复调用必须安全（实现内部判空）*/
    void (*close)(const struct StorSink_s *self);

    /*当前文件已写字节数；无打开文件返回 0*/
    uint32_t (*size)(const struct StorSink_s *self);
} StorSink_t;

/*业务角色：一个角色绑定一个后端*/
typedef enum
{
    STOR_ROLE_LOG = 0,      /*LOG.TXT 运行日志*/
    STOR_ROLE_HISTORY,      /*HIST.CSV 传感器历史*/
    STOR_ROLE_CONFIG,       /*键值配置（现在走 24C02/LittleFS，预留）*/
    STOR_ROLE_EVENT,        /*ALM.CSV 报警事件（置位/清除/确认）*/
    STOR_ROLE_N             /*角色个数，不是角色*/
} StorRole_t;

/**
  * 功    能：把某个角色绑定到具体后端实现
  * 参    数：role  角色；sink  实现表指针，传 NULL 表示解除绑定
  * 返 回 值：无
  * 补    充：启动阶段调用；运行期改绑定等于换介质，调用方需保证没有任务正在用旧实现
  */
void Storage_Bind(StorRole_t role, const StorSink_t *sink);

/**
  * 功    能：取某角色当前绑定的实现
  * 参    数：role  角色
  * 返 回 值：实现表指针；未绑定返回 NULL（业务必须判空，不要直接解引用）
  */
const StorSink_t *Storage_Get(StorRole_t role);

/**
  * 功    能：取角色短名，串口日志/调试用
  * 参    数：role  角色
  * 返 回 值："LOG"/"HIST"/"CFG"/"EVT"；越界返回 "?"
  */
const char *Storage_RoleName(StorRole_t role);

#endif /* __STORAGE_H */
