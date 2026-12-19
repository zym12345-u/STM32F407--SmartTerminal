/* ParamStore.h
 * 系统参数双备份存储（24C02 EEPROM）：两份副本 + CRC32 + 掉电安全更新。
 *
 * 调用约束：
 *   - ParamStore_Init 在 AT24C02_Init 之后调用一次（SensorTask 启动阶段）；
 *   - ParamStore_Set / SetModbusAddr / DebugCorrupt 只允许 CommandTask 单写者调用；
 *   - ParamStore_Get / GetModbusAddr / GetInfo 任意任务可调（读 RAM 缓存拷贝）。
 */
#ifndef __PARAM_STORE_H
#define __PARAM_STORE_H

#include <stdint.h>

#include "ParamData.h"

/* 副本现场状态（给 param show 与回归用例看） */
typedef struct
{
    uint8_t  active;        /* RAM 当前生效副本：0=A 1=B */
    uint8_t  validA;        /* 现场重读副本 A 是否通过校验 */
    uint8_t  validB;        /* 现场重读副本 B 是否通过校验 */
    uint8_t  mbAddr;        /* RAM 当前生效地址 */
    uint32_t seq;           /* RAM 当前记录序号 */
    uint32_t seqA;          /* 副本 A 读到的序号，无效时 0 */
    uint32_t seqB;          /* 副本 B 读到的序号，无效时 0 */
} ParamStoreInfo_t;

/**
  * 功    能：上电自检并加载参数：读 A/B 两份、校验 CRC、选有效且较新的一份
  * 参    数：无
  * 返 回 值：无
  * 补    充：坏的一份自动用好的那份重写修复；两份都无效则回默认并写入两份；
  *            正常启动（两份有效且同序号）不写 EEPROM；日志前缀 [PARAM] boot:
  */
void ParamStore_Init(void);

/**
  * 功    能：取当前生效参数快照（RAM 缓存，临界区拷贝）
  * 参    数：out  输出结构，不能为空
  * 返 回 值：无
  */
void ParamStore_Get(SysParam_t *out);

/**
  * 功    能：校验并保存参数：先写非活动副本，再镜像到原活动副本，均回读比对
  * 参    数：in  新参数，不能为空；mbAddr 必须在 1~247，flags/reserved 会被清 0
  * 返 回 值：1 = 新值已落盘（至少一份副本完整）；0 = 参数非法或写入失败，RAM 保持原值
  * 补    充：只允许 CommandTask 调用；写第一份前掉电=旧值仍在，写第二份前掉电=新值已在
  */
uint8_t ParamStore_Set(const SysParam_t *in);

/**
  * 功    能：取当前生效的 Modbus 从站地址（任意任务可调，单字节原子）
  * 参    数：无
  * 返 回 值：1~247；Init 之前返回出厂默认 1
  */
uint8_t ParamStore_GetModbusAddr(void);

/**
  * 功    能：修改并保存 Modbus 从站地址
  * 参    数：addr  新地址 1~247
  * 返 回 值：1 = 成功；0 = 越界或写入失败
  */
uint8_t ParamStore_SetModbusAddr(uint8_t addr);

/**
  * 功    能：现场重读两份副本并返回状态（诊断/测试用）
  * 参    数：out  输出结构，不能为空
  * 返 回 值：无
  */
void ParamStore_GetInfo(ParamStoreInfo_t *out);

/**
  * 功    能：把一个副本的正文翻转 1 位（保留 magic/fmt/len，只破坏 CRC）
  * 参    数：slot  0=A 1=B
  * 返 回 值：0 = 注入成功；1 = slot 越界或 EEPROM 读写失败
  * 补    充：模拟"写一半掉电/位翻转"现场，供 param fault 命令做恢复用例
  */
uint8_t ParamStore_DebugCorrupt(uint8_t slot);

#endif /* __PARAM_STORE_H */
