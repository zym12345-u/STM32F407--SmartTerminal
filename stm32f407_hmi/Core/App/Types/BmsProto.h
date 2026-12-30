/* BmsProto.h
 * SLMC607 BMS 协议契约：一帧原始字节 -> 校验 -> 解析 -> 写 g_bmsData。
 *
 * 为什么单独成一模块：Tasks/BmsMasterTask.c 只做"发请求—等 IDLE—取帧"的传输编排，
 * 字段布局、字节序、单位换算这些业务知识收在 Bms/BmsProto.c，换 BMS 型号只动那一处。
 *
 * 上下文约束：只在**任务上下文**调用（内部 taskENTER_CRITICAL 写 g_bmsData），
 *             禁止在中断里调用。
 * 单写者：g_bmsData 有两个写方——本接口（真实 BMS 板）与 BmsSim（无硬件时的仿真），
 *         由 bsp_RS485.h 的 BMS_SOURCE_RS485 二选一，任何时刻只有一个在跑；
 *         读者一律用 Bms_GetSnapshot() 拷快照，不加锁。
 */
#ifndef __BMS_PROTO_H
#define __BMS_PROTO_H

#include <stdint.h>

#define BMS_PROTO_REQ_LEN    6U     /* 请求帧固定 6 字节（FUN=02/03/04 共用：4 字节头 + 1 字节参数/子命令 + 1 字节校验） */
#define BMS_PROTO_RESP_LEN   51U    /* FUN=02 应答固定长度：4 字节头 + 46 字节数据 + 1 字节校验 */
#define BMS_PROTO_REGS_RESP_LEN 17U /* FUN=03 应答长度：4 字节头 + 12 字节 BQ 寄存器块 + 1 字节校验 */
#define BMS_PROTO_BUF_MAX    64U    /* 接收缓冲上限，超过按线路噪声整帧丢弃 */

/* FUN=04 控制子命令（与 BMS 侧 BmsProto.c 的 BMS_CMD_* 一一对应；BMS 收到后无应答） */
#define BMS_CTRL_DSG_ON       0x01U
#define BMS_CTRL_DSG_OFF      0x02U
#define BMS_CTRL_CHG_ON       0x03U
#define BMS_CTRL_CHG_OFF      0x04U
#define BMS_CTRL_CLEAR_ALERT  0x05U
#define BMS_CTRL_ENTER_SHIP   0x06U

/* 读全部数据（FUN=02）与读寄存器块（FUN=03）的请求帧，由 BmsProto.c 定义 */
extern const uint8_t g_bmsReqFrame[BMS_PROTO_REQ_LEN];
extern const uint8_t g_bmsRegsReqFrame[BMS_PROTO_REQ_LEN];

/**
  * 功    能：按协议组装 FUN=04 控制请求帧（A8 11 04 01 cmd checksum）
  * 参    数：cmd    BMS_CTRL_* 子命令
  *            frame  输出缓冲，至少 BMS_PROTO_REQ_LEN 字节
  * 返 回 值：无
  * 补    充：校验沿用 SLMC607 的 8 位累加取反；BMS 收到执行后不回帧，
  *            调用方需再读一次 FUN=03 寄存器块确认 MOS 状态
  */
void BmsProto_BuildCtrlFrame(uint8_t cmd, uint8_t *frame);

/**
  * 功    能：处理一帧 FUN=03 寄存器块应答：校验后把 MOS 状态写回 g_bmsData
  * 参    数：frame    完整帧首地址
  *            len      帧长度（字节）
  *            verbose  1=打印关键寄存器；0=静默
  * 返 回 值：1=校验通过并已更新；0=长度/帧头/校验不通过
  * 补    充：12 字节块为 BQ76920 寄存器 0x00~0x0B，其中 [5]=SYS_CTRL2，
  *            bit0=CHG_ON、bit1=DSG_ON；只更新 mosChg/mosDsg，不动其他字段
  */
uint8_t Bms_OnRegsFrame(const uint8_t *frame, uint16_t len, uint8_t verbose);

/**
  * 功    能：处理一帧 BMS 应答：验长度/帧头/累加和 → 解析 → 写 g_bmsData
  * 参    数：frame    完整帧首地址
  *            len      帧长度（字节），由调用方按 RS485_RxCount 给出
  *            verbose  1=把解析结果打印到 USART1；0=静默
  * 返 回 值：1=校验通过并已发布；0=长度/帧头/校验不通过，数据未改动
  * 补    充：verbose 只控制打印，**不影响数据发布**——以前打印被 1/5 抽稀时，
  *            数据也跟着只更新 1Hz，是个隐藏的时效 bug，现已在接口层拆开。
  */
uint8_t Bms_OnFrame(const uint8_t *frame, uint16_t len, uint8_t verbose);

#endif /* __BMS_PROTO_H */
