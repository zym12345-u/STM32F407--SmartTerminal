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

#define BMS_PROTO_REQ_LEN    6U     /* 请求帧固定 6 字节：A8 11 02 01 00 44 */
#define BMS_PROTO_RESP_LEN   51U    /* 应答固定长度：4 字节头 + 46 字节数据 + 1 字节校验 */
#define BMS_PROTO_BUF_MAX    64U    /* 接收缓冲上限，超过按线路噪声整帧丢弃 */

/* 读全部数据的请求帧（协议常量，由 BmsProto.c 定义；任务直接发它） */
extern const uint8_t g_bmsReqFrame[BMS_PROTO_REQ_LEN];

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
