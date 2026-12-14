/* AlarmData.h
 * 报警数据契约：AlarmMgr 写，GUI/Modbus/MQTT 读。
 * 报警是系统级概念，不绑定具体数据源：BMS、传感器、通信链路都汇总到这一组位里。
 */
#ifndef __ALARM_DATA_H
#define __ALARM_DATA_H

#include <stdint.h>

/* 报警码，按位组合；新增时从高位往下加，16 位够用 */
#define ALM_NONE            0x0000U
#define ALM_BMS_OV          0x0001U     /* 单体过压 */
#define ALM_BMS_UV          0x0002U     /* 单体欠压 */
#define ALM_BMS_OC          0x0004U     /* 充放电过流 */
#define ALM_BMS_OT          0x0008U     /* 过温 */
#define ALM_BMS_UT          0x0010U     /* 低温 */
#define ALM_BMS_IMBALANCE   0x0020U     /* 压差过大，告警不关断 */
#define ALM_BMS_OFFLINE     0x0040U     /* BMS 数据超时未更新 */
#define ALM_SENSOR_FAULT    0x0080U     /* 温湿度传感器失效 */
#define ALM_ALL             0xFFFFU

/* 报警等级：取所有活动报警里的最高级，GUI 用它决定颜色和闪烁 */
typedef enum
{
    ALM_LV_NONE = 0,
    ALM_LV_WARNING,
    ALM_LV_CRITICAL
} AlarmLevel_t;

/* 报警快照：单写多读，读方拷走，不加锁 */
typedef struct
{
    uint16_t activeMask;        /* 当前活动报警 */
    uint16_t unackedMask;       /* 活动且未确认 */
    uint8_t  highestLevel;      /* AlarmLevel_t */
    uint16_t seq;               /* 状态版本号，变化即表示报警集合变了 */
} AlarmSnapshot_t;

#endif /* __ALARM_DATA_H */
