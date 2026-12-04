/**
 * motors.h — 四颗 M3508 + C620（DJI 协议）
 *
 * 轮序：ID1 右后 RR、ID2 右前 FR、ID3 左前 FL、ID4 左后 RL。
 * 控制帧 0x200（4 槽，ID1..ID4 各 2 字节），反馈 0x201..0x204。
 *
 * 车体层写 g_wheel_*，本层算完发帧；监视只保留四轮转速和安全状态。
 */
#ifndef __MOTORS_H
#define __MOTORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "motor.h"
#include "vehicle_config.h"     /* 调参入口：M3508 的 PID / 限幅在这里 */

#define WHEEL_COUNT             4

/* 输入（车体层每 1ms 写） */
extern volatile uint8_t  g_wheel_run;
extern volatile int16_t  g_wheel_target_rpm[WHEEL_COUNT];

/* 监视：四轮转速 + 安全状态 */
extern volatile int16_t  g_wheel_rpm[WHEEL_COUNT];
extern volatile uint8_t  g_wheel_online[WHEEL_COUNT];
extern volatile uint8_t  g_wheel_overtemp[WHEEL_COUNT];

/** 初始化：CAN 滤波/中断 + 四颗电机 PID。必须在 HAL_FDCAN_Start() 之前调用 */
void Motors_Init(void);

/** 1ms 任务：四轮各算一拍 -> 一帧 0x200 发出 -> 刷新监视 */
void Motors_Task1ms(void);

/** 急停：四轮清零并立刻发一帧 0 */
void Motors_StopAll(void);

/** 四轮是否全部在线（缺轮不使能） */
uint8_t Motors_AllOnline(void);

/** 是否有轮子过温（过温不使能） */
uint8_t Motors_AnyOvertemp(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTORS_H */
