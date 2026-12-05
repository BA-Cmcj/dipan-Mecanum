/**
 * wheel_drive.h — 四颗 M3508 的 CAN 收发与调度
 *
 * 轮序：ID1 右后、ID2 右前、ID3 左前、ID4 左后。
 * 输入：g_wheel_run / g_wheel_target_rpm（车体层每 1ms 写）
 * 输出：0x200 帧里的四路电流指令
 */
#ifndef __WHEEL_DRIVE_H
#define __WHEEL_DRIVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "m3508.h"

#define WHEEL_COUNT             4

/* 输入（车体层每 1ms 写） */
extern volatile uint8_t  g_wheel_run;
extern volatile int16_t  g_wheel_target_rpm[WHEEL_COUNT];

/** 初始化：CAN 滤波/中断 + 四颗电机。必须在 HAL_FDCAN_Start() 之前调用 */
void WheelDrive_Init(void);

/** 1ms 任务：四轮各算一拍 -> 一帧 0x200 发出 */
void WheelDrive_Task1ms(void);

/** 急停：四轮清零并立刻发一帧 0 */
void WheelDrive_StopAll(void);

#ifdef __cplusplus
}
#endif

#endif /* __WHEEL_DRIVE_H */
