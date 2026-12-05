/**
 * vehicle.h — 车体控制：遥控 -> 车体命令 -> 四轮目标
 *
 * 每 1ms 一拍完成：链路/解锁判定、死区、摇杆斜坡、麦克纳姆逆解、
 * 四轮目标转速与 run 标志。布局/方向/转速范围全在 vehicle_config.h，
 * 电机执行层（CAN + 速度环）在 wheel_drive.c。
 */
#ifndef __VEHICLE_H
#define __VEHICLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 监视（每 1ms 刷新，Live Watch 用） */
extern volatile uint8_t g_vehicle_link;      /* 接收机在线、已使能、未急停、链路在刷 */
extern volatile uint8_t g_vehicle_armed;     /* 已解锁（开关 + 三轴回中 + 四轮在线） */
extern volatile uint8_t g_vehicle_drive_ok;  /* 四轮全部在线 */
extern volatile uint8_t g_vehicle_enable;    /* 正在驱动 */

/** 上电初始化：命令清零、四轮目标清零、监视复位（在 WheelDrive_Init 之后调用） */
void Vehicle_Init(void);

/** 每 1ms 调一次（在 WheelDrive_Task1ms 之前） */
void Vehicle_Task1ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_H */
