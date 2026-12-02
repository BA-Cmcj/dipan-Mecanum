/**
 * vehicle_to_motor.h — 车体命令 -> 电机目标（转接层 2）
 *
 * 只做一件事：把 Vehicle_Cmd_t（vx/vy/w）经麦克纳姆逆解换算成
 * 四个轮子的目标转速，写进电机工程的 g_wheel_* 接口。
 * 布局、方向、转速范围全在 vehicle_config.h。
 */
#ifndef __VEHICLE_TO_MOTOR_H
#define __VEHICLE_TO_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "vehicle.h"

/** 上电初始化：四轮 run=0、目标清零 */
void VehicleToMotor_Init(void);

/** 1ms：cmd -> g_wheel_run / g_wheel_target_rpm[0..3]（enable=0 时全部清零） */
void VehicleToMotor_Task1ms(const Vehicle_Cmd_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_TO_MOTOR_H */
