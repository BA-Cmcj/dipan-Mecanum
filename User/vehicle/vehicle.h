/**
 * vehicle.h — 车体控制：遥控 -> 车体命令 -> 四轮目标
 *
 * 每 1ms 一拍：遥控轴/滑块 -> 车体命令（取值/符号/死区/行驶开关），
 * 再经麦克纳姆逆解 + 转速斜坡算四轮目标。参数全在 vehicle_config.h，
 * 电机执行层（CAN + 速度环）在 wheel_drive.c。
 */
#ifndef __VEHICLE_H
#define __VEHICLE_H

#ifdef __cplusplus
extern "C" {
#endif

/** 上电初始化：车体命令和四轮目标清零 */
void Vehicle_Init(void);

/** 每 1ms 调一次（在 WheelDrive_Task1ms 之前） */
void Vehicle_Task1ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_H */
