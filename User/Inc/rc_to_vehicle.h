/**
 * rc_to_vehicle.h — 遥控 -> 车体命令（转接层 1）
 *
 * 只做一件事：把 g_rc（remote_control.c 的原始轴/滑块）翻译成
 * Vehicle_Cmd_t（vx / vy / w / 使能），顺带处理解锁、断链、死区、斜坡。
 * 不碰电机，不知道轮子多大、怎么装。
 */
#ifndef __RC_TO_VEHICLE_H
#define __RC_TO_VEHICLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "vehicle.h"

/** 上电初始化：停车、清状态 */
void RcToVehicle_Init(void);

/** 1ms：读 g_rc -> 填 cmd（内部状态做斜坡） */
void RcToVehicle_Task1ms(Vehicle_Cmd_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* __RC_TO_VEHICLE_H */
