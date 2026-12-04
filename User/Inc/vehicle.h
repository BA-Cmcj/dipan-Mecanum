/**
 * vehicle.h — 车体层：遥控 -> 车体命令 -> 四轮目标
 *
 * 车体命令：+vx 前进、+vy 左移、+w 逆时针（左转），单位化到 -1..+1。
 */
#ifndef __VEHICLE_H
#define __VEHICLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct
{
    uint8_t enable;     /* 1 = 允许驱动 */
    float   vx;
    float   vy;
    float   w;
} Vehicle_Cmd_t;

/* 1 = 遥控（默认）；0 = 手动调试，本层不碰 g_wheel_* */
extern volatile uint8_t g_vehicle_rc_enable;

/* 监视（每 1ms 刷新） */
extern volatile uint8_t g_vehicle_link;      /* 接收机在线、已使能、未急停、链路在刷 */
extern volatile uint8_t g_vehicle_armed;     /* 已解锁（开关 + 三轴回中 + 四轮就绪） */
extern volatile uint8_t g_vehicle_drive_ok;  /* 四轮在线且无过温 */
extern volatile uint8_t g_vehicle_enable;    /* 正在驱动 */

/** 上电初始化（在电机层之后、主循环之前调用） */
void Vehicle_Init(void);

/** 每 1ms 调一次（在 Motors_Task1ms 之前） */
void Vehicle_Task1ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_H */
