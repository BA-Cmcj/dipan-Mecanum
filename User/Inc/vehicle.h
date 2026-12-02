/**
 * vehicle.h — 车体顶层：命令结构 + 1ms 调度 + Live Watch 监视
 *
 * 数据流：
 *
 *   g_rc ──rc_to_vehicle.c──► Vehicle_Cmd_t ──vehicle_to_motor.c──► g_wheel_*
 *   （遥控工程）              车体命令（vx/vy/w）        四轮逆解        （电机工程）
 *
 * 本文件只定义"车体命令长什么样"和对外两个函数。
 */
#ifndef __VEHICLE_H
#define __VEHICLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 车体命令（转接层的通用语言，和遥控、电机都无关）
 *  +vx 前进、+vy 左移、+w 逆时针（左转），三个都在 -1..+1 */
typedef struct
{
    uint8_t enable;     /* 1 = 允许驱动；0 = 停车（四轮 run=0） */
    float   vx;
    float   vy;
    float   w;
} Vehicle_Cmd_t;

/* ---------- 调试开关 ---------- */

/* 1 = 遥控控制（默认）；0 = 手动模式：本层不碰 g_wheel_*，
 * 用 Live Watch 直接改 g_wheel_run / g_wheel_target_rpm[0..3] */
extern volatile uint8_t g_vehicle_rc_enable;

/* ---------- 监视（每 1ms 刷新，调试器直接看） ---------- */

extern volatile uint8_t g_vehicle_link;      /* 1 = 接收机在线、已使能、未急停、sequence 在刷 */
extern volatile uint8_t g_vehicle_armed;     /* 1 = 已解锁（行驶开关 + 三轴回中 + 电机就绪） */
extern volatile uint8_t g_vehicle_drive_ok;  /* 1 = 四轮在线且无过温（缺一个就禁止驱动） */
extern volatile uint8_t g_vehicle_enable;    /* 1 = 正在驱动 */
extern volatile float   g_vehicle_vx;        /* 斜坡后的前后 -1..+1 */
extern volatile float   g_vehicle_vy;        /* 斜坡后的左右 -1..+1 */
extern volatile float   g_vehicle_w;         /* 斜坡后的转向 -1..+1 */

/* ---------- 接口 ---------- */

/** 上电初始化：停车、清监视量。必须在电机层初始化之后、主循环之前调用 */
void Vehicle_Init(void);

/** 每 1ms 调一次（在 Motors_Task1ms 之前） */
void Vehicle_Task1ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_H */
