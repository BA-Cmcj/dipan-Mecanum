/**
 * m3508.h — 单颗 M3508 速度环（C620 电流控制）
 *
 * 目标转子 rpm -> PI -> 电流指令；未使能或反馈超时输出 0。
 * 四轮 CAN 收发和调度在 wheel_drive.c。
 */
#ifndef __M3508_H
#define __M3508_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "pid.h"

#define M3508_CTRL_DT_S         0.001f  /* 控制周期（s），1 kHz */
#define M3508_RX_TIMEOUT_MS     100U    /* 反馈超时（ms） */
#define M3508_SPEED_I_CLEAR_RPM 50.0f   /* 降速/换向时清积分的门槛（rpm） */
#define M3508_OUT_MAX           16384   /* C620 电流协议上限（PID 输出限幅） */

/* 每颗电机的速度环参数（wheel_drive.c 给） */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral_band;    /* 积分分离带（rpm） */
} M3508_Config_t;

/* 单颗电机的运行状态 */
typedef struct
{
    PID_t   speed_pid;

    bool    running;            /* run 的锁存值 */
    int16_t last_target_rpm;    /* 上一拍目标（判换向用） */

    /* CAN 中断写、主循环读，必须 volatile */
    volatile uint32_t tick;
    volatile uint8_t  has_rx_frame;
    volatile uint32_t last_rx_tick;
    volatile int16_t  rpm;
} M3508_t;

/** 初始化：填 PID 参数，状态清零（tick/反馈/运行标志） */
void    M3508_Init(M3508_t *motor, const M3508_Config_t *config);

/** 1ms 速度环：run 跳变清 PID、换向清积分，返回本拍电流指令 */
int16_t M3508_Task1ms(M3508_t *motor, uint8_t run, int16_t target_rpm);

/** 复位运行状态并清 PID（急停/重新初始化用） */
void    M3508_Reset(M3508_t *motor);

/** 收一帧 C620 反馈：取 data[2..3] 转速，刷新在线时间戳 */
void    M3508_OnFeedback(M3508_t *motor, const uint8_t *data);

/** 反馈是否在超时时间内（上电没收到过帧不算在线） */
bool    M3508_IsOnline(const M3508_t *motor);

/** 实测转速（离线返回 0） */
int16_t M3508_GetRpm(const M3508_t *motor);

#ifdef __cplusplus
}
#endif

#endif /* __M3508_H */
