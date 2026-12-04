/**
 * motor.h — 单颗 M3508 速度环（C620 电流控制）
 *
 * 目标转子 rpm -> 前馈 + PI -> 电流指令。
 * 反馈超时、过温、未使能时输出 0。
 */
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "pid.h"

#define MOTOR_CTRL_DT_S         0.001f  /* 1 kHz */
#define MOTOR_RX_TIMEOUT_MS     100U    /* 反馈超时（ms） */

/* 降速/换向时清积分的门槛（rpm） */
#define MOTOR_SPEED_I_CLEAR_RPM 50.0f

/* 过温保护：>= 85℃ 输出 0，<= 75℃ 恢复 */
#define MOTOR_TEMP_CUT_C        85U
#define MOTOR_TEMP_RESUME_C     75U

/* 每颗电机一份参数（motors.c 给） */
typedef struct
{
    int16_t out_limit;      /* 电流限幅（C620：±16384 = ±20A） */
    float   ff_gain;        /* 前馈：1 rpm 对应输出 */
    float   speed_kp;
    float   speed_ki;
    float   speed_kd;
    float   speed_i_band;   /* 积分分离带（rpm） */
    int16_t max_rpm;        /* 目标限幅（rpm） */
} Motor_Config_t;

/* 每拍输入 */
typedef struct
{
    uint8_t run;            /* 1 = 运行 */
    int16_t target_rpm;
} Motor_Input_t;

/* 运行状态 */
typedef struct
{
    const Motor_Config_t *cfg;

    PID_t   pid_speed;
    bool    running;        /* run 的锁存值 */
    int16_t last_target_rpm;
    bool    overtemp;

    /* CAN 中断写、主循环读，必须 volatile */
    volatile uint32_t tick;
    volatile uint32_t rx_count;
    volatile uint32_t rx_tick;
    volatile int16_t  rpm;
    volatile uint8_t  temp;
} Motor_t;

void    Motor_Init(Motor_t *m, const Motor_Config_t *cfg);
int16_t Motor_Task1ms(Motor_t *m, const Motor_Input_t *in);
void    Motor_Reset(Motor_t *m);
void    Motor_OnFeedback(Motor_t *m, const uint8_t *data);
bool    Motor_IsOnline(const Motor_t *m);
bool    Motor_IsOvertemp(const Motor_t *m);
int16_t Motor_GetRpm(const Motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
