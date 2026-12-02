/**
 * motor.h — 单颗 M3508 的转速闭环（C620 电流控制）
 *
 * 本工程只有一种电机、一种模式：
 *   速度模式：目标转子 rpm -> 前馈 + 转速 PI -> 电流指令（-out_limit ~ +out_limit）
 *
 * 保护（本文件里的三条）：
 *   1) 反馈超过 MOTOR_RX_TIMEOUT_MS 没来 -> 输出 0；
 *   2) 输出硬限幅由 cfg->out_limit 给（C620 协议上限 16384）；
 *   3) 电机温度 >= MOTOR_TEMP_CUT_C -> 输出 0，降到 MOTOR_TEMP_RESUME_C 以下才恢复。
 *
 * run=0 时谁清目标、发帧顺序，由调用者（motors.c）负责。
 */
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "pid.h"

/* ---------- 控制周期 / 掉线判定 ---------- */

#define MOTOR_CTRL_DT_S         0.001f          /* 1 kHz */
#define MOTOR_RX_TIMEOUT_MS     100U            /* 反馈超时（ms） */

/* 转速环"反号清积分"的门槛（rpm）：
 * 目标下调/换向时，误差超过这个门限、积分却还在推原方向，就把积分清掉，
 * 让 P 先刹车；稳态的小误差不动积分（否则会失去静差补偿）。 */
#define MOTOR_SPEED_I_CLEAR_RPM 50.0f

/* 温度保护（℃）：到 CUT 立即切输出，降到 RESUME 以下才允许恢复（10℃ 回差防抖） */
#define MOTOR_TEMP_CUT_C        85U
#define MOTOR_TEMP_RESUME_C     75U

/* ---------- 状态（Live Watch 里看到的就是这个数字） ---------- */

typedef enum
{
    MOTOR_STATE_IDLE  = 0,      /* 停止 / 掉线 / 过温 */
    MOTOR_STATE_SPEED = 1       /* 速度模式运行 */
} Motor_State_t;

/* ---------- 每颗电机一份：参数（编译期常量，motors.c 里填） ---------- */

typedef struct
{
    int16_t  out_limit;         /* 输出限幅（电流计数，C620 协议上限 16384） */
    float    ff_gain;           /* 前馈：1 rpm 需要多少输出 */
    float    speed_kp;
    float    speed_ki;
    float    speed_kd;
    float    speed_i_band;      /* 转速环积分分离带（rpm） */
    int16_t  max_rpm;           /* 目标转速限幅（转子 rpm） */
} Motor_Config_t;

/* ---------- 每颗电机一份：本拍输入（motors.c 从 g_wheel_* 填） ---------- */

typedef struct
{
    uint8_t run;                /* 1 = 运行，0 = 停止（急停/未解锁） */
    int16_t target_rpm;         /* 目标转速（转子 rpm，正负 = 方向） */
} Motor_Input_t;

/* ---------- 每颗电机一份：运行状态 ---------- */

typedef struct
{
    const Motor_Config_t *cfg;

    PID_t         pid_speed;

    bool          running;      /* run 的锁存值 */
    Motor_State_t state;
    float         target_rpm;   /* 本拍有效转速目标 */
    int16_t       cmd;          /* 本拍输出 */
    int16_t       last_target_rpm;
    int16_t       rpm_error;    /* 目标 - 实测 */
    bool          overtemp;     /* 过温锁（带回差） */

    /* 中断写、主循环读，必须 volatile */
    volatile uint32_t tick;     /* 1ms 计数 */
    volatile uint32_t rx_count; /* 收到的反馈帧数 */
    volatile uint32_t rx_tick;  /* 最近一帧的 tick */
    volatile int16_t  rpm;      /* 实测转速 rpm */
    volatile int16_t  current;  /* 反馈电流原始值 */
    volatile uint8_t  temp;     /* 温度 ℃ */
} Motor_t;

/* ---------- 接口 ---------- */

/** 初始化：记住参数、初始化 PID、清状态。上电调一次 */
void Motor_Init(Motor_t *m, const Motor_Config_t *cfg);

/** 1ms 任务：启停锁存 -> 算一拍 -> 返回输出（停机/掉线/过温时返回 0） */
int16_t Motor_Task1ms(Motor_t *m, const Motor_Input_t *in);

/** 停机：清状态、清 PID（不发 CAN，调用者负责发 0） */
void Motor_Reset(Motor_t *m);

/** 反馈帧解析（在 CAN 接收中断里调用） */
void Motor_OnFeedback(Motor_t *m, const uint8_t *data);

/** 反馈是否正常：收到过帧，且最近 100ms 内收到过 */
bool Motor_IsOnline(const Motor_t *m);

/** 过温锁是否生效（85℃ 置位，75℃ 以下复位） */
bool Motor_IsOvertemp(const Motor_t *m);

/** 实测转速 rpm（掉线时返回 0） */
int16_t Motor_GetRpm(const Motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
