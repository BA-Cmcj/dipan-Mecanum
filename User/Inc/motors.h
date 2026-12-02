/**
 * motors.h — 四颗 M3508 + C620 的实例、CAN 收发、g_wheel_* 监视变量
 *
 * 轮序（= C620 电调 ID = 反馈帧 ID）：
 *   ID1 右后 RR (0x201)
 *   ID2 右前 FR (0x202)
 *   ID3 左前 FL (0x203)
 *   ID4 左后 RL (0x204)
 *
 * 控制帧：0x200，一帧 8 字节 = 4 个槽位，ID1..ID4 依次占 2 字节。
 * 四颗轮子一帧发完，四颗的反馈各占一帧。
 *
 * 数据流：
 *   车体层（vehicle_to_motor.c）-> g_wheel_run / g_wheel_target_rpm[4]
 *   -> Motors_Task1ms() -> motor.c 算输出 -> 0x200 一帧 -> g_wheel_* 监视
 *
 * ⚠️ M3508 输出单位是电流：±16384 = ±20A，软件限幅 13000 ≈ ±15.9A。
 */
#ifndef __MOTORS_H
#define __MOTORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "motor.h"

/* 轮子数量（改车先改这里 + motors.c 的 CAN 表） */
#define WHEEL_COUNT             4

/* ==========================================================================
 *  M3508 + C620 参数（四颗轮子共用一套）
 *
 *  这一版按"带负载的四轮底盘"重新整定（理论值，实车还要人工微调）：
 *
 *   - 原来 3.5 / 8 是空载台架参数：比例项太软，轮子吃了负载后稳态掉速大，
 *     积分要好几秒才把静差补回来，200~700 rpm 段会"踩了油门不跟脚"。
 *
 *   - Kp 3.5 -> 6.0：把"掉 1 rpm 给多少电流"提高约 1.7 倍。稳态掉速 ≈ 负载电流/Kp，
 *     同样负载下瞬时掉速约为原来的 58%；同时交叉频率仍在 1kHz 采样 + 50ms 级
 *     机械时间常数的稳定区内（历史经验：20 会抖，6 不会）。
 *
 *   - Ki 8 -> 25：积分时间常数 Ti = Kp/Ki 从 0.44s 缩到 0.24s，负载/静摩擦造成的
 *     静差补得更快；积分上限 = out_limit/Ki 自动放大，不影响抗饱和。
 *
 *   - Kd 仍为 0：转速反馈是整数 rpm、1kHz 采样，微分会把量化噪声放大。
 *
 *   - 输出限幅、积分分离带不放松（安全底线）；积分分离带 2000 rpm 覆盖
 *     本工程 200~700 rpm 的全段，负载恒定，积分始终在带内工作。
 * ========================================================================== */

#define M3508_OUT_LIMIT         13000       /* 电流限幅（协议上限 16384） */
#define M3508_FF_GAIN           0.0f        /* 前馈：负载未知，先交给 PI */

#define M3508_SPEED_KP          6.0f
#define M3508_SPEED_KI          25.0f
#define M3508_SPEED_KD          0.0f
#define M3508_SPEED_I_BAND      2000.0f     /* 积分分离带（转子 rpm） */

#define M3508_MAX_RPM           9300        /* 转子空载最高转速（目标硬限幅） */

/* ==========================================================================
 *  Live Watch 变量
 *
 *  输入（车体层每 1ms 写；手动调试模式下也可以手改）：
 *      g_wheel_run             1 = 四颗都允许输出
 *      g_wheel_target_rpm[i]   目标（转子 rpm，正负 = 方向）
 *
 *  监视（每 1ms 刷新，只读）：
 *      g_wheel_rpm[i]          实测转速（掉线时 0）
 *      g_wheel_rpm_target[i]   当前有效目标
 *      g_wheel_rpm_error[i]    目标 - 实测
 *      g_wheel_cmd[i]          本拍输出（电流计数）
 *      g_wheel_current[i]      反馈电流原始值
 *      g_wheel_temp[i]         温度 ℃
 *      g_wheel_online[i]       1 = 该轮反馈正常
 *      g_wheel_overtemp[i]     1 = 该轮触发 85℃ 过温保护
 *      g_wheel_state[i]        0 停 / 1 速度模式
 *      g_wheel_i_speed[i]      转速环积分
 *      g_wheel_rx_count[i]     收到的反馈帧数（正常每秒约 +1000）
 *      g_wheel_online_count    在线轮数（4 = 全在）
 *      g_wheel_overtemp_count  过温轮数
 *
 *  总线：
 *      g_can_rx_total / g_can_rx_unknown / g_can_tx_fail
 *      g_can_busoff_cnt / g_can_last_rx_id
 * ========================================================================== */

/* 输入 */
extern volatile uint8_t  g_wheel_run;
extern volatile int16_t  g_wheel_target_rpm[WHEEL_COUNT];

/* 监视 */
extern volatile int16_t  g_wheel_rpm[WHEEL_COUNT];
extern volatile int16_t  g_wheel_rpm_target[WHEEL_COUNT];
extern volatile int16_t  g_wheel_rpm_error[WHEEL_COUNT];
extern volatile int16_t  g_wheel_cmd[WHEEL_COUNT];
extern volatile int16_t  g_wheel_current[WHEEL_COUNT];
extern volatile uint8_t  g_wheel_temp[WHEEL_COUNT];
extern volatile uint8_t  g_wheel_online[WHEEL_COUNT];
extern volatile uint8_t  g_wheel_overtemp[WHEEL_COUNT];
extern volatile uint8_t  g_wheel_state[WHEEL_COUNT];
extern volatile float    g_wheel_i_speed[WHEEL_COUNT];
extern volatile uint32_t g_wheel_rx_count[WHEEL_COUNT];
extern volatile uint8_t  g_wheel_online_count;
extern volatile uint8_t  g_wheel_overtemp_count;

extern volatile uint32_t g_can_rx_total;
extern volatile uint32_t g_can_rx_unknown;
extern volatile uint32_t g_can_tx_fail;
extern volatile uint32_t g_can_busoff_cnt;
extern volatile uint32_t g_can_last_rx_id;

/* ==========================================================================
 *  接口（main.c 只用这几个）
 * ========================================================================== */

/** 初始化：CAN 滤波器 + 接收中断 + 四颗电机的 PID。
 *  **必须在 HAL_FDCAN_Start() 之前调用**（全局滤波只允许 READY 状态）。 */
void Motors_Init(void);

/** 1ms 任务：四颗电机各算一拍 -> 拼一帧 0x200 发出 -> 刷新 g_wheel_* */
void Motors_Task1ms(void);

/** 急停：四颗电机指令清零、清 PID，并立刻发一帧 0 */
void Motors_StopAll(void);

/** 四颗轮子是否全部在线（车体层用它做"缺轮不使能"） */
uint8_t Motors_AllOnline(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTORS_H */
