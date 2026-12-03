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
#include "vehicle_config.h"     /* 调参入口：M3508 的 PID / 限幅也在这里 */

/* 轮子数量（改车先改这里 + motors.c 的 CAN 表） */
#define WHEEL_COUNT             4

/* ==========================================================================
 *  M3508 + C620 参数：全部在 vehicle_config.h 的第 1 节
 *  （Kp / Ki / Kd / I_BAND / OUT_LIMIT / FF_GAIN / MAX_RPM）
 *
 *  为什么不放这里：转速范围、PID、斜坡常常要一起调，放在一个文件里
 *  才不会"改完这头忘了那头"。本文件只保留结构体和监视变量。
 * ========================================================================== */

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
