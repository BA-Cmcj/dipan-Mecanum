/**
 * vehicle_to_motor.c — 车体命令 -> 四轮目标（麦克纳姆逆解）
 *
 * 轮序 0..3 = ID1..ID4（RR/FR/FL/RL），k = VEH_YAW_GAIN：
 *   RR = vx - vy + k·w     FR = vx + vy + k·w
 *   FL = vx - vy - k·w     RL = vx + vy - k·w
 */
#include "vehicle_to_motor.h"
#include "motors.h"
#include "motor.h"
#include "vehicle_config.h"

/* 安装方向，顺序 = ID1..ID4 */
static const float s_wheel_sign[WHEEL_COUNT] =
{
    (float)VEH_WHEEL_SIGN_ID1,
    (float)VEH_WHEEL_SIGN_ID2,
    (float)VEH_WHEEL_SIGN_ID3,
    (float)VEH_WHEEL_SIGN_ID4
};

static float s_rpm[WHEEL_COUNT];    /* 斜坡后的目标 */

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static float slew(float cur, float target, float step)
{
    if (target > (cur + step)) { return cur + step; }
    if (target < (cur - step)) { return cur - step; }
    return target;
}

static void mecanum_ik(float vx, float vy, float w, float u[WHEEL_COUNT])
{
    const float k = VEH_YAW_GAIN;

    u[0] = vx - vy + k * w;     /* RR */
    u[1] = vx + vy + k * w;     /* FR */
    u[2] = vx - vy - k * w;     /* FL */
    u[3] = vx + vy - k * w;     /* RL */
}

/* 安全停车：目标清零、斜坡清零（重新动起来不会跳回旧值） */
static void stop_all(void)
{
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        s_rpm[i]              = 0.0f;
        g_wheel_target_rpm[i] = 0;
    }

    g_wheel_run = 0U;
}

void VehicleToMotor_Init(void)
{
    stop_all();
}

void VehicleToMotor_Task1ms(const Vehicle_Cmd_t *cmd)
{
    float   u[WHEEL_COUNT];
    float   desired[WHEEL_COUNT];
    float   u_max = 0.0f;
    float   step_up   = VEH_RPM_ACCEL * 0.001f;
    float   step_down = VEH_RPM_DECEL * 0.001f;
    uint8_t i;
    uint8_t moving = 0U;

    /* 未解锁/急停：立即断，不走斜坡 */
    if (cmd->enable == 0U)
    {
        stop_all();
        return;
    }

    mecanum_ik(cmd->vx, cmd->vy, cmd->w, u);

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        float a = absf(u[i]);

        if (a > u_max) { u_max = a; }
    }

    if (u_max < 1.0e-4f)
    {
        /* 松杆：交给下面的减速斜坡收 */
        for (i = 0U; i < WHEEL_COUNT; i++) { desired[i] = 0.0f; }
    }
    else
    {
        /* 刚出死区 -> MIN，满杆 -> MAX；合成方向超过 1 时按 1 计 */
        float demand  = (u_max > 1.0f) ? 1.0f : u_max;
        float rpm_mag = (float)VEH_RPM_MIN +
                        ((float)VEH_RPM_MAX - (float)VEH_RPM_MIN) * demand;

        for (i = 0U; i < WHEEL_COUNT; i++)
        {
            desired[i] = (u[i] / u_max) * rpm_mag * s_wheel_sign[i];
        }
    }

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        /* 加速用 ACCEL；减速/换向用 DECEL（停车缓收，不猛刹） */
        float step = (absf(desired[i]) > absf(s_rpm[i])) ? step_up : step_down;

        if ((desired[i] * s_rpm[i]) < 0.0f) { step = step_down; }

        s_rpm[i] = slew(s_rpm[i], desired[i], step);

        if (absf(s_rpm[i]) < 0.5f) { s_rpm[i] = 0.0f; }

        g_wheel_target_rpm[i] = (int16_t)clampf(s_rpm[i],
                                                -(float)VEH_RPM_MAX,
                                                (float)VEH_RPM_MAX);

        if (s_rpm[i] != 0.0f) { moving = 1U; }
    }

    /* 收干净才放开电机；还在收就保持 run=1，让速度环按斜坡减速 */
    g_wheel_run = moving;
}
