/**
 * vehicle_to_motor.c — 车体命令 -> 四轮目标（麦克纳姆逆解）
 *
 * 车体坐标：+vx 前进、+vy 左移、+w 逆时针（左转）
 * 轮序：0 = 右后 RR(ID1) / 1 = 右前 FR(ID2) / 2 = 左前 FL(ID3) / 3 = 左后 RL(ID4)
 *
 * X 型逆解（辊子轴线从上看成 X，标准 45° 轮）：
 *   RR = vx - vy + k·w
 *   FR = vx + vy + k·w
 *   FL = vx - vy - k·w
 *   RL = vx + vy - k·w
 * 自查：+w（左转）-> 右侧 RR/FR 正、左侧 FL/RL 负；+vy（左移）->
 *       FR/RL 正、RR/FL 负 —— 和实车约定一致。
 *
 * 只写电机工程的 g_* 目标，不直接碰 CAN / PID。
 */
#include "vehicle_to_motor.h"
#include "motors.h"
#include "motor.h"
#include "vehicle_config.h"

/* 轮子安装方向（vehicle_config.h 里给，顺序 = ID1..ID4） */
static const float s_wheel_sign[WHEEL_COUNT] =
{
    (float)VEH_WHEEL_SIGN_ID1,
    (float)VEH_WHEEL_SIGN_ID2,
    (float)VEH_WHEEL_SIGN_ID3,
    (float)VEH_WHEEL_SIGN_ID4
};

static float s_rpm[WHEEL_COUNT];    /* 斜坡后的轮速目标（转子 rpm） */

/* ==========================================================================
 * 工具
 * ========================================================================== */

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

/** 逆解：车体速度 -> 4 个轮子的归一化转速（单位与 vx/vy/w 同量纲）
 *  标准 X 装法：从上看辊子轴成 X、从下看接触面成 O，同一套装法。 */
static void mecanum_ik(float vx, float vy, float w, float u[WHEEL_COUNT])
{
    const float k = VEH_YAW_GAIN;

    u[0] = vx - vy + k * w;     /* 右后 RR (ID1) */
    u[1] = vx + vy + k * w;     /* 右前 FR (ID2) */
    u[2] = vx - vy - k * w;     /* 左前 FL (ID3) */
    u[3] = vx + vy - k * w;     /* 左后 RL (ID4) */
}

/** 安全停车：四轮 run=0、目标 0、斜坡清零（重新动起来不会跳回旧值） */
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

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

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

    /* 未解锁 / 急停：立即断（安全线，不走斜坡） */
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
        /* 松杆：目标置 0，交给下面的减速斜坡慢慢收（不瞬间切、不反向） */
        for (i = 0U; i < WHEEL_COUNT; i++) { desired[i] = 0.0f; }
    }
    else
    {
        /* 刚出死区 -> MIN，满杆 -> MAX；合成方向超过 1 时按 1 计，比例不变 */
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
        /* 加速用 ACCEL；减速或换向（过零）用 DECEL —— 停车缓收，不猛刹 */
        float step = (absf(desired[i]) > absf(s_rpm[i])) ? step_up : step_down;

        if ((desired[i] * s_rpm[i]) < 0.0f) { step = step_down; }

        s_rpm[i] = slew(s_rpm[i], desired[i], step);

        /* 收到 0 附近直接归零，避免在 0 附近来回抖 */
        if (absf(s_rpm[i]) < 0.5f) { s_rpm[i] = 0.0f; }

        g_wheel_target_rpm[i] = (int16_t)clampf(s_rpm[i],
                                                -(float)VEH_RPM_MAX,
                                                (float)VEH_RPM_MAX);

        if (s_rpm[i] != 0.0f) { moving = 1U; }
    }

    /* 收干净了才放开电机；还在收就保持 run=1，让速度环按斜坡减速 */
    g_wheel_run = moving;
}
