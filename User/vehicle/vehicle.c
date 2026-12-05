/**
 * vehicle.c — 车体控制：遥控 -> 车体命令 -> 四轮目标
 *
 * 每 1ms 一拍：
 *   g_rc -> [链路/解锁/死区/斜坡] -> 车体命令 -> [逆解/归一化/斜坡] -> g_wheel_*
 * 只碰车体层，电机执行（CAN + 速度环）在 wheel_drive.c，参数全在 vehicle_config.h。
 */
#include "vehicle.h"
#include "remote_control.h"
#include "wheel_drive.h"
#include "vehicle_config.h"

#define VEHICLE_DT_S        0.001f      /* 控制周期（s），1 kHz */

/* ============ 监视（Live Watch 用，逻辑也读其中 drive_ok） ============ */

volatile uint8_t g_vehicle_link     = 0U;
volatile uint8_t g_vehicle_armed    = 0U;
volatile uint8_t g_vehicle_drive_ok = 0U;
volatile uint8_t g_vehicle_enable   = 0U;

/* ============ 内部状态 ============ */

/* 车体命令：+vx 前进、+vy 左移、+w 逆时针（左转），单位化到 -1..+1 */
typedef struct
{
    uint8_t enable;     /* 1 = 允许驱动 */
    float   vx;
    float   vy;
    float   w;
} Vehicle_Cmd_t;

/* 轮子安装方向，顺序 = ID1..ID4（取 -1 的轮子接线反） */
static const float s_wheel_sign[WHEEL_COUNT] =
{
    (float)VEH_WHEEL_SIGN_ID1,
    (float)VEH_WHEEL_SIGN_ID2,
    (float)VEH_WHEEL_SIGN_ID3,
    (float)VEH_WHEEL_SIGN_ID4
};

static float    s_target_rpm[WHEEL_COUNT];  /* 斜坡后的四轮目标（rpm） */
static float    s_vx;                       /* 遥控斜坡后的车体命令 */
static float    s_vy;
static float    s_w;
static uint8_t  s_last_sequence;            /* 上一帧遥控序号（判断链） */
static uint16_t s_sequence_age_ms;          /* 序号多久没变（ms） */
static uint8_t  s_armed;                    /* 是否已解锁 */
static Vehicle_Cmd_t s_command;             /* 本拍车体命令 */

/* ============ 小工具 ============ */

/** 浮点绝对值 */
static float abs_float(float value)
{
    return (value < 0.0f) ? -value : value;
}

/** 整数（摇杆值）绝对值 */
static int16_t abs_i16(int16_t value)
{
    return (value < 0) ? (int16_t)(-value) : value;
}

/** 摇杆原始值（±1000）-> 归一化 -1..+1，死区内为 0 */
static float axis_to_normalized(int16_t raw_axis)
{
    float ratio;

    if (abs_i16(raw_axis) <= VEH_DEADZONE) { return 0.0f; }

    ratio = (float)(abs_i16(raw_axis) - VEH_DEADZONE) / (1000.0f - (float)VEH_DEADZONE);
    if (ratio > 1.0f) { ratio = 1.0f; }

    return (raw_axis > 0) ? ratio : -ratio;
}

/** 单步斜坡：每拍最多变化 max_step */
static float ramp_toward(float current, float target, float max_step)
{
    if (target > (current + max_step)) { return current + max_step; }
    if (target < (current - max_step)) { return current - max_step; }
    return target;
}

/** 安全停车：四轮目标清 0 并放开电机（不走斜坡） */
static void stop_wheels(void)
{
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        s_target_rpm[i]       = 0.0f;
        g_wheel_target_rpm[i] = 0;
    }

    g_wheel_run = 0U;
}

/* ============ 遥控 -> 车体命令 ============ */

/**
 * 链路判定 + 解锁 + 死区 + 斜坡。
 * 未解锁/断链/急停时车体命令全 0（并清内部斜坡），解锁后才输出摇杆量。
 */
static void remote_to_command(const volatile RC_State_t *rc, Vehicle_Cmd_t *command)
{
    int16_t axis_vx = rc->axes[VEH_AXIS_VX];
    int16_t axis_vy = rc->axes[VEH_AXIS_VY];
    int16_t axis_w  = rc->axes[VEH_AXIS_W];

    uint8_t link_ok;
    uint8_t drive_switch;
    uint8_t sticks_centered;

    /* 链路卡死判定：sequence 超过 VEH_LINK_TIMEOUT_MS 不刷新就算断链 */
    if (rc->sequence != s_last_sequence)
    {
        s_last_sequence   = rc->sequence;
        s_sequence_age_ms = 0U;
    }
    else if (s_sequence_age_ms < VEH_LINK_TIMEOUT_MS)
    {
        s_sequence_age_ms++;
    }

    link_ok = ((rc->enabled    != 0U) &&
               (rc->link_valid != 0U) &&
               (rc->stopped    == 0U) &&
               (s_sequence_age_ms < VEH_LINK_TIMEOUT_MS)) ? 1U : 0U;

    drive_switch = (rc->sliders[VEH_ARM_SLIDER] >= (uint16_t)VEH_ARM_LEVEL) ? 1U : 0U;

    g_vehicle_link = link_ok;

    sticks_centered = ((abs_i16(axis_vx) <= VEH_DEADZONE) &&
                       (abs_i16(axis_vy) <= VEH_DEADZONE) &&
                       (abs_i16(axis_w)  <= VEH_DEADZONE)) ? 1U : 0U;

    /* 解锁：链路 + 行驶开关 + 四轮在线 + 三轴回中。
       任一条件断开立即上锁，重新满足（含回中）才允许再解锁。
       想要"不回中也能解锁"，去掉 sticks_centered 条件即可。 */
    if ((link_ok == 0U) || (drive_switch == 0U) || (g_vehicle_drive_ok == 0U))
    {
        s_armed = 0U;
    }
    else if ((s_armed == 0U) && (sticks_centered != 0U))
    {
        s_armed = 1U;
    }

    g_vehicle_armed = s_armed;

    if (s_armed == 0U)
    {
        s_vx = 0.0f;
        s_vy = 0.0f;
        s_w  = 0.0f;

        command->enable = 0U;
        command->vx     = 0.0f;
        command->vy     = 0.0f;
        command->w      = 0.0f;
        return;
    }

    s_vx = ramp_toward(s_vx, axis_to_normalized(axis_vx) * (float)VEH_VX_SIGN,
                       VEH_TRANSLATE_SLEW * VEHICLE_DT_S);
    s_vy = ramp_toward(s_vy, -axis_to_normalized(axis_vy) * (float)VEH_VY_SIGN,
                       VEH_TRANSLATE_SLEW * VEHICLE_DT_S);
    s_w  = ramp_toward(s_w, -axis_to_normalized(axis_w) * (float)VEH_W_SIGN,
                       VEH_YAW_SLEW * VEHICLE_DT_S);

    command->enable = 1U;
    command->vx     = s_vx;
    command->vy     = s_vy;
    command->w      = s_w;
}

/* ============ 车体命令 -> 四轮目标 ============ */

/**
 * 麦克纳姆逆解 + 归一化 + 加减速斜坡。
 * 最快轮取 MIN..MAX、其余按比例；收干净才放开电机（run 落 0）。
 */
static void command_to_wheels(const Vehicle_Cmd_t *command)
{
    float   wheel_ratio[WHEEL_COUNT];   /* 逆解结果（未归一化） */
    float   ratio_max = 0.0f;
    float   scale = 0.0f;
    float   ramp_step_up   = (float)VEH_RPM_ACCEL * VEHICLE_DT_S;  /* 每拍 rpm 增量 */
    float   ramp_step_down = (float)VEH_RPM_DECEL * VEHICLE_DT_S;
    uint8_t i;
    uint8_t moving = 0U;

    /* 未解锁/急停：立即断，不走斜坡 */
    if (command->enable == 0U)
    {
        stop_wheels();
        return;
    }

    /* 麦克纳姆逆解（右后、右前、左前、左后） */
    wheel_ratio[0] = command->vx - command->vy + (VEH_YAW_GAIN * command->w);
    wheel_ratio[1] = command->vx + command->vy + (VEH_YAW_GAIN * command->w);
    wheel_ratio[2] = command->vx - command->vy - (VEH_YAW_GAIN * command->w);
    wheel_ratio[3] = command->vx + command->vy - (VEH_YAW_GAIN * command->w);

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        if (abs_float(wheel_ratio[i]) > ratio_max) { ratio_max = abs_float(wheel_ratio[i]); }
    }

    /* 归一化再乘幅值：最快的轮子取 MIN..MAX，其余按比例。
       松杆时 ratio_max = 0 -> scale = 0，目标自然回 0。
       先归一化再乘幅值，限幅不会削掉四轮之间的比例（方向不变）。 */
    if (ratio_max > 1.0e-4f)
    {
        float demand = (ratio_max > 1.0f) ? 1.0f : ratio_max;    /* 杆量 0..1 */
        float speed_max = (float)VEH_RPM_MIN +
                          ((float)VEH_RPM_MAX - (float)VEH_RPM_MIN) * demand;

        scale = speed_max / ratio_max;
    }

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        float desired   = wheel_ratio[i] * scale * s_wheel_sign[i];
        float ramp_step = (abs_float(desired) > abs_float(s_target_rpm[i]))
                          ? ramp_step_up : ramp_step_down;

        /* 换向也按减速收，别一下反打 */
        if ((desired * s_target_rpm[i]) < 0.0f) { ramp_step = ramp_step_down; }

        /* 单步斜坡：每拍最多变化 ramp_step（rpm） */
        if (desired > (s_target_rpm[i] + ramp_step))      { s_target_rpm[i] += ramp_step; }
        else if (desired < (s_target_rpm[i] - ramp_step)) { s_target_rpm[i] -= ramp_step; }
        else                                              { s_target_rpm[i] = desired; }

        if (abs_float(s_target_rpm[i]) < 0.5f) { s_target_rpm[i] = 0.0f; }

        g_wheel_target_rpm[i] = (int16_t)s_target_rpm[i];
        if (s_target_rpm[i] != 0.0f) { moving = 1U; }
    }

    /* 收干净才放开电机；还在收就保持 run=1，让速度环按斜坡减速 */
    g_wheel_run = moving;
}

/* ============ 对外接口 ============ */

/** 上电初始化：命令/斜坡/解锁状态清零，四轮目标清零并放开电机 */
void Vehicle_Init(void)
{
    s_command.enable = 0U;
    s_command.vx     = 0.0f;
    s_command.vy     = 0.0f;
    s_command.w      = 0.0f;

    s_vx              = 0.0f;
    s_vy              = 0.0f;
    s_w               = 0.0f;
    s_armed           = 0U;
    s_last_sequence   = 0U;
    s_sequence_age_ms = 0U;

    stop_wheels();

    g_vehicle_link     = 0U;
    g_vehicle_armed    = 0U;
    g_vehicle_drive_ok = 0U;
    g_vehicle_enable   = 0U;
}

/** 1ms：四轮在线判定 -> 遥控转车体命令 -> 车体命令转四轮目标 */
void Vehicle_Task1ms(void)
{
    g_vehicle_drive_ok = WheelDrive_AllOnline();

    remote_to_command(&g_rc, &s_command);

    g_vehicle_enable = s_command.enable;

    command_to_wheels(&s_command);
}
