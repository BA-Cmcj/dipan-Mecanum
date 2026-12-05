/**
 * vehicle.c — 车体控制：遥控 -> 车体命令 -> 四轮目标
 *
 * 每 1ms 一拍：
 *   g_rc -> [取值/符号/死区/行驶开关] -> 车体命令 -> [逆解/归一化/斜坡] -> g_wheel_*
 *
 * 遥控这一段只做信息转递，不重复做链路/在线/回中判定：
 *   - 掉线/急停由 remote_control 驱动判（300 ms 没新帧就清 enabled）；
 *   - 轮子离线由 m3508 层自己输出 0。
 * 参数全在 vehicle_config.h。
 */
#include "vehicle.h"
#include "remote_control.h"
#include "wheel_drive.h"
#include "vehicle_config.h"

#define VEHICLE_DT_S        0.001f      /* 控制周期（s），1 kHz */

/* 车体命令：+vx 前进、+vy 左移、+w 逆时针（左转），单位 -1..+1 */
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

static float         s_target_rpm[WHEEL_COUNT];  /* 斜坡后的四轮目标（rpm） */
static Vehicle_Cmd_t s_command;                  /* 本拍车体命令 */

/** 浮点绝对值 */
static float abs_float(float value)
{
    return (value < 0.0f) ? -value : value;
}

/** 摇杆原始值（±1000）-> -1..+1；死区内当 0（遥控器回中会有零点漂移） */
static float axis_to_unit(int16_t raw_axis)
{
    if ((raw_axis >= -VEH_DEADZONE) && (raw_axis <= VEH_DEADZONE)) { return 0.0f; }

    return (float)raw_axis / 1000.0f;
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
 * 只做信息转递：取轴值、按符号转成车体命令，行驶开关决定使能。
 * 链路/掉线判定在 remote_control 驱动里（超时自动清 enabled）。
 */
static void remote_to_command(const volatile RC_State_t *rc, Vehicle_Cmd_t *command)
{
    uint8_t drive_switch = (rc->sliders[VEH_ARM_SLIDER] >= (uint16_t)VEH_ARM_LEVEL) ? 1U : 0U;

    command->enable = ((rc->enabled != 0U) && (drive_switch != 0U)) ? 1U : 0U;
    command->vx     = axis_to_unit(rc->axes[VEH_AXIS_VX]) * (float)VEH_VX_SIGN;
    command->vy     = -axis_to_unit(rc->axes[VEH_AXIS_VY]) * (float)VEH_VY_SIGN;
    command->w      = -axis_to_unit(rc->axes[VEH_AXIS_W]) * (float)VEH_W_SIGN;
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

    /* 未使能：立即断，不走斜坡 */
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

/** 上电初始化：车体命令和四轮目标清零 */
void Vehicle_Init(void)
{
    s_command.enable = 0U;
    s_command.vx     = 0.0f;
    s_command.vy     = 0.0f;
    s_command.w      = 0.0f;

    stop_wheels();
}

/** 1ms：遥控转车体命令 -> 车体命令转四轮目标 */
void Vehicle_Task1ms(void)
{
    remote_to_command(&g_rc, &s_command);
    command_to_wheels(&s_command);
}
