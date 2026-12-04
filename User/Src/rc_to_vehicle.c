/**
 * rc_to_vehicle.c — 遥控 -> 车体命令
 *
 * 链路判定、解锁（行驶开关 + 三轴回中 + 四轮就绪）、死区、斜坡。
 */
#include "rc_to_vehicle.h"
#include "remote_control.h"
#include "vehicle_config.h"

#define RC_VEH_DT_S     0.001f

static float    s_vx;
static float    s_vy;
static float    s_w;
static uint8_t  s_seq;
static uint16_t s_seq_ms;

/* sequence 多久不变就判链路卡死 */
static uint8_t link_fresh(void)
{
    if (g_rc.sequence != s_seq)
    {
        s_seq    = g_rc.sequence;
        s_seq_ms = 0U;
    }
    else if (s_seq_ms < VEH_LINK_TIMEOUT_MS)
    {
        s_seq_ms++;
    }

    return (s_seq_ms < VEH_LINK_TIMEOUT_MS) ? 1U : 0U;
}

static int16_t abs_i16(int16_t v)
{
    return (v < 0) ? (int16_t)(-v) : v;
}

/* 摇杆 -> -1..+1，死区内为 0 */
static float axis_to_unit(int16_t v)
{
    float k;

    if (abs_i16(v) <= VEH_DEADZONE) { return 0.0f; }

    k = (float)(abs_i16(v) - VEH_DEADZONE) / (1000.0f - (float)VEH_DEADZONE);
    if (k > 1.0f) { k = 1.0f; }

    return (v > 0) ? k : -k;
}

static float slew(float cur, float target, float step)
{
    if (target > (cur + step)) { return cur + step; }
    if (target < (cur - step)) { return cur - step; }
    return target;
}

static uint8_t sticks_centered(int16_t vx, int16_t vy, int16_t w)
{
    return ((abs_i16(vx) <= VEH_DEADZONE) &&
            (abs_i16(vy) <= VEH_DEADZONE) &&
            (abs_i16(w)  <= VEH_DEADZONE)) ? 1U : 0U;
}

void RcToVehicle_Init(void)
{
    s_vx     = 0.0f;
    s_vy     = 0.0f;
    s_w      = 0.0f;
    s_seq    = 0U;
    s_seq_ms = 0U;

    g_vehicle_link  = 0U;
    g_vehicle_armed = 0U;
}

void RcToVehicle_Task1ms(Vehicle_Cmd_t *cmd)
{
    int16_t ax = g_rc.axes[VEH_AXIS_VX];
    int16_t ay = g_rc.axes[VEH_AXIS_VY];
    int16_t aw = g_rc.axes[VEH_AXIS_W];

    uint8_t fresh = link_fresh();
    uint8_t link  = ((g_rc.enabled    != 0U) &&
                     (g_rc.link_valid != 0U) &&
                     (g_rc.stopped    == 0U) &&
                     (fresh          != 0U)) ? 1U : 0U;

    uint8_t sw = (g_rc.sliders[VEH_ARM_SLIDER] >= (uint16_t)VEH_ARM_LEVEL) ? 1U : 0U;

    g_vehicle_link = link;

    /* 解锁：链路 + 开关 + 四轮就绪 + 三轴回中 */
    if ((link == 0U) || (sw == 0U) || (g_vehicle_drive_ok == 0U))
    {
        g_vehicle_armed = 0U;
    }
#if (VEH_REQUIRE_CENTER != 0)
    else if ((g_vehicle_armed == 0U) && (sticks_centered(ax, ay, aw) != 0U))
    {
        g_vehicle_armed = 1U;
    }
#else
    else if (g_vehicle_armed == 0U)
    {
        g_vehicle_armed = 1U;
    }
#endif

    if (g_vehicle_armed == 0U)
    {
        s_vx = 0.0f;
        s_vy = 0.0f;
        s_w  = 0.0f;

        cmd->enable = 0U;
        cmd->vx     = 0.0f;
        cmd->vy     = 0.0f;
        cmd->w      = 0.0f;
        return;
    }

    s_vx = slew(s_vx,  axis_to_unit(ax) * (float)VEH_VX_SIGN,
                VEH_TRANSLATE_SLEW * RC_VEH_DT_S);
    s_vy = slew(s_vy, -axis_to_unit(ay) * (float)VEH_VY_SIGN,
                VEH_TRANSLATE_SLEW * RC_VEH_DT_S);
    s_w  = slew(s_w,  -axis_to_unit(aw) * (float)VEH_W_SIGN,
                VEH_YAW_SLEW * RC_VEH_DT_S);

    cmd->enable = 1U;
    cmd->vx     = s_vx;
    cmd->vy     = s_vy;
    cmd->w      = s_w;
}
