/**
 * motor.c — 单颗 M3508 速度环
 */
#include "motor.h"

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static int16_t clamp_rpm(int32_t rpm, int16_t max_rpm)
{
    if (rpm > (int32_t)max_rpm)  { return max_rpm; }
    if (rpm < -(int32_t)max_rpm) { return (int16_t)(-(int32_t)max_rpm); }
    return (int16_t)rpm;
}

static int32_t clamp_out(float u, int16_t limit)
{
    if (u > (float)limit)  { return (int32_t)limit; }
    if (u < -(float)limit) { return -(int32_t)limit; }
    return (int32_t)u;
}

/* run 0->1 / 1->0 只在跳变那一拍清 PID */
static void latch_run(Motor_t *m, const Motor_Input_t *in)
{
    if (in->run != 0U)
    {
        if (m->running) { return; }

        m->running         = true;
        m->last_target_rpm = 0;
        PID_Reset(&m->pid_speed);
    }
    else if (m->running)
    {
        m->running = false;
        PID_Reset(&m->pid_speed);
    }
}

/* 85℃ 置位、75℃ 以下复位（回差防抖） */
static void update_overtemp(Motor_t *m)
{
    if (m->temp >= (uint8_t)MOTOR_TEMP_CUT_C)
    {
        m->overtemp = true;
    }
    else if (m->temp <= (uint8_t)MOTOR_TEMP_RESUME_C)
    {
        m->overtemp = false;
    }
}

static int32_t speed_control(Motor_t *m, float target_rpm)
{
    float err = target_rpm - (float)m->rpm;
    float ff;
    float fb;

    /* 已过冲/换向：清积分，交给 P 刹车 */
    if ((absf(err) > MOTOR_SPEED_I_CLEAR_RPM) &&
        ((err * m->pid_speed.integral) < 0.0f))
    {
        PID_Reset(&m->pid_speed);
    }

    ff = target_rpm * m->cfg->ff_gain;
    fb = PID_Calc(&m->pid_speed, err, (float)m->rpm, MOTOR_CTRL_DT_S);

    return clamp_out(ff + fb, m->cfg->out_limit);
}

void Motor_Init(Motor_t *m, const Motor_Config_t *cfg)
{
    m->cfg = cfg;

    PID_Init(&m->pid_speed, cfg->speed_kp, cfg->speed_ki, cfg->speed_kd,
             (float)cfg->out_limit, cfg->speed_i_band);

    m->running         = false;
    m->last_target_rpm = 0;
    m->overtemp        = false;

    m->tick     = 0U;
    m->rx_count = 0U;
    m->rx_tick  = 0U;
    m->rpm      = 0;
    m->temp     = 0U;
}

int16_t Motor_Task1ms(Motor_t *m, const Motor_Input_t *in)
{
    int16_t target;

    m->tick++;

    latch_run(m, in);
    update_overtemp(m);

    if (m->overtemp || !m->running || !Motor_IsOnline(m))
    {
        PID_Reset(&m->pid_speed);
        return 0;
    }

    target = clamp_rpm((int32_t)in->target_rpm, m->cfg->max_rpm);

    /* 换向清积分，避免旧积分顶着往反方向冲 */
    if (((target > 0) && (m->last_target_rpm < 0)) ||
        ((target < 0) && (m->last_target_rpm > 0)))
    {
        PID_Reset(&m->pid_speed);
    }

    m->last_target_rpm = target;

    return (int16_t)speed_control(m, (float)target);
}

void Motor_Reset(Motor_t *m)
{
    m->running         = false;
    m->last_target_rpm = 0;

    PID_Reset(&m->pid_speed);
}

void Motor_OnFeedback(Motor_t *m, const uint8_t *data)
{
    /* C620 反馈：2-3 转速、6 温度（角度/电流不用） */
    m->rpm  = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
    m->temp = data[6];

    m->rx_count++;
    m->rx_tick = m->tick;
}

bool Motor_IsOnline(const Motor_t *m)
{
    /* 没收到过帧不算在线，避免上电前拿 0 去闭环 */
    return (m->rx_count != 0U) &&
           ((m->tick - m->rx_tick) <= (uint32_t)MOTOR_RX_TIMEOUT_MS);
}

bool Motor_IsOvertemp(const Motor_t *m)
{
    return m->overtemp;
}

int16_t Motor_GetRpm(const Motor_t *m)
{
    if (!Motor_IsOnline(m)) { return 0; }
    return m->rpm;
}
