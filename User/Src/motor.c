/**
 * motor.c — 单颗 M3508 的闭环算法
 *
 * 每 1ms 调一次 Motor_Task1ms()：
 *   1) run 0->1 / 1->0 只在跳变那一拍清状态、清 PID
 *   2) 掉线（100ms 没反馈）、过温 -> 输出 0
 *   3) 速度模式：目标转速 -> 前馈 + 转速 PI -> 输出（电流）
 *   4) 每拍刷新监视量（误差、转速），motors.c 搬到 g_wheel_* 数组
 */
#include "motor.h"

/* ==========================================================================
 * 小工具
 * ========================================================================== */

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

/* ==========================================================================
 * 1. 启停锁存：run 0 -> 1 / 1 -> 0 只在跳变那一拍做事
 * ========================================================================== */

static void latch_run(Motor_t *m, const Motor_Input_t *in)
{
    if (in->run != 0U)
    {
        if (m->running) { return; }

        m->running         = true;
        m->state           = MOTOR_STATE_SPEED;
        m->target_rpm      = 0.0f;
        m->cmd             = 0;
        m->last_target_rpm = 0;

        PID_Reset(&m->pid_speed);
    }
    else if (m->running)
    {
        m->running    = false;
        m->state      = MOTOR_STATE_IDLE;
        m->target_rpm = 0.0f;
        m->cmd        = 0;

        PID_Reset(&m->pid_speed);
    }
}

/* ==========================================================================
 * 2. 过温锁：85℃ 置位、75℃ 以下复位（回差，防止在阈值上反复开关）
 * ========================================================================== */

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

/* ==========================================================================
 * 3. 转速环：目标 rpm -> 输出（前馈 + PI）
 * ========================================================================== */

static int32_t speed_control(Motor_t *m, float target_rpm)
{
    float err = target_rpm - (float)m->rpm;
    float ff;
    float fb;

    /* 目标下调/换向：误差已经反号，积分却还在往原方向推 —— 清掉积分，
     * 让 P 立刻刹车；否则会带着旧偏置冲过头，再慢慢爬回来。 */
    if ((absf(err) > MOTOR_SPEED_I_CLEAR_RPM) &&
        ((err * m->pid_speed.integral) < 0.0f))
    {
        PID_Reset(&m->pid_speed);
    }

    ff = target_rpm * m->cfg->ff_gain;
    fb = PID_Calc(&m->pid_speed, err, (float)m->rpm, MOTOR_CTRL_DT_S);

    return clamp_out(ff + fb, m->cfg->out_limit);
}

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

void Motor_Init(Motor_t *m, const Motor_Config_t *cfg)
{
    m->cfg = cfg;

    PID_Init(&m->pid_speed, cfg->speed_kp, cfg->speed_ki, cfg->speed_kd,
             (float)cfg->out_limit, cfg->speed_i_band);

    m->running         = false;
    m->state           = MOTOR_STATE_IDLE;
    m->target_rpm      = 0.0f;
    m->cmd             = 0;
    m->last_target_rpm = 0;
    m->rpm_error       = 0;
    m->overtemp        = false;

    m->tick      = 0U;
    m->rx_count  = 0U;
    m->rx_tick   = 0U;
    m->rpm       = 0;
    m->current   = 0;
    m->temp      = 0U;
}

int16_t Motor_Task1ms(Motor_t *m, const Motor_Input_t *in)
{
    m->tick++;

    latch_run(m, in);
    update_overtemp(m);

    if (m->overtemp)
    {
        /* 过温：不输出，清 PID；温度降下来后按 run 的状态自然恢复 */
        m->target_rpm = 0.0f;
        m->cmd        = 0;
        m->rpm_error  = 0;
        m->state      = MOTOR_STATE_IDLE;

        PID_Reset(&m->pid_speed);
        return 0;
    }

    if ((!m->running) || (!Motor_IsOnline(m)))
    {
        /* 停机 / 掉线：不输出，清 PID（掉线恢复后从干净状态起步） */
        m->target_rpm = 0.0f;
        m->cmd        = 0;
        m->rpm_error  = 0;
        m->state      = MOTOR_STATE_IDLE;

        PID_Reset(&m->pid_speed);
        return 0;
    }

    {
        int16_t target = clamp_rpm((int32_t)in->target_rpm, m->cfg->max_rpm);

        /* 换向（目标过零）：清转速环积分，别让旧积分顶着往反方向冲 */
        if (((target > 0) && (m->last_target_rpm < 0)) ||
            ((target < 0) && (m->last_target_rpm > 0)))
        {
            PID_Reset(&m->pid_speed);
        }

        m->last_target_rpm = target;
        m->target_rpm      = (float)target;
        m->cmd             = (int16_t)speed_control(m, m->target_rpm);
        m->state           = MOTOR_STATE_SPEED;
        m->rpm_error       = (int16_t)(m->target_rpm - (float)Motor_GetRpm(m));
    }

    return m->cmd;
}

void Motor_Reset(Motor_t *m)
{
    m->running         = false;
    m->state           = MOTOR_STATE_IDLE;
    m->target_rpm      = 0.0f;
    m->cmd             = 0;
    m->rpm_error       = 0;

    PID_Reset(&m->pid_speed);
}

void Motor_OnFeedback(Motor_t *m, const uint8_t *data)
{
    /* C620 反馈：0-1 角度、2-3 转速、4-5 实际电流、6 温度。速度模式只用转速/温度 */
    m->rpm     = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
    m->current = (int16_t)(((uint16_t)data[4] << 8) | (uint16_t)data[5]);
    m->temp    = data[6];

    m->rx_count++;
    m->rx_tick = m->tick;
}

bool Motor_IsOnline(const Motor_t *m)
{
    /* 一帧都没收到不能算在线：否则上电前 100ms 会拿"转速 0"去闭环 */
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
