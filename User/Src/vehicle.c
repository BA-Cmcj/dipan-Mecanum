/**
 * vehicle.c — 车体顶层：把"遥控转接层"和"电机转接层"串起来
 *
 *   g_rc --> rc_to_vehicle --> Vehicle_Cmd_t --> vehicle_to_motor --> g_wheel_* --> motors.c
 *
 * 本文件只做调度、就绪判定和监视量，具体换算在转接文件里。
 */
#include "vehicle.h"
#include "rc_to_vehicle.h"
#include "vehicle_to_motor.h"
#include "motors.h"

volatile uint8_t g_vehicle_rc_enable = 1U;

volatile uint8_t g_vehicle_link     = 0U;
volatile uint8_t g_vehicle_armed    = 0U;
volatile uint8_t g_vehicle_drive_ok = 0U;
volatile uint8_t g_vehicle_enable   = 0U;
volatile float   g_vehicle_vx       = 0.0f;
volatile float   g_vehicle_vy       = 0.0f;
volatile float   g_vehicle_w        = 0.0f;

static Vehicle_Cmd_t s_cmd;

void Vehicle_Init(void)
{
    s_cmd.enable = 0U;
    s_cmd.vx     = 0.0f;
    s_cmd.vy     = 0.0f;
    s_cmd.w      = 0.0f;

    RcToVehicle_Init();
    VehicleToMotor_Init();

    g_vehicle_drive_ok = 0U;
    g_vehicle_enable   = 0U;
    g_vehicle_vx       = 0.0f;
    g_vehicle_vy       = 0.0f;
    g_vehicle_w        = 0.0f;
}

void Vehicle_Task1ms(void)
{
    /* 四轮就绪：全在线 + 无过温。缺一轮/过温就禁止使能，必须重新解锁。
     * 放在手动模式判断之前，手动调试时也能看到这个状态。 */
    g_vehicle_drive_ok = ((Motors_AllOnline() != 0U) &&
                          (g_wheel_overtemp_count == 0U)) ? 1U : 0U;

    /* 手动调试：本层不碰 g_wheel_*，用 Live Watch 直接改电机目标 */
    if (g_vehicle_rc_enable == 0U)
    {
        g_vehicle_link   = 0U;
        g_vehicle_armed  = 0U;
        g_vehicle_enable = 0U;
        return;
    }

    RcToVehicle_Task1ms(&s_cmd);

    g_vehicle_enable = s_cmd.enable;
    g_vehicle_vx     = s_cmd.vx;
    g_vehicle_vy     = s_cmd.vy;
    g_vehicle_w      = s_cmd.w;

    VehicleToMotor_Task1ms(&s_cmd);
}
