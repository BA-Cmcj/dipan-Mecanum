/**
 * vehicle.c — 车体层调度
 *
 *   g_rc -> rc_to_vehicle -> Vehicle_Cmd_t -> vehicle_to_motor -> g_wheel_*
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
}

void Vehicle_Task1ms(void)
{
    /* 四轮就绪：全在线 + 无过温；不满足则禁止使能，需重新解锁 */
    g_vehicle_drive_ok = ((Motors_AllOnline() != 0U) &&
                          (Motors_AnyOvertemp() == 0U)) ? 1U : 0U;

    /* 手动调试：本层不碰 g_wheel_*，直接改电机目标 */
    if (g_vehicle_rc_enable == 0U)
    {
        g_vehicle_link   = 0U;
        g_vehicle_armed  = 0U;
        g_vehicle_enable = 0U;
        return;
    }

    RcToVehicle_Task1ms(&s_cmd);

    g_vehicle_enable = s_cmd.enable;

    VehicleToMotor_Task1ms(&s_cmd);
}
