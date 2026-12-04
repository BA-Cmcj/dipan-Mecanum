/**
 * motors.c — 四颗 M3508 的 CAN 收发与调度
 */
#include "motors.h"
#include "fdcan.h"          /* hfdcan1 + HAL */

#include <stddef.h>

/* DJI C620：0x200 控制（4 槽），0x201..0x204 反馈 */
#define M3508_TX_ID             0x200U
#define M3508_RX_ID_FIRST       0x201U
#define M3508_RX_ID_LAST        0x204U

#define BUSOFF_CHECK_MS         100U

#if (WHEEL_COUNT != 4)
#error "0x200 一帧只有 4 个槽位"
#endif

#if (M3508_OUT_LIMIT > 16384)
#error "M3508_OUT_LIMIT 不能超过协议上限 16384"
#endif

/* 输入（车体层写） */
volatile uint8_t g_wheel_run                     = 0U;
volatile int16_t g_wheel_target_rpm[WHEEL_COUNT] = {0, 0, 0, 0};

/* 监视：四轮转速 + 安全状态 */
volatile int16_t g_wheel_rpm[WHEEL_COUNT]       = {0, 0, 0, 0};
volatile uint8_t g_wheel_online[WHEEL_COUNT]    = {0U, 0U, 0U, 0U};
volatile uint8_t g_wheel_overtemp[WHEEL_COUNT]  = {0U, 0U, 0U, 0U};

static const Motor_Config_t s_cfg_wheel =
{
    .out_limit    = M3508_OUT_LIMIT,
    .ff_gain      = M3508_FF_GAIN,
    .speed_kp     = M3508_SPEED_KP,
    .speed_ki     = M3508_SPEED_KI,
    .speed_kd     = M3508_SPEED_KD,
    .speed_i_band = M3508_SPEED_I_BAND,
    .max_rpm      = M3508_MAX_RPM,
};

static Motor_t  s_wheel[WHEEL_COUNT];
static uint32_t s_tick = 0U;

static void CanSend(uint32_t std_id, const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef tx;

    tx.Identifier          = std_id;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0U;

    /* 未初始化 / 未 Start 或 bus-off / FIFO 满：这一拍不发 */
    if (hfdcan1.Instance == NULL)                             { return; }
    if (HAL_FDCAN_GetState(&hfdcan1) != HAL_FDCAN_STATE_BUSY) { return; }
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)         { return; }

    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, data);
}

/* 四轮目标拼一帧 0x200 */
static void CanSendWheels(const int16_t cmd[WHEEL_COUNT])
{
    uint8_t data[8];
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        uint16_t raw = (uint16_t)cmd[i];

        data[2U * i]      = (uint8_t)(raw >> 8);
        data[2U * i + 1U] = (uint8_t)(raw & 0x00FFU);
    }

    CanSend(M3508_TX_ID, data);
}

/** 全工程唯一的 FDCAN 接收回调，按 ID 分发到四颗电机 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[8];

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) { return; }
    if (hfdcan->Instance != hfdcan1.Instance)               { return; }

    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, data) == HAL_OK)
    {
        if (rx.IdType != FDCAN_STANDARD_ID) { continue; }
        if ((rx.Identifier < M3508_RX_ID_FIRST) ||
            (rx.Identifier > M3508_RX_ID_LAST)) { continue; }

        Motor_OnFeedback(&s_wheel[rx.Identifier - M3508_RX_ID_FIRST], data);
    }
}

/* 拔一次 CAN 线会进 bus-off，定期重启一次 */
static void CanRecoverBusOff(void)
{
    if (hfdcan1.Instance == NULL)                     { return; }
    if ((hfdcan1.Instance->PSR & FDCAN_PSR_BO) == 0U) { return; }

    (void)HAL_FDCAN_Stop(&hfdcan1);
    (void)HAL_FDCAN_Start(&hfdcan1);
}

static void wheel_watch(uint8_t i)
{
    g_wheel_rpm[i]      = Motor_GetRpm(&s_wheel[i]);
    g_wheel_online[i]   = Motor_IsOnline(&s_wheel[i]) ? 1U : 0U;
    g_wheel_overtemp[i] = Motor_IsOvertemp(&s_wheel[i]) ? 1U : 0U;
}

void Motors_Init(void)
{
    FDCAN_FilterTypeDef filter = {0};
    uint8_t i;

    /* 滤波全通过，中断里按 ID 分发 */
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000U;
    filter.FilterID2    = 0x000U;
    (void)HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);

    /* 只收数据帧 */
    (void)HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    (void)HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U);

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        Motor_Init(&s_wheel[i], &s_cfg_wheel);
    }

    g_wheel_run = 0U;
    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        g_wheel_target_rpm[i] = 0;
        g_wheel_rpm[i]        = 0;
        g_wheel_online[i]     = 0U;
        g_wheel_overtemp[i]   = 0U;
    }

    s_tick = 0U;
}

void Motors_Task1ms(void)
{
    int16_t cmd[WHEEL_COUNT];
    uint8_t i;

    s_tick++;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        Motor_Input_t in;

        in.run        = g_wheel_run;
        in.target_rpm = g_wheel_target_rpm[i];

        cmd[i] = Motor_Task1ms(&s_wheel[i], &in);
        wheel_watch(i);
    }

    CanSendWheels(cmd);

    if ((s_tick % BUSOFF_CHECK_MS) == 0U)
    {
        CanRecoverBusOff();
    }
}

void Motors_StopAll(void)
{
    uint8_t i;
    int16_t zero[WHEEL_COUNT] = {0, 0, 0, 0};

    g_wheel_run = 0U;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        g_wheel_target_rpm[i] = 0;
        Motor_Reset(&s_wheel[i]);
    }

    /* 主循环不再跑，立刻补一帧 0 */
    CanSendWheels(zero);
}

uint8_t Motors_AllOnline(void)
{
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        if (!Motor_IsOnline(&s_wheel[i])) { return 0U; }
    }

    return 1U;
}

uint8_t Motors_AnyOvertemp(void)
{
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        if (Motor_IsOvertemp(&s_wheel[i])) { return 1U; }
    }

    return 0U;
}
