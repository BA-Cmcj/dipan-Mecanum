/**
 * wheel_drive.c — 四颗 M3508 的 CAN 收发与调度
 */
#include "wheel_drive.h"
#include "fdcan.h"          /* hfdcan1 + HAL */

/* DJI C620：0x200 控制（4 槽），0x201..0x204 反馈 */
#define M3508_TX_ID             0x200U
#define M3508_RX_ID_FIRST       0x201U
#define M3508_RX_ID_LAST        0x204U

#define CAN_BUSOFF_CHECK_MS     100U

/* 输入（车体层写） */
volatile uint8_t g_wheel_run                     = 0U;
volatile int16_t g_wheel_target_rpm[WHEEL_COUNT] = {0, 0, 0, 0};

/* 监视 */
volatile int16_t g_wheel_rpm[WHEEL_COUNT]    = {0, 0, 0, 0};
volatile uint8_t g_wheel_online[WHEEL_COUNT] = {0U, 0U, 0U, 0U};

static const M3508_Config_t s_wheel_config =
{
    .kp            = M3508_SPEED_KP,
    .ki            = M3508_SPEED_KI,
    .kd            = M3508_SPEED_KD,
    .integral_band = M3508_SPEED_I_BAND,
};

static M3508_t  s_wheels[WHEEL_COUNT];
static uint32_t s_tick = 0U;

/** 四轮电流指令拼成一帧 0x200 发出 */
static void send_wheel_frame(const int16_t current[WHEEL_COUNT])
{
    FDCAN_TxHeaderTypeDef header;
    uint8_t data[8];
    uint8_t i;

    header.Identifier          = M3508_TX_ID;
    header.IdType              = FDCAN_STANDARD_ID;
    header.TxFrameType         = FDCAN_DATA_FRAME;
    header.DataLength          = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch       = FDCAN_BRS_OFF;
    header.FDFormat            = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    header.MessageMarker       = 0U;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        uint16_t raw = (uint16_t)current[i];

        data[2U * i]      = (uint8_t)(raw >> 8);
        data[2U * i + 1U] = (uint8_t)(raw & 0x00FFU);
    }

    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
}

/** 全工程唯一的 FDCAN 接收回调：按 ID 分发到四颗电机（中断里跑） */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t data[8];

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) { return; }
    if (hfdcan->Instance != hfdcan1.Instance)               { return; }

    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, data) == HAL_OK)
    {
        if (rx_header.IdType != FDCAN_STANDARD_ID) { continue; }
        if ((rx_header.Identifier < M3508_RX_ID_FIRST) ||
            (rx_header.Identifier > M3508_RX_ID_LAST)) { continue; }

        M3508_OnFeedback(&s_wheels[rx_header.Identifier - M3508_RX_ID_FIRST], data);
    }
}

/** 初始化：配滤波 + 开接收中断 + 初始化四颗电机，必须在 HAL_FDCAN_Start() 之前 */
void WheelDrive_Init(void)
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
        M3508_Init(&s_wheels[i], &s_wheel_config);
    }

    g_wheel_run = 0U;
    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        g_wheel_target_rpm[i] = 0;
        g_wheel_rpm[i]        = 0;
        g_wheel_online[i]     = 0U;
    }

    s_tick = 0U;
}

/** 1ms 任务：四轮各算一拍 -> 一帧 0x200 发出 -> 刷新监视 -> 定期救 bus-off */
void WheelDrive_Task1ms(void)
{
    int16_t current[WHEEL_COUNT];
    uint8_t i;

    s_tick++;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        current[i] = M3508_Task1ms(&s_wheels[i], g_wheel_run, g_wheel_target_rpm[i]);

        g_wheel_rpm[i]    = M3508_GetRpm(&s_wheels[i]);
        g_wheel_online[i] = M3508_IsOnline(&s_wheels[i]) ? 1U : 0U;
    }

    send_wheel_frame(current);

    /* 拔 CAN 线会进 bus-off，每 100 ms 试着重启一次总线 */
    if (((s_tick % CAN_BUSOFF_CHECK_MS) == 0U) &&
        ((hfdcan1.Instance->PSR & FDCAN_PSR_BO) != 0U))
    {
        (void)HAL_FDCAN_Stop(&hfdcan1);
        (void)HAL_FDCAN_Start(&hfdcan1);
    }
}

/** 急停：清目标、复位四颗电机，并立刻补发一帧 0 */
void WheelDrive_StopAll(void)
{
    static const int16_t zero_current[WHEEL_COUNT] = {0, 0, 0, 0};
    uint8_t i;

    g_wheel_run = 0U;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        g_wheel_target_rpm[i] = 0;
        M3508_Reset(&s_wheels[i]);
    }

    /* 主循环不再跑，立刻补一帧 0 */
    send_wheel_frame(zero_current);
}

/** 四轮是否全部在线（缺轮不使能） */
uint8_t WheelDrive_AllOnline(void)
{
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        if (!M3508_IsOnline(&s_wheels[i])) { return 0U; }
    }

    return 1U;
}
