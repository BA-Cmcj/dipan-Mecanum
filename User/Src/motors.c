/**
 * motors.c — 四颗 M3508 的实例、CAN 收发、g_wheel_* 监视变量
 *
 * 1ms 顺序（main.c 每毫秒调一次 Motors_Task1ms）：
 *   ID1..ID4 各算一拍 -> 拼成 0x200 一帧（4 槽）发出 -> 刷 g_wheel_*
 *   每 100ms 查一次 bus-off
 *
 * 收：一个中断按 ID 分发（0x201..0x204 -> ID1..ID4）。
 * 算法全在 motor.c，本文件只管"用哪套参数、发哪个帧、给哪些变量看"。
 */
#include "motors.h"
#include "fdcan.h"          /* hfdcan1 + stm32h7xx_hal.h */

#include <stddef.h>         /* NULL */

/* ==========================================================================
 * CAN 身份（DJI C620 固定协议）
 * ========================================================================== */
#define M3508_TX_ID             0x200U      /* 4 槽：ID1..ID4，每槽 2 字节 */
#define M3508_RX_ID_FIRST       0x201U      /* ID1 的反馈 */
#define M3508_RX_ID_LAST        0x204U      /* ID4 的反馈 */

/** bus-off 检查周期（ms） */
#define BUSOFF_CHECK_MS         100U

/* ==========================================================================
 * 编译期检查（只防参数填错）
 * ========================================================================== */
#if (WHEEL_COUNT != 4)
#error "0x200 一帧只有 4 个槽位，WHEEL_COUNT 必须是 4"
#endif

#if (M3508_OUT_LIMIT > 16384)
#error "M3508_OUT_LIMIT 不能超过协议上限 16384"
#endif

#if (M3508_MAX_RPM > 20000)
#error "M3508_MAX_RPM 明显超范围，检查一下"
#endif

/* ==========================================================================
 * 输入（车体层 vehicle_to_motor.c 每 1ms 写）
 * ========================================================================== */
volatile uint8_t g_wheel_run                          = 0U;
volatile int16_t g_wheel_target_rpm[WHEEL_COUNT]      = {0, 0, 0, 0};

/* ==========================================================================
 * 监视（只写不读，volatile 防止被优化掉）
 * ========================================================================== */
volatile int16_t  g_wheel_rpm[WHEEL_COUNT]            = {0, 0, 0, 0};
volatile int16_t  g_wheel_rpm_target[WHEEL_COUNT]     = {0, 0, 0, 0};
volatile int16_t  g_wheel_rpm_error[WHEEL_COUNT]      = {0, 0, 0, 0};
volatile int16_t  g_wheel_cmd[WHEEL_COUNT]            = {0, 0, 0, 0};
volatile int16_t  g_wheel_current[WHEEL_COUNT]        = {0, 0, 0, 0};
volatile uint8_t  g_wheel_temp[WHEEL_COUNT]           = {0U, 0U, 0U, 0U};
volatile uint8_t  g_wheel_online[WHEEL_COUNT]         = {0U, 0U, 0U, 0U};
volatile uint8_t  g_wheel_overtemp[WHEEL_COUNT]       = {0U, 0U, 0U, 0U};
volatile uint8_t  g_wheel_state[WHEEL_COUNT]          = {0U, 0U, 0U, 0U};
volatile float    g_wheel_i_speed[WHEEL_COUNT]        = {0.0f, 0.0f, 0.0f, 0.0f};
volatile uint32_t g_wheel_rx_count[WHEEL_COUNT]       = {0U, 0U, 0U, 0U};
volatile uint8_t  g_wheel_online_count                = 0U;
volatile uint8_t  g_wheel_overtemp_count              = 0U;

volatile uint32_t g_can_rx_total   = 0U;
volatile uint32_t g_can_rx_unknown = 0U;
volatile uint32_t g_can_tx_fail    = 0U;
volatile uint32_t g_can_busoff_cnt = 0U;
volatile uint32_t g_can_last_rx_id = 0U;

/* ==========================================================================
 * 四颗轮子的参数（数值全部来自 motors.h 的参数区）
 * ========================================================================== */
static const Motor_Config_t s_cfg_wheel =
{
    .out_limit     = M3508_OUT_LIMIT,
    .ff_gain       = M3508_FF_GAIN,
    .speed_kp      = M3508_SPEED_KP,
    .speed_ki      = M3508_SPEED_KI,
    .speed_kd      = M3508_SPEED_KD,
    .speed_i_band  = M3508_SPEED_I_BAND,
    .max_rpm       = M3508_MAX_RPM,
};

/* ==========================================================================
 * 运行状态
 * ========================================================================== */
static Motor_t  s_wheel[WHEEL_COUNT];
static uint32_t s_tick = 0U;    /* 只管 bus-off 检查周期 */

/* ==========================================================================
 * 发送：0x200 一帧 8 字节 = 4 个槽位，ID1..ID4 依次占 2 字节
 * ========================================================================== */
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

    /* 三道检查：外设没初始化 / 没 Start 或 bus-off / 发送 FIFO 满 */
    if (hfdcan1.Instance == NULL)                             { g_can_tx_fail++; return; }
    if (HAL_FDCAN_GetState(&hfdcan1) != HAL_FDCAN_STATE_BUSY) { g_can_tx_fail++; return; }
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)         { g_can_tx_fail++; return; }

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, data) != HAL_OK)
    {
        g_can_tx_fail++;
    }
}

/** 四颗轮子的目标拼成一帧 0x200 */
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

/* ==========================================================================
 * 接收：中断里按 ID 分发
 *  ⚠️ 全工程只有这一个 HAL_FDCAN_RxFifo0Callback 定义
 * ========================================================================== */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[8];

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) { return; }
    if (hfdcan->Instance != hfdcan1.Instance)               { return; }

    /* 一次可能来了多帧，循环取空 */
    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, data) == HAL_OK)
    {
        g_can_rx_total++;
        g_can_last_rx_id = rx.Identifier;

        if (rx.IdType != FDCAN_STANDARD_ID)
        {
            g_can_rx_unknown++;
        }
        else if ((rx.Identifier >= M3508_RX_ID_FIRST) &&
                 (rx.Identifier <= M3508_RX_ID_LAST))
        {
            uint8_t idx = (uint8_t)(rx.Identifier - M3508_RX_ID_FIRST);

            Motor_OnFeedback(&s_wheel[idx], data);
        }
        else
        {
            g_can_rx_unknown++;
        }
    }
}

/* ==========================================================================
 * bus-off 恢复（拔一次 CAN 线就会进 bus-off）
 * ========================================================================== */
static void CanRecoverBusOff(void)
{
    if (hfdcan1.Instance == NULL)                     { return; }
    if ((hfdcan1.Instance->PSR & FDCAN_PSR_BO) == 0U) { return; }

    (void)HAL_FDCAN_Stop(&hfdcan1);
    (void)HAL_FDCAN_Start(&hfdcan1);
    g_can_busoff_cnt++;
}

/* ==========================================================================
 * 监视变量
 * ========================================================================== */
static void wheel_watch(uint8_t i)
{
    g_wheel_rpm[i]         = Motor_GetRpm(&s_wheel[i]);
    g_wheel_rpm_target[i]  = (int16_t)s_wheel[i].target_rpm;
    g_wheel_rpm_error[i]   = s_wheel[i].rpm_error;
    g_wheel_cmd[i]         = s_wheel[i].cmd;
    g_wheel_current[i]     = s_wheel[i].current;
    g_wheel_temp[i]        = s_wheel[i].temp;
    g_wheel_online[i]      = Motor_IsOnline(&s_wheel[i]) ? 1U : 0U;
    g_wheel_overtemp[i]    = Motor_IsOvertemp(&s_wheel[i]) ? 1U : 0U;
    g_wheel_state[i]       = (uint8_t)s_wheel[i].state;
    g_wheel_i_speed[i]     = s_wheel[i].pid_speed.integral;
    g_wheel_rx_count[i]    = s_wheel[i].rx_count;
}

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

void Motors_Init(void)
{
    FDCAN_FilterTypeDef filter = {0};
    uint8_t i;

    /* 1) 滤波器全通过：中断里本来就按 ID 分发，精准筛选要改 CubeMX 生成的文件 */
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000U;
    filter.FilterID2    = 0x000U;
    (void)HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);

    /* 2) 远程帧丢弃（DJI 只用数据帧） */
    (void)HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    /* 3) 打开 RxFifo0 新消息中断 */
    (void)HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U);

    /* 4) 四颗电机 */
    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        Motor_Init(&s_wheel[i], &s_cfg_wheel);
    }

    /* 5) 清输入 / 监视 / 总线计数（上电默认停） */
    g_wheel_run = 0U;
    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        g_wheel_target_rpm[i] = 0;
        g_wheel_rpm[i]        = 0;
        g_wheel_rpm_target[i] = 0;
        g_wheel_rpm_error[i]  = 0;
        g_wheel_cmd[i]        = 0;
        g_wheel_current[i]    = 0;
        g_wheel_temp[i]       = 0U;
        g_wheel_online[i]     = 0U;
        g_wheel_overtemp[i]   = 0U;
        g_wheel_state[i]      = (uint8_t)MOTOR_STATE_IDLE;
        g_wheel_i_speed[i]    = 0.0f;
        g_wheel_rx_count[i]   = 0U;
    }
    g_wheel_online_count   = 0U;
    g_wheel_overtemp_count = 0U;

    s_tick           = 0U;
    g_can_rx_total   = 0U;
    g_can_rx_unknown = 0U;
    g_can_tx_fail    = 0U;
    g_can_busoff_cnt = 0U;
    g_can_last_rx_id = 0U;
}

void Motors_Task1ms(void)
{
    int16_t cmd[WHEEL_COUNT];
    uint8_t i;
    uint8_t online = 0U;
    uint8_t hot    = 0U;

    s_tick++;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        Motor_Input_t in;

        in.run        = g_wheel_run;
        in.target_rpm = g_wheel_target_rpm[i];

        cmd[i] = Motor_Task1ms(&s_wheel[i], &in);

        wheel_watch(i);

        if (g_wheel_online[i]   != 0U) { online++; }
        if (g_wheel_overtemp[i] != 0U) { hot++; }
    }

    g_wheel_online_count   = online;
    g_wheel_overtemp_count = hot;

    CanSendWheels(cmd);

    if ((s_tick % BUSOFF_CHECK_MS) == 0U)
    {
        CanRecoverBusOff();
    }
}

void Motors_StopAll(void)
{
    uint8_t  i;
    int16_t  zero[WHEEL_COUNT] = {0, 0, 0, 0};

    g_wheel_run = 0U;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        g_wheel_target_rpm[i] = 0;
        Motor_Reset(&s_wheel[i]);
    }

    /* 主循环不再跑、等不到下一拍，所以立刻发一帧 0 */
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
