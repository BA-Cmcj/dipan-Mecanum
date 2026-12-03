/**
 * sim_main.c — 四轮麦克纳姆底盘 PC 回归（不用板子、不用电机）
 *
 * 跑的是固件里同一套：
 *   motor/motors/pid（电机工程） + remote_control（遥控工程） + vehicle 转接层
 * FDCAN 和电机用桩/一阶模型代替（4 颗轮子，数据全从 g_wheel_* 走）。
 *
 * 覆盖：上电不自启 / 解锁条件 / 前进 / 平移 / 原地转 / 死区与斜坡 /
 *       行驶开关 / 断链急停 / 反馈超时（缺轮全停）/ 链路卡死 /
 *       遥控帧解析 / 手动调试 / 过温保护 / 转速限幅 / 松杆停车（缓收不过冲）。
 *
 * 退出码 0 = 全部通过。
 */
#include <stdio.h>
#include <string.h>

#include "vehicle.h"
#include "vehicle_config.h"
#include "motors.h"
#include "remote_control.h"
#include "fdcan.h"

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);

/* ==========================================================================
 * 断言
 * ========================================================================== */
static int g_fail = 0;

#define CHECK(cond)                                                         \
    do {                                                                    \
        if (!(cond)) {                                                      \
            printf("  FAIL: %s (line %d)\n", #cond, __LINE__);              \
            g_fail++;                                                       \
        }                                                                   \
    } while (0)

#define CHECK_NEAR(value, target, tol)                                      \
    do {                                                                    \
        float _v = (float)(value);                                          \
        float _t = (float)(target);                                         \
        if (!((_v >= (_t - (tol))) && (_v <= (_t + (tol))))) {              \
            printf("  FAIL: %s = %.2f，期望 %.2f ± %.2f (line %d)\n",       \
                   #value, _v, _t, (float)(tol), __LINE__);                 \
            g_fail++;                                                       \
        }                                                                   \
    } while (0)

/* 车体层会给每颗轮子的目标乘安装符号（VEH_WHEEL_SIGN_IDx）。
 * 测试的期望值也按同一套符号算，换轮子/换线只改 vehicle_config.h，不用改测试。 */
static const int s_wheel_sign[WHEEL_COUNT] =
{
    VEH_WHEEL_SIGN_ID1, VEH_WHEEL_SIGN_ID2,
    VEH_WHEEL_SIGN_ID3, VEH_WHEEL_SIGN_ID4
};

/* ==========================================================================
 * FDCAN 桩
 * ========================================================================== */
static FDCAN_TypeDef s_regs;
FDCAN_HandleTypeDef hfdcan1 = { &s_regs, HAL_FDCAN_STATE_BUSY };

#define RXQ_SIZE 8
static struct { uint32_t id; uint8_t d[8]; } s_rxq[RXQ_SIZE];
static int s_rx_head = 0;
static int s_rx_tail = 0;

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f)
{
    (void)h; (void)f;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t ns, uint32_t ne,
                                               uint32_t rs, uint32_t re)
{
    (void)h; (void)ns; (void)ne; (void)rs; (void)re;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t its, uint32_t idx)
{
    (void)h; (void)its; (void)idx;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetState(FDCAN_HandleTypeDef *h)            { return h->State; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h)  { (void)h; return 3U; }

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                                                const FDCAN_TxHeaderTypeDef *tx, const uint8_t *d)
{
    (void)h; (void)tx; (void)d;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t loc,
                                         FDCAN_RxHeaderTypeDef *rx, uint8_t *d)
{
    (void)h; (void)loc;

    if (s_rx_tail == s_rx_head) { return 1; }

    rx->Identifier = s_rxq[s_rx_tail].id;
    rx->IdType     = FDCAN_STANDARD_ID;
    memcpy(d, s_rxq[s_rx_tail].d, 8);

    s_rx_tail = (s_rx_tail + 1) % RXQ_SIZE;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h)  { (void)h; return HAL_OK; }

/* ==========================================================================
 * 电机模型：4 颗 3508，一阶惯性（带负载的底盘：τ ≈ 0.2s，增益 2 rpm/计数）
 * ========================================================================== */
typedef struct
{
    float rpm;
    float gain;     /* 稳态 rpm = 输出 / gain */
} Plant_t;

static Plant_t s_plant[WHEEL_COUNT] =
{
    { 0.0f, 2.0f }, { 0.0f, 2.0f }, { 0.0f, 2.0f }, { 0.0f, 2.0f }
};

static uint8_t s_feed_mask = 0x0FU;     /* 置 0 的位 = 停发该轮反馈（测掉线） */
static uint8_t s_temp[WHEEL_COUNT] = { 40U, 40U, 40U, 40U };
static int     s_stream = 1;            /* 0 = sequence 不再变化（测链路卡死） */

static void plant_step(Plant_t *p, int16_t cmd)
{
    float target = (float)cmd / p->gain;

    p->rpm += (target - p->rpm) * 0.005f;   /* τ = 200ms */
}

static void rx_push(uint32_t id, const uint8_t *d)
{
    int next = (s_rx_head + 1) % RXQ_SIZE;

    if (next == s_rx_tail) { return; }

    s_rxq[s_rx_head].id = id;
    memcpy(s_rxq[s_rx_head].d, d, 8);
    s_rx_head = next;
}

static void feedback(uint32_t id, float rpm, uint8_t temp)
{
    uint8_t  d[8] = {0};
    uint16_t ru   = (uint16_t)(int16_t)rpm;

    d[2] = (uint8_t)(ru >> 8);
    d[3] = (uint8_t)(ru & 0xFF);
    d[6] = temp;

    rx_push(id, d);
}

static void feed_back(void)
{
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        if ((s_feed_mask & (1U << i)) != 0U)
        {
            feedback(0x201U + (uint32_t)i, s_plant[i].rpm, s_temp[i]);
        }
    }

    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
}

/** 跑 n 个 1ms 周期 */
static void step(int n)
{
    int i;
    int k;

    for (k = 0; k < n; k++)
    {
        if ((s_stream != 0) && (g_rc.link_valid != 0U)) { g_rc.sequence++; }

        Vehicle_Task1ms();
        Motors_Task1ms();

        for (i = 0; i < WHEEL_COUNT; i++)
        {
            plant_step(&s_plant[i], g_wheel_cmd[i]);
        }

        feed_back();
    }
}

/* ==========================================================================
 * 遥控输入桩
 * ========================================================================== */
static void rc_set(int16_t lx, int16_t ly, int16_t rx, int16_t ry,
                   uint8_t enabled, uint8_t stopped)
{
    g_rc.axes[0]    = lx;
    g_rc.axes[1]    = ly;
    g_rc.axes[2]    = rx;
    g_rc.axes[3]    = ry;
    g_rc.enabled    = enabled;
    g_rc.stopped    = stopped;
    g_rc.link_valid = (enabled != 0U) ? 1U : 0U;
}

/** 行驶开关（滑块 1，0/1） */
static void rc_switch(uint8_t on)
{
    g_rc.sliders[VEH_ARM_SLIDER] = (on != 0U) ? (uint16_t)VEH_ARM_LEVEL : 0U;
}

/** 回中、开关关、断链、把车停下来 */
static void rest(void)
{
    rc_switch(0);
    rc_set(0, 0, 0, 0, 0, 0);
    step(300);
}

/* ==========================================================================
 * 遥控帧解析
 * ========================================================================== */
static uint16_t crc16(const uint8_t *p)
{
    uint16_t crc = 0xFFFFU;
    unsigned i, bit;

    for (i = 2U; i < 18U; i++)
    {
        crc ^= (uint16_t)p[i] << 8;

        for (bit = 0U; bit < 8U; bit++)
        {
            uint16_t next = (uint16_t)(crc << 1);

            crc = (uint16_t)(((crc & 0x8000U) != 0U) ? (uint16_t)(next ^ 0x1021U) : next);
        }
    }

    return crc;
}

static void rc_frame(int16_t lx, int16_t ly, int16_t rx, int16_t ry,
                     uint16_t slider0, uint8_t enabled)
{
    static uint8_t seq = 1;
    uint8_t  f[20] = {0};
    uint16_t crc;
    unsigned i;

    f[0] = 0xA5U;
    f[1] = 0x5AU;
    f[2] = 1U;              /* 协议版本 1：轴 int16 LE，滑块 2 路 16 位 */
    f[3] = seq++;

    for (i = 0U; i < 4U; i++)
    {
        int16_t v = 0;
        if (i == 0U) { v = lx; }
        if (i == 1U) { v = ly; }
        if (i == 2U) { v = rx; }
        if (i == 3U) { v = ry; }
        f[4U + 2U * i] = (uint8_t)((uint16_t)v & 0xFFU);
        f[5U + 2U * i] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
    }

    f[12] = (uint8_t)(slider0 & 0xFFU);         /* 滑块 1（行驶开关） */
    f[13] = (uint8_t)((slider0 >> 8) & 0xFFU);

    f[16] = enabled ? 0x01U : 0x02U;    /* bit0 使能，bit1 急停 */
    f[17] = 0U;

    crc = crc16(f);
    f[18] = (uint8_t)(crc & 0xFFU);
    f[19] = (uint8_t)(crc >> 8);

    for (i = 0U; i < 20U; i++) { RC_ProcessByte(f[i]); }
}

/* ==========================================================================
 * 小工具
 * ========================================================================== */
static int max_abs_target(void)
{
    int m = 0;
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        int v = g_wheel_target_rpm[i];

        if (v < 0) { v = -v; }
        if (v > m) { m = v; }
    }

    return m;
}

static void all_stopped(void)
{
    uint8_t i;

    CHECK(g_wheel_run == 0U);

    for (i = 0U; i < WHEEL_COUNT; i++)
    {
        CHECK(g_wheel_target_rpm[i] == 0);
        CHECK(g_wheel_cmd[i] == 0);
    }
}

/* ==========================================================================
 * 场景
 * ========================================================================== */

static void test_powerup(void)
{
    printf("[1] 上电不自启\n");
    rest();

    CHECK(g_vehicle_link == 0U);
    CHECK(g_vehicle_armed == 0U);
    CHECK(g_vehicle_enable == 0U);
    all_stopped();
}

static void test_arm(void)
{
    printf("[2] 解锁：使能 + 行驶开关 + 三轴回中 + 四轮在线\n");

    /* 链路正常但开关没开 */
    rc_switch(0);
    rc_set(0, 0, 0, 0, 1, 0);
    step(5);
    CHECK(g_vehicle_link == 1U);
    CHECK(g_vehicle_armed == 0U);
    CHECK(g_vehicle_enable == 0U);
    all_stopped();

    /* 开关开了，但右摇杆没回中 */
    rc_switch(1);
    rc_set(0, 0, 0, 600, 1, 0);
    step(5);
    CHECK(g_vehicle_armed == 0U);
    all_stopped();

    /* 回中 -> 解锁；没有运动需求时四轮仍 run=0（滑行停车） */
    rc_set(0, 0, 0, 0, 1, 0);
    step(5);
    CHECK(g_vehicle_armed == 1U);
    CHECK(g_vehicle_enable == 1U);
    CHECK(g_vehicle_drive_ok == 1U);
    all_stopped();
}

static void test_forward(void)
{
    printf("[3] 右摇杆上下 -> 前进/后退（四轮同向）\n");

    /* 上推 600：|0.574| -> 100 + 235*0.574 ≈ 235 转子 rpm */
    rc_set(0, 0, 0, 600, 1, 0);
    step(2000);

    CHECK(g_vehicle_enable == 1U);
    CHECK_NEAR(g_vehicle_vx, 0.574f, 0.01f);
    CHECK(g_wheel_run == 1U);
    CHECK_NEAR(g_wheel_target_rpm[0], s_wheel_sign[0] * 235, 2);
    CHECK_NEAR(g_wheel_target_rpm[1], s_wheel_sign[1] * 235, 2);
    CHECK_NEAR(g_wheel_target_rpm[2], s_wheel_sign[2] * 235, 2);
    CHECK_NEAR(g_wheel_target_rpm[3], s_wheel_sign[3] * 235, 2);
    CHECK_NEAR(g_wheel_rpm[0], s_wheel_sign[0] * 235, 40);
    CHECK(g_wheel_cmd[0] * s_wheel_sign[0] > 0);

    /* 下推 600：四轮同向反转 */
    rc_set(0, 0, 0, -600, 1, 0);
    step(3000);

    CHECK_NEAR(g_vehicle_vx, -0.574f, 0.01f);
    CHECK_NEAR(g_wheel_target_rpm[0], -s_wheel_sign[0] * 235, 2);
    CHECK_NEAR(g_wheel_target_rpm[2], -s_wheel_sign[2] * 235, 2);
    CHECK_NEAR(g_wheel_rpm[0], -s_wheel_sign[0] * 235, 60);
    CHECK(g_wheel_cmd[0] * s_wheel_sign[0] < 0);
}

static void test_strafe(void)
{
    printf("[4] 右摇杆左右 -> 平移（对角线同向、另一对角线反向）\n");

    /* 标准 X 装法：右移 -> 右前/左后 反转，右后/左前 正转 */
    const int s_fr = -1, s_rr = +1, s_rl = -1, s_fl = +1;

    /* 右摇杆右 600：车往右平移（vy < 0） */
    rc_set(0, 0, 600, 0, 1, 0);
    step(2000);

    CHECK(g_vehicle_enable == 1U);
    CHECK_NEAR(g_vehicle_vy, -0.574f, 0.01f);
    CHECK(g_wheel_run == 1U);

    CHECK_NEAR(g_wheel_target_rpm[0], s_wheel_sign[0] * s_rr * 235, 2);   /* ID1 右后 */
    CHECK_NEAR(g_wheel_target_rpm[1], s_wheel_sign[1] * s_fr * 235, 2);   /* ID2 右前 */
    CHECK_NEAR(g_wheel_target_rpm[2], s_wheel_sign[2] * s_fl * 235, 2);   /* ID3 左前 */
    CHECK_NEAR(g_wheel_target_rpm[3], s_wheel_sign[3] * s_rl * 235, 2);   /* ID4 左后 */

    CHECK(g_wheel_rpm[0] * s_wheel_sign[0] * s_rr > 0);
    CHECK(g_wheel_rpm[1] * s_wheel_sign[1] * s_fr > 0);
    CHECK(g_wheel_rpm[2] * s_wheel_sign[2] * s_fl > 0);
    CHECK(g_wheel_rpm[3] * s_wheel_sign[3] * s_rl > 0);
}

static void test_yaw(void)
{
    printf("[5] 左摇杆左右 -> 原地转\n");

    /* 标准 X 装法：左转（w > 0）-> 右侧 右后/右前 正转，左侧 左前/左后 反转 */
    const int s_fr = +1, s_rr = +1, s_rl = -1, s_fl = -1;

    /* 左摇杆左 600：w = +0.574（逆时针/左转） */
    rc_set(-600, 0, 0, 0, 1, 0);
    step(2000);

    CHECK(g_vehicle_enable == 1U);
    CHECK_NEAR(g_vehicle_w, 0.574f, 0.01f);

    CHECK_NEAR(g_wheel_target_rpm[0], s_wheel_sign[0] * s_rr * 235, 2);   /* ID1 右后 */
    CHECK_NEAR(g_wheel_target_rpm[1], s_wheel_sign[1] * s_fr * 235, 2);   /* ID2 右前 */
    CHECK_NEAR(g_wheel_target_rpm[2], s_wheel_sign[2] * s_fl * 235, 2);   /* ID3 左前 */
    CHECK_NEAR(g_wheel_target_rpm[3], s_wheel_sign[3] * s_rl * 235, 2);   /* ID4 左后 */
}

static void test_deadzone_slew(void)
{
    printf("[6] 死区 / 斜坡 / 转速范围\n");

    /* 死区内：不动 */
    rc_set(0, 0, 0, 50, 1, 0);
    step(600);
    CHECK(g_vehicle_vx == 0.0f);
    all_stopped();

    /* 一下推满：0.1s 后只到 0.3（3/s）；轮速目标还在斜坡里爬 */
    rc_set(0, 0, 0, 1000, 1, 0);
    step(100);
    CHECK_NEAR(g_vehicle_vx, 0.30f, 0.02f);
    CHECK(g_wheel_target_rpm[0] * s_wheel_sign[0] > 150);
    CHECK(g_wheel_target_rpm[0] * s_wheel_sign[0] < 500);

    /* 再 0.4s 到满：目标落在 100~335 */
    step(500);
    CHECK_NEAR(g_vehicle_vx, 1.0f, 0.01f);
    CHECK_NEAR(g_wheel_target_rpm[0], s_wheel_sign[0] * VEH_RPM_MAX, 1);

    /* 半杆 -> 约 217 rpm，仍在 100~335 */
    rc_set(0, 0, 0, 530, 1, 0);
    step(2000);
    CHECK_NEAR(g_vehicle_vx, 0.5f, 0.02f);
    CHECK_NEAR(g_wheel_target_rpm[0], s_wheel_sign[0] * 217, 3);
}

static void test_switch_stop(void)
{
    printf("[7] 行驶开关 -> 停车\n");

    rc_set(0, 0, 0, 600, 1, 0);
    step(800);
    CHECK(g_vehicle_enable == 1U);
    CHECK(g_wheel_cmd[0] != 0);

    rc_switch(0);
    step(3);
    CHECK(g_vehicle_armed == 0U);
    CHECK(g_vehicle_enable == 0U);
    all_stopped();

    /* 开关恢复 + 回中 -> 重新解锁 */
    rc_switch(1);
    rc_set(0, 0, 0, 0, 1, 0);
    step(5);
    CHECK(g_vehicle_armed == 1U);
}

static void test_failsafe(void)
{
    printf("[8] 断链 / 急停\n");

    rc_set(0, 0, 0, 600, 1, 0);
    step(500);
    CHECK(g_vehicle_enable == 1U);

    /* 面板断流：看门狗写 enabled=0 / stopped=1 */
    rc_set(0, 0, 0, 600, 0, 1);
    step(3);
    CHECK(g_vehicle_link == 0U);
    CHECK(g_vehicle_armed == 0U);
    all_stopped();

    /* 恢复后要回中才解锁 */
    rc_set(0, 0, 0, 600, 1, 0);
    step(3);
    CHECK(g_vehicle_armed == 0U);

    rc_set(0, 0, 0, 0, 1, 0);
    step(3);
    CHECK(g_vehicle_armed == 1U);
}

static void test_feedback_timeout(void)
{
    printf("[9] 反馈超时 -> 缺轮全停（四轮都要在线）\n");

    rc_set(0, 0, 0, 600, 1, 0);
    step(800);
    CHECK(g_wheel_online_count == WHEEL_COUNT);
    CHECK(g_wheel_cmd[0] != 0);

    /* 少一颗轮的反馈（CAN 线掉/电调没上电） */
    s_feed_mask = 0x0EU;
    step(200);

    CHECK(g_wheel_online[0] == 0U);
    CHECK(g_wheel_online_count == WHEEL_COUNT - 1U);
    CHECK(g_vehicle_drive_ok == 0U);
    CHECK(g_vehicle_armed == 0U);
    CHECK(g_wheel_run == 0U);
    CHECK(g_wheel_cmd[0] == 0);
    CHECK(g_wheel_cmd[1] == 0);

    /* 恢复反馈，但摇杆还推着 -> 不能自动解锁 */
    s_feed_mask = 0x0FU;
    step(100);
    CHECK(g_wheel_online_count == WHEEL_COUNT);
    CHECK(g_vehicle_drive_ok == 1U);
    CHECK(g_vehicle_armed == 0U);

    rc_set(0, 0, 0, 0, 1, 0);
    step(5);
    CHECK(g_vehicle_armed == 1U);
}

static void test_stale_link(void)
{
    printf("[10] 链路卡死：sequence 不再变化\n");

    rc_set(0, 0, 0, 0, 1, 0);
    step(5);
    CHECK(g_vehicle_link == 1U);
    CHECK(g_vehicle_armed == 1U);

    s_stream = 0;
    step(600);
    CHECK(g_vehicle_link == 0U);
    CHECK(g_vehicle_armed == 0U);
    all_stopped();

    s_stream = 1;
    step(5);
    CHECK(g_vehicle_link == 1U);
    CHECK(g_vehicle_armed == 1U);
}

static void test_rc_frame(void)
{
    printf("[11] 遥控帧解析（UART 链路）\n");

    RC_Reset();
    rc_frame(100, -200, 300, -400, 1, 1);

    CHECK(g_rc.axes[0] == 100);
    CHECK(g_rc.axes[1] == -200);
    CHECK(g_rc.axes[2] == 300);
    CHECK(g_rc.axes[3] == -400);
    CHECK(g_rc.sliders[VEH_ARM_SLIDER] == 1U);
    CHECK(g_rc.enabled == 1U);
    CHECK(g_rc.link_valid == 1U);
    CHECK(g_rc.valid_frames == 1U);
}

static void test_manual_mode(void)
{
    printf("[12] 手动调试模式（g_vehicle_rc_enable=0）\n");

    g_vehicle_rc_enable = 0U;

    g_wheel_run           = 1U;
    g_wheel_target_rpm[0] = 500;
    g_wheel_target_rpm[3] = -300;

    step(10);

    CHECK(g_wheel_target_rpm[0] == 500);
    CHECK(g_wheel_target_rpm[3] == -300);
    CHECK(g_wheel_run == 1U);

    g_wheel_run           = 0U;
    g_wheel_target_rpm[0] = 0;
    g_wheel_target_rpm[3] = 0;
    g_vehicle_rc_enable   = 1U;
    rest();
}

static void test_overtemp(void)
{
    printf("[13] 过温保护（85℃ 切断，75℃ 以下恢复）\n");

    rest();
    rc_switch(1);
    rc_set(0, 0, 0, 0, 1, 0);
    step(10);
    CHECK(g_vehicle_armed == 1U);

    s_temp[0] = 90U;
    rc_set(0, 0, 0, 600, 1, 0);
    step(200);

    CHECK(g_wheel_overtemp[0] == 1U);
    CHECK(g_wheel_overtemp_count == 1U);
    CHECK(g_vehicle_drive_ok == 0U);
    CHECK(g_vehicle_armed == 0U);
    CHECK(g_wheel_cmd[0] == 0);

    s_temp[0] = 40U;
    step(100);
    CHECK(g_wheel_overtemp[0] == 0U);
    CHECK(g_wheel_overtemp_count == 0U);
    CHECK(g_vehicle_drive_ok == 1U);

    rc_set(0, 0, 0, 0, 1, 0);
    step(5);
    CHECK(g_vehicle_armed == 1U);
}

static void test_limit(void)
{
    printf("[14] 转速限幅：满杆 + 满转不超过 335\n");

    rc_set(-1000, 0, 1000, 1000, 1, 0);
    step(2000);

    CHECK(g_wheel_run == 1U);
    CHECK(max_abs_target() <= VEH_RPM_MAX);
    CHECK_NEAR(max_abs_target(), VEH_RPM_MAX, 1);
}

static void test_stop_ramp(void)
{
    int prev;
    int seen_mid = 0;
    int went_neg = 0;
    int i;

    printf("[15] 松杆停车：缓收、不过冲\n");

    /* 先跑到满速 */
    rc_set(0, 0, 0, 1000, 1, 0);
    step(2000);
    CHECK(g_wheel_run == 1U);
    CHECK_NEAR(g_wheel_target_rpm[0], s_wheel_sign[0] * VEH_RPM_MAX, 1);

    /* 松杆：目标只能单调往下收，不能反号，也不能一刀切到 0 */
    rc_set(0, 0, 0, 0, 1, 0);
    prev = g_wheel_target_rpm[0] * s_wheel_sign[0];

    for (i = 0; i < 200; i++)
    {
        int cur;

        step(10);
        cur = g_wheel_target_rpm[0] * s_wheel_sign[0];

        CHECK(cur <= prev);
        if (cur < 0) { went_neg = 1; }
        if ((cur > 0) && (cur < (VEH_RPM_MAX - 100))) { seen_mid = 1; }

        prev = cur;
    }

    CHECK(went_neg == 0);
    CHECK(seen_mid == 1);               /* 中间有减速过程，不是瞬切 */
    CHECK(g_wheel_target_rpm[0] == 0);
    CHECK(g_wheel_run == 0U);
}

/* ==========================================================================
 * main
 * ========================================================================== */
int main(void)
{
    Motors_Init();
    Vehicle_Init();
    RC_Reset();
    step(20);           /* 先让四轮反馈上线 */

    test_powerup();
    test_arm();
    test_forward();
    test_strafe();
    test_yaw();
    test_deadzone_slew();
    test_switch_stop();
    test_failsafe();
    test_feedback_timeout();
    test_stale_link();
    test_rc_frame();
    test_manual_mode();
    test_overtemp();
    test_limit();
    test_stop_ramp();

    printf("\n%s：%d 个失败\n", (g_fail == 0) ? "全部通过" : "有失败", g_fail);

    return (g_fail == 0) ? 0 : 1;
}
