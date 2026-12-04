/**
 * vehicle_config.h — 调参入口（只改这个文件）
 *
 * 车体：4 × M3508（C620），速度模式；ID1 右后、ID2 右前、ID3 左前、ID4 左后。
 * 遥控：右摇杆 XY 平移；左摇杆左右原地转；滑块 1 行驶开关。
 * 坐标：+vx 前进、+vy 左移、+w 逆时针（左转）。
 * 转速：除特别说明外均为 M3508 转子 rpm。
 */
#ifndef __VEHICLE_CONFIG_H
#define __VEHICLE_CONFIG_H

/* ---------------- 1. 常用 ---------------- */

/* 轮速范围：刚出死区 = MIN，满杆 = MAX */
#define VEH_RPM_MIN             100
#define VEH_RPM_MAX             335

/* 轮速斜坡（rpm/s）：加速快、减速慢；松杆按 DECEL 收到 0 */
#define VEH_RPM_ACCEL           2500.0f
#define VEH_RPM_DECEL           1500.0f

/* 摇杆死区（±1000） */
#define VEH_DEADZONE            60

/* 电机转速环（四颗共用，带载整定；抖了降 Kp，掉速了升 Kp/Ki） */
#define M3508_SPEED_KP          6.0f
#define M3508_SPEED_KI          25.0f
#define M3508_SPEED_KD          0.0f
#define M3508_SPEED_I_BAND      2000.0f     /* 积分分离带（rpm） */

/* 电流限幅（C620 上限 16384 ≈ 20A）；目标硬限幅 */
#define M3508_OUT_LIMIT         13000
#define M3508_FF_GAIN           0.0f
#define M3508_MAX_RPM           9300

/* ---------------- 2. 遥控 ---------------- */

/* 轴下标（g_rc.axes）：0 左X / 1 左Y / 2 右X / 3 右Y */
#define VEH_AXIS_VX             3
#define VEH_AXIS_VY             2
#define VEH_AXIS_W              0

/* 方向：车动反了就改 -1 */
#define VEH_VX_SIGN             (+1)    /* 推上 -> 前进 */
#define VEH_VY_SIGN             (+1)    /* 推右 -> 右移 */
#define VEH_W_SIGN              (+1)    /* 推右 -> 右转 */

/* 摇杆斜坡（归一化量/秒） */
#define VEH_TRANSLATE_SLEW      3.0f
#define VEH_YAW_SLEW            4.0f

/* 行驶开关：滑块 1，值 >= VEH_ARM_LEVEL 才允许行驶 */
#define VEH_ARM_SLIDER          0
#define VEH_ARM_LEVEL           1

/* 解锁时三轴必须在死区内 */
#define VEH_REQUIRE_CENTER      1

/* 链路卡死判定（ms） */
#define VEH_LINK_TIMEOUT_MS     500

/* ---------------- 3. 运动学 ---------------- */

/* 标准 X 装法（从上看辊子轴成 X，从下看接触面成 O，同一套装法） */
#define VEH_YAW_GAIN            1.0f    /* 转向权重，原地转偏慢可加大 */

/* 轮子安装方向，顺序 ID1..ID4（实测 ID1/ID2 接线反，已取 -1） */
#define VEH_WHEEL_SIGN_ID1      (-1)
#define VEH_WHEEL_SIGN_ID2      (-1)
#define VEH_WHEEL_SIGN_ID3      (+1)
#define VEH_WHEEL_SIGN_ID4      (+1)

#endif /* __VEHICLE_CONFIG_H */
