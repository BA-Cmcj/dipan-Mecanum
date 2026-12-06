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

/* 轮速曲线：最快轮 = MIN + (MAX-MIN)*杆量，满杆 1500；
   死区外最小杆量 0.061 -> 约 373 rpm（MIN 是低速偏置，不是硬门槛） */
#define VEH_RPM_MIN             300
#define VEH_RPM_MAX             1500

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

/* ---------------- 2. 遥控 ---------------- */

/* 轴下标（g_rc.axes）：0 左X / 1 左Y / 2 右X / 3 右Y  左右指遥控器，XY指摇杆的横竖 */
#define VEH_AXIS_VX             3
#define VEH_AXIS_VY             2
#define VEH_AXIS_W              0

/* 方向：车动反了就改 -1 */
#define VEH_VX_SIGN             (+1)    /* 推上 -> 前进 */
#define VEH_VY_SIGN             (+1)    /* 推右 -> 右移 */
#define VEH_W_SIGN              (+1)    /* 推右 -> 右转 */

/* 行驶开关：滑块 1，值 >= VEH_ARM_LEVEL 才允许驱动 */
#define VEH_ARM_SLIDER          0
#define VEH_ARM_LEVEL           1

/* ---------------- 3. 运动学 ---------------- */

/* 标准 X 装法（从上看辊子轴成 X，从下看接触面成 O，同一套装法） */
/* 转向权重：原地转满杆恒为 MAX，加大只让中段杆量更早到满速、转向分到的比例更多 */
#define VEH_YAW_GAIN            1.7f

/* 轮子安装方向，顺序 ID1..ID4（实测 ID1/ID2 接线反，已取 -1）  可解决轮子转向问题 */
#define VEH_WHEEL_SIGN_ID1      (-1)
#define VEH_WHEEL_SIGN_ID2      (-1)
#define VEH_WHEEL_SIGN_ID3      (+1)
#define VEH_WHEEL_SIGN_ID4      (+1)

#endif /* __VEHICLE_CONFIG_H */
