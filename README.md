# YAYA_CAR — 四轮麦克纳姆底盘        ★Ciallo～(∠・ω ＜ )⌒★

STM32H723 + 4 × M3508（C620）速度模式，遥控操控，麦克纳姆全向移动。

## 硬件

| 项 | 说明 |
|---|---|
| 主控 | STM32H723VGT6，FDCAN1 1 Mbps |
| 电机 | 4 × M3508 + C620，全速度模式 |
| 轮序 | ID1 右后、ID2 右前、ID3 左前、ID4 左后 |
| CAN | 控制帧 `0x200`（4 槽，ID1..ID4 各 2 字节）；反馈 `0x201..0x204` |
| 遥控 | UART8 115200，20 字节 `A5 5A` 帧（模拟遥控 / DR16 风格） |
| 烧录 | SWD：CMSIS-DAP（DAPLink）或 ST-Link |

## 控制链路

```
g_rc ──vehicle.c──► g_wheel_*（四轮目标）──wheel_drive.c──► m3508.c ──► 0x200
      （解锁/斜坡/逆解）                    （四轮 CAN）      （速度环）
```

| 目录/文件 | 职责 |
|---|---|
| `User/vehicle/vehicle_config.h` | **唯一调参入口**（转速、PID、符号等） |
| `User/vehicle/vehicle.c` | 车体控制：遥控 → 车体命令 → 四轮目标（解锁、死区、斜坡、逆解） |
| `User/motor/wheel_drive.c` | 四轮 CAN 收发、0x200 发帧、四轮在线判定 |
| `User/motor/m3508.c` | 单颗 M3508 速度环（PI + 抗饱和） |
| `User/PID/pid.c` | 通用 PID |
| `User/remote_control/remote_control.c` | 遥控帧解析（UART8 + TIM5） |

> 每个函数前面都有一句作用注释，文件头写了职责和数据流。

## 遥控与解锁

| 输入 | 动作 |
|---|---|
| 右摇杆 上/下 | 前进 / 后退 |
| 右摇杆 左/右 | 左移 / 右移 |
| 左摇杆 左/右 | 原地左转 / 右转 |
| 滑块 1（≥1） | 行驶开关 |
| 面板“使能” | 链路使能 |

**解锁**：链路正常 + 行驶开关 + 四轮在线 + 三轴回中。上电默认停（`run=0`），不会自启。

## 运动学与转速

车体坐标：`+vx` 前、`+vy` 左、`+w` 逆时针。标准 X 装法（上看成X下成O）：

```
RR = vx - vy + k·w      FR = vx + vy + k·w
FL = vx - vy - k·w      RL = vx + vy - k·w
```

每轮目标 = 逆解比例 × 幅值 × 安装符号：

- 摇杆刚出死区 300 rpm，满杆 1500 rpm（转子 rpm）；
- 加速 2500 rpm/s、减速 1500 rpm/s；松杆按减速斜坡收到 0，收干净才放开电机；
- 平移/转向叠加时按峰值归一化，方向比例不变。

## 安全

1. 上电不自启；未解锁时四轮 `run=0`、目标 0。
2. 断链 / 急停 / `sequence` 超 500 ms 不刷 → 立即停。
3. 任一电机 100 ms 无反馈（缺轮）→ 全车禁止使能，需回中重新解锁。
<<<<<<< HEAD
4. 急停路径不走斜坡；正常松杆才走减速斜坡。
5. ⚠️ C620 在 MCU 停发后保持最后一帧电流，调试时手边留电源开关。
=======
4. 任一电机 ≥85℃ → 输出 0 且全车禁止使能，≤75℃ 恢复。
5. 限幅：目标 ≤335 rpm、电机层 9300 rpm、输出 13000/16384（≈15.9 A）。
6. 急停路径不走斜坡；正常松杆才走减速斜坡。
7. C620 在 MCU 停发后保持最后一帧电流，调试时手边留电源开关。
>>>>>>> 7d2ded2218426aa7f83ec46d7a5088f95cd3aeb8

## 调参

只改 `User/vehicle/vehicle_config.h`（电机 PID 也在里面）：

| 想改什么 | 参数 |
|---|---|
| 快慢 | `VEH_RPM_MIN` / `VEH_RPM_MAX` |
| 起步冲、停车急 | `VEH_RPM_ACCEL` / `VEH_RPM_DECEL` |
| 抖动 / 带载掉速 | `M3508_SPEED_KP` / `M3508_SPEED_KI` |
| 摇杆方向 | `VEH_VX_SIGN` / `VEH_VY_SIGN` / `VEH_W_SIGN` |
| 单轮装反 | `VEH_WHEEL_SIGN_IDx` |
| 原地转弱/冲 | `VEH_YAW_GAIN` |

## 监视变量（Live Watch）

| 变量 | 含义 |
|---|---|
| `g_wheel_rpm[4]` | 四轮实测转速（转子 rpm，掉线为 0） |
| `g_wheel_online[4]` | 每轮反馈正常 |
| `g_vehicle_link` | 接收机在线、已使能、未急停、链路在刷 |
| `g_vehicle_armed` | 已解锁 |
| `g_vehicle_drive_ok` | 四轮全部在线 |
| `g_vehicle_enable` | 正在驱动 |

## 编译与烧录

```bat
cd /d F:\RM\YAYA_CAR

:: 编译
cmake --preset Debug   && cmake --build build/Debug
cmake --preset Release && cmake --build build/Release

:: 烧录（VSCode 任务“⚡ Flash Only (Download)”，或命令行）
powershell -ExecutionPolicy Bypass -File .vscode\flash.ps1
```

烧录脚本自动识别探针：ST-Link 用 `stlink.cfg`，CMSIS-DAP（DAPLink/无限烧录器）用 `cmsis-dap.cfg`；也可 `-Probe cmsis-dap|stlink` 强制指定。

## 目录

```
User/motor/           执行层（四轮 CAN + 单电机速度环）
User/PID/             PID
User/remote_control/  遥控帧解析
User/vehicle/         车体控制 + 调参入口
Core/                 CubeMX 生成（FDCAN/时钟/GPIO/中断）
Drivers/              STM32 HAL
.vscode/              编译/烧录/调试配置
```

## 说明

<<<<<<< HEAD
- 不做速度闭环/里程计，“300–1500 rpm”是轮子转速口径；麦轮横向效率低、打滑大，轨迹会偏。
- 松杆是滑行停车（`run=0`），没有电子刹车。
- PID 为实车基本可用值，换负载/换车后按上表微调。
- 初始设定的速度是偏保守的，可以去 vehicle_config.h 里面调整，1000 以上没问题（个人觉得 1500 上限就不错）
=======
- 不做速度闭环/里程计，“100–335 rpm”是轮子转速口径；麦轮横向效率低、打滑略大，轨迹可能会偏点。
- 松杆是滑行停车（`run=0`），没有电子刹车。
- PID 为实车基本可用值，换负载/换车后按上表微调。
- 初始设定的速度是很慢的，可以去vehicle_config.h里面调整，1000也以上没问题（个人觉得1500上限就不错）
>>>>>>> 7d2ded2218426aa7f83ec46d7a5088f95cd3aeb8
