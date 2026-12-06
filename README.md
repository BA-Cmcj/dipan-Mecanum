# YAYA_CAR — 四轮麦克纳姆底盘        ★Ciallo～(∠・ω ＜ )⌒★

STM32H723 + 4 × M3508（C620）速度模式，遥控操控，麦克纳姆全向移动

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
      （取值/死区/逆解/斜坡）                （四轮 CAN）      （速度环）
```

| 目录/文件 | 职责 |
|---|---|
| `User/vehicle/vehicle_config.h` | **唯一调参入口**（转速、PID、符号等） |
| `User/vehicle/vehicle.c` | 车体控制：遥控 → 车体命令 → 四轮目标（取值/符号/死区、逆解、转速斜坡） |
| `User/motor/wheel_drive_can.c` | 四轮 CAN 收发、0x200 发帧、bus-off 恢复 |
| `User/motor/m3508.c` | 单颗 M3508 速度环（PI + 抗饱和，离线输出 0） |
| `User/remote_control/remote_control.c` | 遥控帧解析（UART8 + TIM5，300 ms 无新帧回中性） |

> 每个函数前面都有一句作用注释，文件头写了职责和数据流。

## 遥控

| 输入 | 动作 |
|---|---|
| 右摇杆 上/下 | 前进 / 后退 |
| 右摇杆 左/右 | 左移 / 右移 |
| 左摇杆 左/右 | 原地左转 / 右转 |
| 滑块 1（≥1） | 行驶开关 |
| 面板“使能” | 驱动使能 |

驱动条件：接收机使能（面板"使能"位）+ 行驶开关。上电默认停（`run=0`），不会自启。
断链 / 模拟遥控退出时，解析层 300 ms 没新帧就清使能，车自然停。

> 遥控这一层只做信息转递，不重复判链路/轮子在线/摇杆回中；这些交给对应的驱动层和执行层。

## 运动学与转速

车体坐标：`+vx` 前、`+vy` 左、`+w` 逆时针。标准 X 装法（上看成X下成O）：

```
RR = vx - vy + k·w      FR = vx + vy + k·w
FL = vx - vy - k·w      RL = vx + vy - k·w
```

每轮目标 = 逆解比例 × 幅值 × 安装符号：

- 死区外按杆量线性给速：最快轮 = `MIN + (MAX-MIN)×杆量`，死区外最小约 373 rpm、满杆 1500（转子 rpm）；
- 加速 2500 rpm/s、减速 1500 rpm/s；松杆按减速斜坡收到 0，收干净才放开电机；
- 平移/转向叠加时按峰值归一化，方向比例不变；最大轮比例到 1 后继续加杆量不再提速。

## 运行说明

1. 上电不自启；未使能时四轮 `run=0`、目标 0。
2. 断链 / 急停 / 300 ms 无新帧 → 解析层清使能，下一拍硬停（不走斜坡）。
3. 任一电机 100 ms 无反馈：该轮速度环输出 0（其余轮照常）。
4. ⚠️ C620 在 MCU 停发后保持最后一帧电流，调试时手边留电源开关。

## 调参

只改 `User/vehicle/vehicle_config.h`（电机 PID 也在里面）：

| 想改什么 | 参数 |
|---|---|
| 快慢 | `VEH_RPM_MIN` / `VEH_RPM_MAX` |
| 起步冲、停车急 | `VEH_RPM_ACCEL` / `VEH_RPM_DECEL` |
| 抖动 / 带载掉速 | `M3508_SPEED_KP` / `M3508_SPEED_KI` |
| 摇杆方向 | `VEH_VX_SIGN` / `VEH_VY_SIGN` / `VEH_W_SIGN` |
| 摇杆死区 | `VEH_DEADZONE` |
| 单轮装反 | `VEH_WHEEL_SIGN_IDx` |
| 原地转弱/冲 | `VEH_YAW_GAIN` |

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

- 不做速度闭环/里程计，“300–1500 rpm”是轮子转速口径；麦轮横向效率低、打滑大，轨迹会偏。
- 松杆是滑行停车（`run=0`），没有电子刹车。
- PID 为实车基本可用值，换负载/换车后按上表微调。
- 初始设定的速度是偏保守的，可以去 vehicle_config.h 里面调整，1000 以上没问题（个人觉得 1500 上限就不错）
