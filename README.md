# YAYA_CAR — 四轮麦克纳姆底盘（4 × M3508）

由原“M3508 后驱 + GM6020 转向”的乌龙工程改造而来：**GM6020 / 角度模式已全部删除**，
现在是 **4 颗 M3508（C620）全速度模式** 的麦克纳姆底盘，遥控经逆解直接给四轮转速。

- 底盘：4 × M3508，ID1 右后、ID2 右前、ID3 左前、ID4 左后
- 控制：右摇杆 XY 平移，左摇杆左右原地转；滑块 1 作行驶开关
- 转速：摇杆刚出死区 100 rpm、满杆 335 rpm（转子 rpm），不求精准定速
- 安全：上电不自启、断链全停、缺轮全停、过温切断、输出限幅
- 不带板子也能跑回归（`tools/host_test`，15 组场景）

---

## 1. 数据流

```
遥控（rc-tune 面板 / DR16）
   │  g_rc：axes[4] + sliders[4] + enabled/stopped/sequence
   ▼
rc_to_vehicle.c        ← 转接 1：链路 / 解锁 / 死区 / 斜坡
   │  Vehicle_Cmd_t { enable, vx, vy, w }（-1..+1）
   ▼
vehicle_to_motor.c     ← 转接 2：麦克纳姆逆解 + 转速映射 + 安装方向
   │  g_wheel_run / g_wheel_target_rpm[4]
   ▼
motors.c / motor.c / pid.c   ← 电机层：4 个速度环
   │  0x200 一帧 4 槽；反馈 0x201..0x204
   ▼
四颗 M3508
```

`vehicle.c` 只做调度和就绪判定；`vehicle_config.h` 是唯一参数入口。

---

## 2. 接线 / ID

| 轮位 | C620 电调 ID | 反馈帧 | 控制帧槽位 |
|---|---|---|---|
| 右后 RR | 1 | 0x201 | 0x200 字节 0-1 |
| 右前 FR | 2 | 0x202 | 0x200 字节 2-3 |
| 左前 FL | 3 | 0x203 | 0x200 字节 4-5 |
| 左后 RL | 4 | 0x204 | 0x200 字节 6-7 |

- 四颗电调 ID 必须拨成 1/2/3/4（拨错会「反馈帧对不上」或「两轮抢同一槽」）。
- 四颗共用一帧控制（0x200），比每颗单独一帧省 3 帧；但 4 个电调各自 1 kHz 反馈，
  1 Mbit 下总线负载约 55～65%，这条总线上不要再挂太多别的设备。
- 四轮“正转”约定：整车上电后推前进，四个轮子都应朝车头方向滚。装反的轮子单独改
  `VEH_WHEEL_SIGN_IDx`，不要动别人。

---

## 3. 遥控约定

| 输入 | 作用 |
|---|---|
| 右摇杆 上/下 | 前进 / 后退（`+vx` / `-vx`） |
| 右摇杆 左/右 | 左移 / 右移（`+vy` / `-vy`） |
| 左摇杆 左/右 | 原地左转 / 右转（`+w` / `-w`） |
| 滑块 1（面板“1 路输出”） | 行驶开关：≥1 才允许行驶 |
| 面板“使能” | 链路使能，和开关一起构成解锁条件 |

**解锁条件**：链路正常 + 行驶开关 = 1 + **四轮都在线且无过温** + 三个摇杆都回过中。
上电默认停车（`run=0`），不会自启；解锁后还要摇杆离开死区才动。

轴向不对就改 `VEH_VX_SIGN / VEH_VY_SIGN / VEH_W_SIGN`（见 §8 方向排查表）。

---

## 4. 运动学与转速映射

车体坐标：`+vx` 前、`+vy` 左、`+w` 逆时针（左转）。
轮序：0 右后 RR(ID1)、1 右前 FR(ID2)、2 左前 FL(ID3)、3 左后 RL(ID4)。

标准 X 装法逆解（从上看辊子轴成 X，从下看辊子接触面成 O —— 同一套装法）：

```
RR = vx - vy + k·w        FR = vx + vy + k·w
FL = vx - vy - k·w        RL = vx + vy - k·w
```

转速映射（每 1ms）：

1. 逆解得到 4 个归一化轮速 `u[4]`，取峰值 `u_max`；
2. `d = min(u_max, 1)`，轮速幅值 `= 100 + 235·d`（即 100～335 转子 rpm）；
3. `target_i = u_i / u_max × 幅值 × 安装符号`；
4. 每轮再过斜坡：加速 2500 rpm/s，减速/换向 1500 rpm/s；松杆时按减速斜坡收到 0，收干净才放开电机（`run=0`）。

这样：摇杆刚出死区就是 100 rpm（不会 10 rpm 爬不动），满杆 335 rpm；
平移/转向叠加时按峰值归一化，**方向比例不变**，最快的轮子吃满幅值。

**停车**：松杆时目标按 1500 rpm/s 收到 0，收干净才 `run=0` —— 不会从 100 rpm
一刀切，也不会刹出反向过冲；真急停（断链/急停/关开关）还是立即断。

---

## 5. 安全线（改动时不要动这些）

1. **上电不自启**：四轮 `run=0`、目标 0、未解锁。
2. **断链 = 停车**：`enabled / link_valid / stopped` 任一不对，立刻 `run=0`、目标 0。
3. **链路卡死**：`g_rc.sequence` 超过 500 ms 不变也判掉线（调试会话整个挂掉时兜底）。
4. **缺轮 = 全停**：任一电机 100 ms 没反馈 → `g_vehicle_drive_ok=0` → 四轮全停，
   必须摇杆回中重新解锁（避免三轮被带着转圈）。
5. **过温 = 切断**：任一电机 ≥85℃ → 该轮输出 0、全车禁止使能；≤75℃ 才恢复。
6. **限幅**：目标 ≤335 rpm（`VEH_RPM_MAX`），电机层还有 9300 rpm 硬限幅；
   输出限幅 13000/16384（≈15.9A）。
7. **斜坡**：摇杆 3～4/s、轮速加速 2500 rpm/s、减速 1500 rpm/s；停车是缓收不是急刹。
8. **急停**：面板急停 / 关使能 / 拨回开关，三层都能停；`Error_Handler` 里还会
   调 `Motors_StopAll()` 立刻发一帧 0。
9. ⚠️ C620 在 MCU 停发后**保持最后一帧电流**——调试时手边留电源开关。

---

## 6. PID 改动（理论整定，实车再微调）

原参数 3.5 / 8 是空载台架调出来的；现在是四轮着地、带负载的底盘，
同样转速要更大的电流，原参数在 100～335 rpm 段会“掉速明显、回得慢”。

| 参数 | 旧（YAYA 台架） | 新 | 依据 |
|---|---|---|---|
| `M3508_SPEED_KP` | 3.5 | **6.0** | 稳态掉速 ≈ 负载电流 / Kp。×1.7 后同样负载下瞬时掉速约为原来的 58%，100～335 rpm 段更跟手；仍明显低于曾经过冲抖动的 20 |
| `M3508_SPEED_KI` | 8.0 | **25.0** | 积分时间 Ti = Kp/Ki 从 0.44s 缩到 0.24s，接近带载底盘 0.2～0.3s 的机械时间常数（零极点近似抵消），负载阶跃后约 1s 内回到目标、无过冲 |
| `M3508_SPEED_KD` | 0 | 0 | 转速反馈是整数 rpm、1 kHz 采样，微分会放大量化噪声 |
| `M3508_SPEED_I_BAND` | 2000 | 2000 | 覆盖 100～335 全段，负载恒定，积分始终在带内 |
| `M3508_OUT_LIMIT` | 13000 | 13000 | 安全线不动（四颗同时满输出约 63.6A，注意电池/电源） |
| `M3508_FF_GAIN` | 0 | 0 | 负载未知，静态误差交给积分，避免前馈估错导致冲过头 |

PC 模型实测（一阶模型：机械时间常数 200 ms、增益 2 rpm/计数；数值来自临时探针，
不是回归断言）：

- 0 → 335 rpm：**无过冲**，350 ms 到 290，1.2 s 到 335；
- 负载翻倍：瞬时掉到 284（-15%），1.2 s 回到 333，无振荡；
- 满杆 + 满转：`u_max=3` 归一化后最大轮 335、其余按比例。

**实车调整建议**（按现象走，不要一次改多项）：

- 空载台架空转抖动 / 有高频啸叫 → Kp 回 5.0、Ki 18；
- 负载下明显掉速、慢慢才爬回来 → Kp 7～8、Ki 30；
- 起步一顿一顿 → 先把 `VEH_RPM_ACCEL` 降到 1500，再动 PID。

> 位置：`User/Inc/vehicle_config.h` 第 1 节（和转速、斜坡、限幅在同一个文件）。

---

## 7. 参数（只改 `User/Inc/vehicle_config.h`，电机 PID 也在里面）

| 组 | 参数 | 默认 |
|---|---|---|
| 轴 | `VEH_AXIS_VX` / `VEH_AXIS_VY` / `VEH_AXIS_W` | 3（右Y）/ 2（右X）/ 0（左X） |
| 方向 | `VEH_VX_SIGN` / `VEH_VY_SIGN` / `VEH_W_SIGN` | +1 / +1 / +1 |
| 死区 | `VEH_DEADZONE` | 60（±1000） |
| 斜坡 | `VEH_TRANSLATE_SLEW` / `VEH_YAW_SLEW` | 3.0 / 4.0（每秒） |
| 开关 | `VEH_ARM_SLIDER` / `VEH_ARM_LEVEL` | 0 / 1 |
| 链路 | `VEH_LINK_TIMEOUT_MS` | 500 |
| 转向 | `VEH_YAW_GAIN` | 1.0 |
| 轮向 | `VEH_WHEEL_SIGN_ID1..ID4` | 全 +1 |
| 转速 | `VEH_RPM_MIN` / `VEH_RPM_MAX` | 100 / 335 |
| 轮速斜坡 | `VEH_RPM_ACCEL` / `VEH_RPM_DECEL` | 2500 / 1500 rpm/s |
| 电机 PID | `M3508_SPEED_KP` / `_KI` / `_KD` / `_I_BAND` | 6.0 / 25.0 / 0 / 2000 |
| 电机限幅 | `M3508_OUT_LIMIT` / `M3508_MAX_RPM` | 13000 / 9300 |

---

## 8. 上车前必看：方向排查表

台架上**四点着地前**先把轮子悬空，逐项确认；每次只改一项：

| 现象 | 改哪里 |
|---|---|
| 推上 → 车往后 | `VEH_VX_SIGN = -1` |
| 推右 → 车往左平移 | `VEH_VY_SIGN = -1` |
| 左摇杆右推 → 车左转 | `VEH_W_SIGN = -1` |
| 只有某一个轮子方向反 | `VEH_WHEEL_SIGN_IDx = -1` |
| 原地转偏慢 / 偏冲 | `VEH_YAW_GAIN` 1.0 ↔ 1.2 / 0.8 |
| 100 rpm 起步太猛 | 先降 `VEH_RPM_ACCEL`，再考虑降 `VEH_RPM_MIN` |

> 轮子装法就按标准装（从上看辊子轴成 X、从下看接触面成 O，一回事）。
> 台架自查：推前进四轮同向；右移时两对对角线反向；原地左转时右侧两轮正转、左侧两轮反转。

---

## 9. 监视变量（Live Watch）

**车体层**（每 1ms）：

| 变量 | 含义 |
|---|---|
| `g_vehicle_link` | 1 = 接收机在线、已使能、未急停、sequence 在刷 |
| `g_vehicle_armed` | 1 = 已解锁 |
| `g_vehicle_drive_ok` | 1 = 四轮在线且无过温 |
| `g_vehicle_enable` | 1 = 正在驱动 |
| `g_vehicle_vx / _vy / _w` | 斜坡后的车体命令（-1～+1） |
| `g_vehicle_rc_enable` | 1 = 遥控（默认）；**0 = 手动调试** |

**电机层**（数组下标 0..3 = ID1..ID4）：

`g_wheel_run`、`g_wheel_target_rpm[i]`、`g_wheel_rpm[i]`、`g_wheel_rpm_error[i]`、
`g_wheel_cmd[i]`、`g_wheel_current[i]`、`g_wheel_temp[i]`、`g_wheel_online[i]`、
`g_wheel_overtemp[i]`、`g_wheel_state[i]`、`g_wheel_i_speed[i]`、`g_wheel_rx_count[i]`、
`g_wheel_online_count`、`g_wheel_overtemp_count`。

**总线**：`g_can_rx_total`、`g_can_tx_fail`、`g_can_busoff_cnt`、`g_can_last_rx_id`。

**手动调试**（不接遥控）：把 `g_vehicle_rc_enable` 写 0，再手改
`g_wheel_run = 1`、`g_wheel_target_rpm[i] = ±100..335`（过温/掉线保护仍生效）。

---

## 10. 构建 / 烧录 / 回归

```bat
cd /d F:\RM\YAYA_CAR

:: 编译（Debug 给 Live Watch 用，Release 烧录用）
cmake --preset Debug   && cmake --build build/Debug
cmake --preset Release && cmake --build build/Release

:: 烧录（VSCode 任务 "⚡ Flash Only (Download)"，或用下面这条）
:: 脚本自动识别探针：ST-Link -> stlink.cfg；CMSIS-DAP（Horco/无限、DAPLink）-> cmsis-dap.cfg
powershell -ExecutionPolicy Bypass -File .vscode\flash.ps1

:: 手动指定探针
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg ^
        -c "program build/Debug/YAYA_CAR.elf verify reset exit"

:: 不接板子的 PC 回归（15 组场景，退出码 0 = 全过）
cd tools\host_test && build_and_run.bat
```

工具链：`C:\toolchain\arm-gnu`、`C:\toolchain\cmake`、`C:\toolchain\ninja`、
`C:\toolchain\openocd`；PC 端 gcc 在 `F:\MinGW\bin`。

当前大小（本版）：Debug 31560 B / 3.01%、DTCMRAM 4368 B；
Release 17824 B / 1.70%、DTCMRAM 4424 B。

---

## 11. 已知限制

- 不做速度闭环/里程计：轮速与车体速度的对应关系没标定，“100～335 rpm”只是轮子转速口径。
- 没有坡道补偿、没有电子刹车：松杆是滑行停车（`run=0`），不是抱死。
- 麦轮横向效率低、打滑大，实际轨迹会偏，属正常。
- PID 是按“带载底盘”的理论值，上实车后仍需人工微调（见 §6）。
- 遥控链路仍是模拟协议（20 字节 `A5 5A`）；换真 DR16 只改 `remote_control.c` 解析层。
- 四颗 C620 同时输出时电流很大（13000×4 ≈ 63.6A），电源/电池要扛得住。

---

## 12. 代码结构

```
User/
  Inc/  motor.h motors.h pid.h          —— 电机层（4 轮速度环）
        remote_control.h                —— 遥控工程（原样）
        vehicle_config.h                —— ★ 车体参数（唯一入口）
        vehicle.h                       —— 车体命令 + 监视变量
        rc_to_vehicle.h                 —— 转接 1 接口
        vehicle_to_motor.h              —— 转接 2 接口
  Src/  motor.c motors.c pid.c
        remote_control.c
        vehicle.c                       —— 调度 + 就绪判定
        rc_to_vehicle.c                 —— ★ 遥控 -> 车体命令
        vehicle_to_motor.c              —— ★ 逆解 -> 四轮目标
Core/                                   —— CubeMX 生成（FDCAN/时钟/GPIO）
tools/host_test/                        —— PC 回归（同一套源码 + 四电机模型）
```
