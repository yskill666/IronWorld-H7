# HeavyRobotMainBoard · RM 2027 重装机器人主控固件（封存版）

基于 **达妙 DM-MC02（STM32H723VGT6，Cortex-M7，520 MHz）** 的主控工程：DR16 接收与 3×3 模式仲裁、全向底盘、云台 Yaw（GM6020）、Pitch（DM4310P）、图传抬升（2×M2006 + 舵机）、发射拨盘（M3508）本地控制，以及到从板 `HeavyRobotSlaveBoard` 的 FDCAN3 通信。

> 从板仓库：[yskill666/HeavyRobotSlaveBoard](https://github.com/yskill666/HeavyRobotSlaveBoard.git)
>
> 当前为实车调试后的封存版本。飞控/电控结构基本定型，后续通常只需调整 PID、少量限幅和前馈；本文参数以当前源码为准。早期架构草稿 `docs/README.md` 已标注为历史文档，不再代表当前实现。

---

## 1. 硬件与 CAN 总资源

| 总线 | 主要用途 | 设备 / 映射 | 控制与反馈 |
| --- | --- | --- | --- |
| `FDCAN1`（共享大疆总线 + DM4310） | 云台 Yaw、图传抬升、拨盘、Pitch | GM6020 Yaw **ID5**；M2006 抬升 **ID5/6**；M3508 拨盘 **ID1**；DM4310P Pitch `ESC_ID=0x0A,MST_ID=0x20` | GM6020 组 `0x2FF` 反馈 `0x209`；M2006 抬升组 `0x1FF` 槽0/1 反馈 `0x205/0x206`；拨盘 M3508 组 `0x200` 槽0 反馈 `0x201`；DM4310 POS_SPD 控制 `0x10A`，反馈 `0x20` |
| `FDCAN2` | 四轮全向底盘 | M3508 **ID1~4**：代码映射 `FL=ID1, FR=ID2, RL=ID3, RR=ID4`；`reversed` 全 false | 组 `0x200`，反馈 `0x201~0x204`；M3508 精确减速比 `3591/187` |
| `FDCAN3` | 主板 ↔ 从板 | Classic 标准帧 8 B，1 Mbps | 主板发 `0x300` 每 **10 ms**；收从板 `0x301` 每 **20 ms** |

- 三路 Classic 1 Mbps、FDCAN TX FIFO 16；`bsp_can` 仅经典标准数据帧，`FDCAN1→RX FIFO1`、`FDCAN2/3→FIFO0`。DM4310 在大疆总线上走独立 BSP_CAN1 回调槽，不与 DJI 组包混淆。
- MCU 520 MHz、`bsp_dwt_init(520U)`；FreeRTOS CMSIS-RTOS2。实际链接脚本 `STM32H723xG_ram_d1.ld` 把 `.data/.bss` 放 RAM_D1、heap/stack 放 DTCMRAM；根 `CMakeLists.txt` 用 `string(REPLACE ...)`、`LINK_DEPENDS` 防 CubeMX 恢复默认脚本。
- 业务控制零 `malloc`、全静态对象、单条件 `if`。

### 1.1 任务（`Core/Src/freertos.c` + `task/`，实际参数以 `.ioc` 为准）

| 任务 | 周期 / 行为 |
| --- | --- |
| `chassis_task` / `Chassis_Mode` | 2 ms：DR16在线→权限门控→底盘调参或正常运动学+四轮速度环 |
| `gimbal_task` / `gimbal_task()` | 2 ms：`Gimbal_Mode(); Pitch_Mode(); Vtx_Mode(); board_comm_step();` |
| `shoot_task` / `Shoot_Mode` | 2 ms：拨盘位置/速度双环、堵转反转逻辑 |
| `dr16_task` | DR16_UART5 接收/离线判定，每轮由 `robot_mode_update()` 更新当前模式；离线或 `sw_l=UP` 即 ESTOP |
| `defaultTask` | CubeMX 默认占位 |

---

## 2. 最终 3×3 挡位表（`component/comp_cmd/robot_mode.c`）

`sw_l=UP` 任意 `sw_r` 以及未知/失联均回 **ESTOP**；`sw_l=MID/DOWN` 的三挡解码固定。表字段 = 各模式 `robot_perm_t`：

| 左 / 右拨杆 | 模式 | 底盘 | Yaw（正常非调参） | Pitch | shoot | vtx lift / servo | gantry |
| --- | --- | --- | --- | --- | --- | --- | --- |
| UP / 任意 | `ESTOP` | `chassis_en=false, wz=ZERO`，全零 | DISABLE | false | false | false / false | false |
| MID / UP | `VTX_ADJUST` | **使能，`WZ_DIRECT_RX`** | **LOCK_CENTER** | false | false | true / true | false |
| MID / MID | `DRIVE` | **使能，`WZ_DIRECT_RX`** | **LOCK_CENTER** | true | false | true / false | false |
| MID / DOWN | `CHASSIS_DIRECT` | **使能，`WZ_DIRECT_RX`** | **LOCK_CENTER** | true | false | true / false | false |
| DOWN / UP | `AIM_FIRE` | **使能，`WZ_DIRECT_RX`** | **LOCK_CENTER** | true | **true** | false / false | false |
| DOWN / MID | `RUN_FIRE` | **使能，`WZ_DIRECT_RX`** | **LOCK_CENTER** | true | **true** | false / false | false |
| DOWN / DOWN | `GANTRY` | **`chassis_en=false, wz=ZERO`，完全停止** | **LOCK_CENTER** | **false** | false | true / false | **true** |

当前最终设计要点：

- **除 ESTOP 外所有工作模式均不再跟随/独立控制 Yaw**：`gimbal_mode=ROBOT_GIMBAL_LOCK_CENTER`。正常运行时 `gimbal_update_target()` 在 LOCK_CENTER 分支每周期直接 `target_deg=0.0f`，后续软限位不改变0，GM6020 双环稳稳守中；只有 SWD 自动调参 `g_gimbal_tune.enable!=0` 时按设计临时接管目标。
- 所有允许底盘的挡位 `chassis_wz=ROBOT_CHASSIS_WZ_DIRECT_RX`：`vx=ch_ly×7071`、`vy=-ch_lx×7071`、`wz=ch_rx×3500`（左摇杆单位圆限幅；轮目标转子 rpm 最终按4000 rpm等比限幅）。不再使用云台跟随或 `wz=0` 的旧工作模式。
- **GANTRY 下底盘严禁跟龙门架摇杆动**：`chassis_en=false` 且 `wz=ZERO`。`Chassis_Mode()` 先查 DR16，再查当前模式 `perm->chassis_en`；失能挡直接清 `g_chassis_tune.enable=0` 并执行 `chassis_stop()` 后返回，**自动调参也被挡位门控**，不会绕过 ESTOP/GANTRY 继续输出。
- `chassis_stop()`：`vx=vy=wz=0`、`enabled=0`；四轮 `pid_inc_reset()`（只清运行态/积分，不动已调好的 `cfg`）；`motor_target_speed[]`、`g_chassis_dbg.target[]`、`g_chassis_dbg.cmd[]` 清0；`dj_motor_zero_and_flush()` 发整组全零帧并清缓存。
- GANTRY 的 Pitch=false，避免占用 `ch_ry` 与从板 Z 轴冲突；云台 Yaw 仍锁中。`shoot_en/vtx_lift_en/vtx_servo_en/gantry_en` 均按上表原值，不随调参改变。

---

## 3. FDCAN3 主从协议（`app/board_comm/board_comm.c` + `component/comp_cmd/board_comm_def.h`）

Classic 标准帧、8字节小端；帧 `seq` 为 uint8 回绕，无 CRC；主板接收 100 ms 超时视为从板掉线。

### 3.1 主板发送 `0x300`（10 ms）

| 字节 | 字段 | 主板填充规则 |
| --- | --- | --- |
| 0 | `flags` | bit0 `ENABLE_ALL ← perm.enable_all`；bit1 `FRICTION_EN ← perm.shoot_en`；bit2 `GANTRY_EN ← perm.gantry_en` |
| 1 | `seq` | 主板发送计数 |
| 2..3 | `gantry_x` | 仅 `GANTRY_EN` 且 DR16 在线时：`bc_scale_stick(rc.ch_ly)` = 左摇杆上下 ×1000，限幅±1000取整；无额外符号取反/死区。从板映射到 **X 轴 ID3/ID4** |
| 4..5 | `gantry_z` | 同条件：`bc_scale_stick(rc.ch_ry)` = **右摇杆上下** ×1000，限幅±1000；无额外符号取反/死区。从板映射到 **Z 轴 ID1/ID2** |
| 6..7 | reserved | 0 |

非 GANTRY 模式 `gantry_en=false`，`memset` 后两个指令均为0；不会把普通驾驶/拨盘摇杆错发给龙门架。

### 3.2 主板接收 `0x301`（从板20 ms）

| 字节 | 字段 | 说明 |
| --- | --- | --- |
| 0 | `status` | bit0 `FRICTION_READY`；bit1 `GANTRY_ONLINE`；bit2 `FAULT` |
| 1 | `seq` | 从板序号 |
| 2..5 | `friction_rpm_l/r` | 两个 M3508 摩擦轮实际 rpm `int16 LE` |
| 6..7 | reserved | 0 |

`board_comm_friction_ready(now)` 要求 100 ms 内收到有效帧且 bit0=1；`board_comm_get_fb` 超时返回 false。`g_board_dbg` 提供 `online/tx_flags/tx_seq/tx_gantry_x/tx_gantry_z/rx_status/rx_seq/rx_rpm_l/r`。

---

## 4. 各执行机构最终参数

所有参数集中在对应 `.c` 顶部的 `static const` 配置或 `#define`。下列为封存源码实值（注释里有些旧历史数字，**以实际字段值为准**）。

### 4.1 底盘 `calculate/chassis_control_dr16/chassis_control_dr16.c`

- FDCAN2 四 M3508，`CHASSIS_ACTUATION_ENABLED=1`，`CHASSIS_SCOPE_ENABLE=1`（RTT周期日志会影响实时性；正式全场若嫌日志多可设0）。
- 输入：`vx=ch_ly×CHASSIS_MAX_LINEAR_SPEED(7071)`，`vy=-ch_lx×7071`，`wz=ch_rx×CHASSIS_MAX_ANGULAR_RATE(3500)`；逆运动学后 `CHASSIS_MAX_WHEEL_RPM=4000` 等比限幅。
- 速度环（四轮同一份默认）：`s_chassis_pid_cfg[4]` 增量式 `kp=10, ki=150, kd=0, max_out=12000, deadband=0, improve=NONE`；电流绝对上限 `16384`；无前馈默认 `kf` 等运行时注入。
- 运行时 SWD 调参注入 `volatile chassis_tune_t g_chassis_tune`（`enable, step_rpm, kp, ki, kd, kf, apply_seq`）；`apply_seq` 改变才写四轮 `cfg` 并 reset。`enable!=0` 时转速阶跃 `step_rpm` 限幅 `CHASSIS_TUNE_MAX_RPM=3000`，四轮统一给目标。仅在 `perm->chassis_en` 为真时可接管；ESTOP/GANTRY/DR16失联下被强制停止并清 `enable`。参数来自 RAM 注入，不写 Flash。
- 旧 `auto_tune_chassis_swd.py` 已不在封存仓库；`g_chassis_tune` 接口与 PID 参数本身保留，方便以后自定义脚本或手动调参。

### 4.2 云台 Yaw `calculate/gimbal_control_dr16/gimbal_control_dr16.c`

| 参数 | 最终值 |
| --- | --- |
| 硬件 | GM6020，FDCAN1，ID5，反馈 `0x209`，`GIMBAL_ACTUATION_ENABLED=1` |
| 零位 / 方向 | `GIMBAL_YAW_ZERO_ECD=7840U`，`GIMBAL_YAW_REVERSED=false` |
| 正常目标 | 所有工作模式 `LOCK_CENTER` → `target_deg=0°`；调参时由 `g_gimbal_tune` 接管 |
| 软限位 | `GIMBAL_YAW_LIMIT_DEG=35.0f` → **±35°**（调参 fb 上报 ±35） |
| 外环位置 PID | `s_angle_pid_cfg`: `kp=35.0, ki=0.0, kd=0.0, max_out=120 rpm, deadband=0.3, improve=NONE` |
| 内环速度 PID | `s_speed_pid_cfg`: `kp=60.0, ki=0.0, kd=0.0, max_out=25000, deadband=0, improve=INTEGRAL_LIMIT, integral_limit=8000` |
| 其他 | 离线 50 ms；2 ms周期；摇杆死区0.03（正常锁中时不用目标摇杆） |

- SWD 导出（`SAFE_TUNE_ENABLED=1`）：`g_gimbal_tune` / `g_gimbal_tune_fb`，均为 `__attribute__((used))` 非 static。`active=1` 仅云台使能且遥控在线；停机/ESTOP/离线/失权会清 `active` 与 `tune.enable`。`enable!=0` 跳过遥控目标并由 `pos_tune_apply_single` 写双环/目标，之后仍走 `clamp_f(±35°)`。fb 回填钳制 target、actual、speed rpm、cmd。

### 4.3 Pitch `calculate/pitch_control_dr16/pitch_control_dr16.c`

- 达妙 DM4310P，FDCAN1，POS_SPD 模式，`PITCH_ACTUATION_ENABLED=1`；`PITCH_CMD_ID=0x0A`（实际模式控制ID `0x10A`）、`PITCH_MST_ID=0x20`、`PMAX=12.5rad`、`VMAX=100rad/s`、`TMAX=10N·m`、`PITCH_REVERSED=true`；须与达妙上位机参数一致。
- 软限位 **`PITCH_MIN_DEG=12.0f`、`PITCH_MAX_DEG=65.0f`**；满杆积分速率 `PITCH_INTEG_RAD_S=1.2 rad/s`（约69°/s）；POS_SPD 跟踪速度 `PITCH_TRACK_VEL_RAD_S=3.0 rad/s`；摇杆死区0.03；离线100 ms、使能重试50 ms。
- Pitch 在 DRIVE / CHASSIS_DIRECT / AIM_FIRE / RUN_FIRE 响应 `ch_ry`；VTX_ADJUST、GANTRY、ESTOP 下 `pitch_active=false`（保持/失能）。由达妙内部执行位置速度跟踪，未暴露 `g_pitch_tune`；只需看 `g_pitch_dbg.target_deg/actual_deg/vel_rad_s/tor_nm/state/mode`。

### 4.4 图传抬升 `calculate/vtx_control_dr16/vtx_control_dr16.c`（当前编译关闭）

> **封存实际状态**：`VTX_ACTUATION_ENABLED=0`、`VTX_SERVO_PWM_ENABLED=0`。升降两颗 M2006 仍做反馈/解算与调试，但实际电流发0；舵机只算调试目标和脉宽，不输出PWM（当前工程没有 CubeMX `tim.h/htim1` PWM配置）。要上车必须先确认硬件/电调/舵机供电与TIM1配置，再把相应宏改1并实测。

| 参数 | 最终源码值 |
| --- | --- |
| 升降电机 | FDCAN1 M2006 ID5（左，反馈0x205）/ ID6（右，反馈0x206），组0x1FF槽0/1；`reversed={false,true}` |
| 行程 / 软限位 | `lift_min_deg=0°，lift_max_deg=720°`（输出轴多圈角度） |
| 控制速率 | `lift_dps=180°/s`，`dt_s=0.002`，`deadband=0.05`，`cmd_max=6000`，`offline_ms=50` |
| 外环位置 PID | `kp=150.0, ki=30.0, kd=0.0, max_out=2000 rpm, deadband=0.2°, improve=INTEGRAL_LIMIT, integral_limit=600` |
| 内环速度 PID | `kp=12.0, ki=0.0, kd=0.0, max_out=6000, deadband=0, improve=NONE` |
| 舵机 | 逻辑0..180 °；`servo_min/max=20/160°`，`servo_init=90°`（1500us），满杆 `servo_dps=90°/s`；PWM通道TIM1_CH1（未启用） |

- 模式：`VTX_ADJUST` 允许 `ch_ry` 积分舵机；`vtx_lift_en=true` 的模式允许 `wheel` 积分升降目标；首次使能/恢复以两路实际平均对齐目标，避免猛冲；任一升降电机离线整组刷零并清 fb.active/tune.enable。
- 调参导出 `g_vtx_tune` / `g_vtx_tune_fb`；`enable!=0` 跳过 wheel 增量，`pos_tune_apply_dual` 同步更新左右两套内外环并接管共享目标，后过 `0..720°` clamp，fb `actual/speed/cmd` 取左 M2006。无绝对零/低流回零，上电累计首样本为零点。当前实际输出关闭，调参前必须启用 actuation 并确认安全。

### 4.5 发射拨盘 `calculate/shoot_control_dr16/shoot_control_dr16.c`

| 参数 | 最终源码值 |
| --- | --- |
| 硬件 | FDCAN1 上的 **M3508 ID1**（与 GM6020/M2006 共享总线），`reversed=true`，组 `0x200` 槽0，反馈 `0x201` |
| 开关 | `SHOOT_ACTUATION_ENABLED=1`；**`SHOOT_BOARD_INTERLOCK_BYPASS=1`** |
| 机械换算 | `SHOOT_REDUCTION_RATIO=3591.0f/187.0f`，编码器多圈展开为输出轴 deg；`SHOOT_WHEEL_SIGN=1`，按 `wheel` 输入且阈值0.5（`Shoot_Mode` 内） |
| 外环位置 PID | `kp=100.0, ki=0.0, kd=0.0, max_out=SHOOT_MAX_ROTOR_RPM=2800 rpm, deadband=0.1°, improve=INTEGRAL_LIMIT`（`integral_limit`未显式填，为0） |
| 内环速度 PID | `kp=10.0, ki=15.0, kd=0.0, max_out=SHOOT_CURRENT_LIMIT=8000, deadband=0, improve=INTEGRAL_LIMIT, integral_limit=3000` |
| 堵转反转（`shoot_dynamics`） | `slots_per_rev` 默认；堵转电流阈值5500、转速阈值60rpm、持续180ms；反转25°、最长350ms、完成容差3°、最多3次重试 |

- 仅 `AIM_FIRE`、`RUN_FIRE` 使能 shoot；ESTOP/失权/DR16离线整组刷零。
- **互锁旁路提醒**：当前 `SHOOT_BOARD_INTERLOCK_BYPASS=1`，单测拨盘时不检查从板 `FRICTION_READY`。正式联调/比赛若需要从板摩擦轮就绪才允许拨盘，必须改为 `0`；从板 `FRICTION_ACTUATION_ENABLED` 已为1，但两边都要确认状态位与接线。
- 没有可用的 `g_shoot_tune/_fb` 导出符号（`auto_tune_pos_swd.py` 中虽保留 shoot 预设，但当前 ELF 无该符号）；后续调拨盘直接改本文件 `s_angle_pid_cfg/s_speed_pid_cfg` 并编译。`g_shoot_dbg` 可看 `target_deg/actual_deg/actual_rpm/cmd_out/state`。

---

## 5. 后续只调 PID / 调参指南

### 5.1 调参原则

- SWD 脚本改的是 **RAM 运行态**，不会写 Flash。退出调参、复位、断电后都回到编译默认；把最优值抄回 `.c` 并用 Debug 构建烧录才永久生效。
- 调参前停 EmberProbe Live Watch/连续 SWD 轮询，避免和 OpenOCD 争 J-Link；`--auto-openocd` 默认 SWD 1 MHz、TCL `127.0.0.1:6666`，需 `pip install pyelftools numpy scipy`。
- 先保证机构空载/安全边界内有机械/电气保护、Z 轴防坠；调参时不要同时开多个工具抢控制权。脚本受 ELF 符号、固件 `fb.active`、固件软限位和脚本余量四重约束。
- 任何控制档变化/急停都会触发钩子退出并清 `enable`；重新运行脚本会从安全接管重新开始。

### 5.2 主板可用脚本：`auto_tune_pos_swd.py`

该脚本与从板仓库同名文件内容相同（SHA256 相同），主/从 ELF 按 `--module` 使用。主板当前 ELF 实际导出只有 `g_gimbal_tune/_fb` 与 `g_vtx_tune/_fb`；gantry_x/gantry_z 用从板 ELF；shoot 预设暂无符号。

```powershell
# 在 HeavyRobotMainBoard 根目录（先编译 Debug ELF）
python auto_tune_pos_swd.py --module gimbal --elf build/Debug/NewWorld.STM32H723VGT6.elf --auto-openocd
# 图传（先满足 VTX_ACTUATION_ENABLED=1 等前置条件）
python auto_tune_pos_swd.py --module vtx --elf build/Debug/NewWorld.STM32H723VGT6.elf --auto-openocd
```

封存脚本 `PRESETS` 当前默认（脚本自身起点/边界，不是最终 C 参数）：

| 模块 | 默认阶跃/方向 | 起点 `(angle_kp, angle_ki, angle_max_rpm, speed_kp)` | 搜索边界 |
| --- | --- | --- | --- |
| `gimbal` | ±12° 往返，余量2°，settle0.8° | `(40, 50, 100, 65)` | aKp15..65；aKi0..120；maxRPM60..120；sKp40..80 |
| `vtx` | ±60° 往返，余量5°，settle1.0° | `(150, 30, 1800, 12)` | aKp40..320；aKi0..120；maxRPM800..3000；sKp6..24 |

- **Yaw**：`GIMBAL_ACTUATION_ENABLED=1`，正常所有模式锁中；调参接管可临时改目标。固件最终软限位实际 ±35°（不是旧注释±90/±15）；脚本从 `g_gimbal_tune_fb.limit_*` 动态读取。若想进一步收紧可用 `--min-deg/--max-deg`。内环 `speed_kp` 过高会振；以脚本当前 bounds 及实测为准。
- **VTX**：当前 `VTX_ACTUATION_ENABLED=0`，只接钩子不会让电机出力；先按硬件条件启用并确保升降在软限位内。舵机 PWM 通道未启用，不要把它当已验证的硬件输出。
- 通用参数：`--max-trials`（默认20）、`--step-deg`、`--min-deg/--max-deg`、`--margin-deg`、`--speed-khz`、`--host/--port`。输出 CSV 为 `tune_<module>_<timestamp>.csv`（列 trial/target/angle_kp/angle_ki/angle_max_rpm/speed_kp/cost/settle_ms/overshoot/ss_err/max_rpm/cmd_jitter）。

### 5.3 常见手动调参入口

| 模块 | 直接编辑位置 | 说明 |
| --- | --- | --- |
| 底盘 | `chassis_control_dr16.c` → `s_chassis_pid_cfg[4]`、`CHASSIS_PID_MAX_OUT`、速度上限宏 | 增量式速度环；四轮可单独不同。运行时仍可 SWD 写 `g_chassis_tune`，但安全挡位优先 |
| Yaw | `gimbal_control_dr16.c` → `s_angle_pid_cfg`、`s_speed_pid_cfg`、`GIMBAL_OUTER_MAX_RPM`、`GIMBAL_YAW_LIMIT_DEG` | `GIMBAL_CMD_MAX`、`GIMBAL_SPEED_I_LIMIT`、死区亦可调；零位 `GIMBAL_YAW_ZERO_ECD=7840` 为标定值，换机械安装才改 |
| Pitch | `pitch_control_dr16.c` → 限位/角速度/跟踪速度/死区宏 | 达妙内部环路，当前没有外置 PID 参数；主要调软限位、积分速率、跟踪速度 |
| 图传 | `vtx_control_dr16.c` → `s_vtx_cfg`、`s_angle_pid_cfg`、`s_speed_pid_cfg` | 先启用 `VTX_ACTUATION_ENABLED`；lifts min/max为输出轴绝对多圈相对启动零点 |
| 拨盘 | `shoot_control_dr16.c` → `s_angle_pid_cfg`、`s_speed_pid_cfg`、`s_shoot_dyn_cfg`、`SHOOT_MAX_ROTOR_RPM`、`SHOOT_CURRENT_LIMIT` | 历史经验：外环 max_out 约2800~3000rpm、angle_kp约90~120有助压过冲，但以当前源码和实车为准；改后需重新编译 |

> 当前 `s_angle_pid_cfg.kp` 等注释里有历史调参箭头数字（例如 `kp=100` 旁写 `120 -> 250`），是过程备注，实际生效只看字段值。

---

## 6. 调试观测速查

| 全局变量 | 位置 | 关键字段 |
| --- | --- | --- |
| `g_board_dbg` | `app/board_comm/board_comm.c` | 通信发送/接收、两轴指令、从板 rpm、online |
| `g_chassis_dbg` / `motor_target_speed` | `chassis_control_dr16.c` | 四轮 target/speed rpm/cmd（实际发电流）；`chassis_stop` 后 target/cmd归0 |
| `g_chassis_tune` | 同上 | volatile 运行态 SWD 注入 |
| `g_gimbal_dbg` | `gimbal_control_dr16.c` | ecd_raw/target_deg/actual_deg/speed_rpm/cmd/mode；`g_gimbal_tune/_fb` 用于 SWD |
| `g_pitch_dbg` | `pitch_control_dr16.c` | target_deg/actual_deg/vel_rad_s/tor_nm/state/mode |
| `g_vtx_dbg` | `vtx_control_dr16.c` | target_deg/actual_deg[2]/cmd[2]/servo_deg/servo_us；`g_vtx_tune/_fb` |
| `g_shoot_dbg` | `shoot_control_dr16.c` | target_deg/actual_deg/actual_rpm/cmd_out/state |
| 从板变量 | 从板 `README.md` | `g_gantry_dbg`（5项）、`g_gantry_x/z_tune_fb`、`g_friction_dbg`、`g_slave_board_dbg` |

- DR16失联：`dr16_task` 调 `robot_mode_update(NULL)` → ESTOP，各模块查 `robot_mode_get_perm()` 回零/失能；调试模式前先确认 `robot_mode_get()`。
- 主从在线：看 `g_board_dbg.online`、rx_seq是否递增、rx_status；从板看 `g_slave_board_dbg.rx_*`/`tx_*`。拨盘互锁默认被旁路，单独看从板 ready 并不直接阻止拨盘。

---

## 7. 目录地图

```text
HeavyRobotMainBoard/
├── README.md                     # 本封存版总说明
├── auto_tune_pos_swd.py          # 通用双环阶跃 SWD 调参；PRESETS = 实际可调边界
├── docs/README.md                # 历史架构规划草稿（已过时，仅供溯源）
├── component/comp_cmd/           # robot_mode(.c/.h) 模式仲裁、board_comm_def.h 协议、pos_tune.h 调参ABI
├── app/can_device/               # FDCAN1/2/3 设备注册：chassis、shoot、gimbal、pitch、vtx、board_comm
├── app/board_comm/               # 主板侧 0x300发送 / 0x301接收
├── app/chassis_dynamics/         # 全向轮逆运动学与质心偏置/力矩前馈模型
├── app/shoot_dynamics/           # 拨盘堵转检测/反转状态机
├── bsp/                          # H7 FDCAN/DWT/RTT/UART移植
├── modules/dr16/                 # DR16 解析/离线
├── modules/motor/dj_motor/       # 大疆 M3508/M2006/GM6020 组播收发、反馈解码与换算
├── modules/motor/dm_motor/       # 达妙 DM4310 参数读写/POS_SPD/使能失能/反馈
├── PID/pid_incremental/          # 增量式PID（底盘、摩擦轮等）
├── PID/pid_location/             # 位置式PID（Yaw/Pitch拨盘/图传/龙门架）
├── calculate/                    # 各机构控制（chassis、gimbal、pitch、vtx、shoot）
├── task/                         # chassis/dr16/gimbal/shoot任务
├── Core/ Drivers/ Middlewares/   # CubeMX和HAL/FreeRTOS
├── SEGGER/                       # RTT
├── CMakeLists.txt / CMakePresets.json / cmake/
├── STM32H723xG_ram_d1.ld         # 实际链接脚本；Flash脚本仅CubeMX默认
└── build/Debug/NewWorld.STM32H723VGT6.elf # 构建产物（.gitignore）
```

---

## 8. 构建与封存验证

环境：CMake ≥3.22、Ninja、`arm-none-eabi-gcc` GNU 14.3.1（STM32CubeCLT 验证）。在主板根目录：

```powershell
cmake --preset Debug --fresh
cmake --build --preset Debug --clean-first
```

封存时最终 clean-first：**79/79，0 error、0 warning**，退出码0；`DTCMRAM 1536 B / RAM_D1 81848 B / FLASH 102248 B`。日志 `build/Debug/README-final-build.log`。修改源码后若新增未定义符号/警告，先解决再烧录；本文档不会自动跟踪后续 PID 改动。

### 封存实际状态清单

- [x] 3×3 模式表；正常非调参 Yaw 全锁中，所有驾驶/开火模式底盘 rx 直控；GANTRY 底盘完全停止且调参不能绕过。
- [x] 底盘、Yaw GM6020已使能；Pitch DM4310已使能；拨盘 M3508已使能。
- [x] 自动调参安全钩子：主板 `g_gimbal_tune/_fb`、`g_vtx_tune/_fb` 已链接；`SAFE_TUNE_ENABLED=1` 可编译移除。
- [x] FDCAN3 主从通信及摇杆映射：`gantry_x←ch_ly`→从板 X(ID3/4)，`gantry_z←ch_ry`→从板 Z(ID1/2)；从板完成四电机独立低流回零与双环前馈/同步。
- [！] VTX 实际发力/舵机PWM关闭（调试用钩子和解算在）；拨盘当前旁路从板摩擦轮就绪互锁。
- 上电前核对供电、急停、C620/C610拨码与终端电阻；任何参数改动从安全低输出逐步验证，不以脚本结果或仿真代替实车验收。
