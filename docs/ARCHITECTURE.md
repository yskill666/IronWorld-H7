# RM 2027 重装机器人（Heavy Robot）双板 STM32H7 系统架构文档

> **适用平台**：双达妙 H7 控制板（`DM-MC02` / `STM32H723VGT6`）
>
> **机械约束**：无滑环重装结构（云台 Yaw 采用软限位，不支持小陀螺）
>
> **仓库规划**：主从独立仓库管理（主板 `HeavyRobotMainBoard` → `IronWorld-H7.git`；从板 `HeavyRobotSlaveBoard` → 独立仓库）

![RM 2027 重装机器人双板 STM32H7 系统架构图](architecture.png)

## 1. 总体系统架构

本机器人采用**双 STM32H723 主从分布式架构**。受限于无滑环机械结构，且自瞄链路对通信延迟与抖动敏感，所有与**视觉自瞄、姿态感知、云台跟踪和拨弹触发**强耦合的节点全部收口到**主板本地闭环**；**龙门架**与**摩擦轮**等相对独立、高电流或高通道占用的执行机构下沉至**从板**，两板之间仅通过 `FDCAN3` 交互轻量级指令与状态标志。

**裁判系统与电源管理模块（PMM）合一**：统一负责全车各模块供电、按比赛规则执行断电惩罚，并通过常规串口向主板实时上报规则数据（底盘功率缓冲能量、17mm/42mm 枪口热量等）。

```
flowchart TB
    subgraph EXT["输入、感知与供电 / 裁判系统"]
        RC["遥控器 / 图传<br/>DR16（当前） / VT13（预留）"]
        VIS["视觉计算单元（可选）<br/>MiniPC · 自瞄/导航"]
        SEN["扩展传感器（规划）<br/>陀螺仪 IMU / 功耗计"]
        REF["裁判系统 / 电源管理模块（合一）<br/>全车模块供电 · 规则数据 · 断电惩罚"]
    end

    subgraph CTRL["双 H7 控制系统（DM-MC02 / STM32H723VGT6）"]
        MAIN["主控板 HeavyRobotMainBoard<br/>520 MHz · IronWorld-H7<br/>底盘 / 云台 / 拨盘 / 遥控 / 裁判 / 视觉"]
        SLAVE["从控板 HeavyRobotSlaveBoard<br/>520 MHz · 独立仓库<br/>龙门架 / 摩擦轮定速闭环"]
    end

    subgraph ACT_M["主控执行机构"]
        GIMBAL["云台与拨弹机构<br/>Pitch: DM4310P (0x01/0x11)<br/>Yaw: GM6020 (ID 5, 0x2FF)<br/>拨盘: M2006 (ID 1, 0x200)<br/>抬升(可选): 2×M2006 (ID 5-6, 0x1FF)"]
        CHASSIS["底盘机构<br/>4×M3508 (ID 1-4, 0x200)<br/>麦轮顶 O 底 X 布局"]
    end

    subgraph ACT_S["从控执行机构"]
        GANTRY["龙门架机构<br/>4×M3508 (ID 1-4, 0x200)<br/>前后轴 ×2 + 上下轴 ×2"]
        FRIC["发射机构（摩擦轮）<br/>2×M3508 (ID 1-2, 0x200)<br/>本地定速闭环"]
    end

    RC -- "UART5 (100kbps) / VT13 (921600)" --> MAIN
    VIS <-. "USB / UART（预留）" .-> MAIN
    SEN -. "SPI2 / CAN（预留）" .-> MAIN
    REF -- "UART (115200) 规则数据" --> MAIN
    REF -. "全车供电 / 断电惩罚" .-> CTRL
    REF -. "机构供电 / 断电惩罚" .-> ACT_M
    REF -. "机构供电 / 断电惩罚" .-> ACT_S

    MAIN <-- "FDCAN3 · 0x300 / 0x301" --> SLAVE
    MAIN -- "FDCAN1 · 多组独立帧" --> GIMBAL
    MAIN -- "FDCAN2 · 0x200" --> CHASSIS
    SLAVE -- "FDCAN1 · 0x200" --> GANTRY
    SLAVE -- "FDCAN2 · 0x200" --> FRIC

```

## 2. 主从板分工原则

| 维度 | 主控板（`HeavyRobotMainBoard`） | 从控板（`HeavyRobotSlaveBoard`） | 
| ----- | ----- | ----- | 
| **核心职责** | 整车状态机、遥控/裁判/视觉接入、底盘运动学与闭环、云台 Yaw/Pitch、拨盘供弹、（可选）抬升 | 龙门架 4 轴协调控制、摩擦轮定速闭环与就绪状态上报 | 
| **外设接口** | `FDCAN1/2/3`、`UART5`（DR16）、裁判 UART、预留 VT13 / 视觉 / 陀螺仪 / 功耗计 | `FDCAN1/2/3`（无遥控器与视觉直连） | 
| **控制耦合** | 自瞄、IMU、云台、拨盘全在主板本地闭环，消除跨板通信抖动 | 目标摩擦轮转速配置在从板本地；主板仅下发使能位，从板回传 `friction_ready` | 
| **工程隔离** | 独立仓库 `IronWorld-H7.git`，不使用跨板 `#ifdef` 混编 | 主板底层硬件验证通过后，同步已验证的 H7 `bsp/` 与链接脚本，建立独立仓库 | 

## 3. 全车 CAN 总线与电机 ID 分配

全车所有 CAN 总线均配置为 **Classic CAN 1 Mbps**（`FDCAN` 时钟 `104 MHz`，`Prescaler=8, SJW=3, Seg1=9, Seg2=3`）。主板 `FDCAN1` 挂载的 4 类机构分别占用独立控制帧 ID，互不冲突。

### 3.1 主控板（`HeavyRobotMainBoard`）

| 总线 | 用途 / 机构 | 电机型号 | 数量 | 电机 ID | 控制帧 ID | 反馈帧 ID | 备注 | 
| ----- | ----- | ----- | ----- | ----- | ----- | ----- | ----- | 
| `FDCAN1` | Pitch 轴 | `DM4310P` | 1 | `0x01` | `0x01` | `0x11` | 靠近电源口侧 CAN；MIT/位置速度控制 | 
| `FDCAN1` | 拨盘（供弹） | `M2006` | 1 | `1` | `0x200` | `0x201` | 角度环 + 卡弹反转保护 | 
| `FDCAN1` | Yaw 轴 | `GM6020` | 1 | `5` | `0x2FF` | `0x209` | 无滑环，软件角度限位 | 
| `FDCAN1` | 抬升（可选） | `M2006` | 2 | `5, 6` | `0x1FF` | `0x205, 0x206` | 预留独立控制组，与前三者无冲突 | 
| `FDCAN2` | 底盘麦轮 | `M3508` | 4 | `1, 2, 3, 4` | `0x200` | `0x201–0x204` | 新底盘上车需复核实测轮号与顶 O 底 X 装法 | 
| `FDCAN3` | 板间通信 | 主 ↔ 从 | — | — | `0x300`（主→从） | `0x301`（从→主） | 8 字节紧凑协议 | 

### 3.2 从控板（`HeavyRobotSlaveBoard`）

| 总线 | 用途 / 机构 | 电机型号 | 数量 | 电机 ID | 控制帧 ID | 反馈帧 ID | 备注 | 
| ----- | ----- | ----- | ----- | ----- | ----- | ----- | ----- | 
| `FDCAN1` | 龙门架 | `M3508` | 4 | `1, 2, 3, 4` | `0x200` | `0x201–0x204` | 前后轴 ×2 + 上下轴 ×2 | 
| `FDCAN2` | 摩擦轮 | `M3508` | 2 | `1, 2` | `0x200` | `0x201–0x202` | 成对反旋，转速设定在从板本地 | 
| `FDCAN3` | 板间通信 | 从 ↔ 主 | — | — | `0x301`（从→主） | `0x300`（主→从） | 定时上报 `friction_ready` 与龙门架状态 | 

## 4. `DM-MC02`（STM32H723VGT6）硬件与底层配置

以下配置已在 `HeavyRobotMainBoard` 上完成 CubeMX 配置、底层移植与全量编译验收（`0 error, 0 warning`）。

### 4.1 时钟与系统基础

| 配置项 | 参数 | 说明 | 
| ----- | ----- | ----- | 
| 外部晶振（HSE） | `24 MHz` | 板载晶振 | 
| 主频（SYSCLK） | `520 MHz` | `PLL1: DIVM1=3, DIVN1=65, DIVP1=1, DIVQ1=5`；`bsp_dwt_init(520U)` | 
| 总线时钟 | `HCLK = 260 MHz`，`APB1–4 = 130 MHz` | — | 
| FDCAN 时钟 | `104 MHz`（`PLL1Q`） | 3 路 FDCAN 均为 `1.000 Mbps` | 
| Cortex-M7 Cache | `ICache = Enabled`，`DCache = Disabled` | 关闭 DCache，简化 DMA 一致性管理 | 
| HAL Timebase | `TIM4`（NVIC 优先级 `15`） | 避开 FreeRTOS SysTick | 
| SWD 调试口 | `PA13`（SWDIO）、`PA14`（SWCLK）、`GND`、`3V3` | 烧录与 Live Watch / RTT 调试 | 

### 4.2 关键引脚与外设分配

| 外设 / 功能 | 引脚 | 关键参数 | 
| ----- | ----- | ----- | 
| 板载供电使能 | `PC15`（`POWER_5V`）、`PC14`（`POWER_24V_1`）、`PC13`（`POWER_24V_2`） | 开机拉高 `POWER_5V` 为接收机供电；`POWER_24V_1/2` 默认拉低 | 
| `FDCAN1` | `PD0`（RX）/ `PD1`（TX） | `MessageRAMOffset = 0`，`TxFifo = 16`，接收路由至 `RX_FIFO1`，NVIC 优先级 `5` | 
| `FDCAN2` | `PB5`（RX）/ `PB6`（TX） | `MessageRAMOffset = 800`，`TxFifo = 16`，接收路由至 `RX_FIFO0`，NVIC 优先级 `5` | 
| `FDCAN3` | `PD12`（RX）/ `PD13`（TX） | `MessageRAMOffset = 1600`，`TxFifo = 16`，接收路由至 `RX_FIFO0`，NVIC 优先级 `5` | 
| `UART5`（DR16） | `PD2`（RX）/ `PC12`（TX，避让板载 IMU `SPI2_SCK/PB13`） | `100000` baud、`9 Bits (含偶校验)`、`Even`、`1 Stop`、`Receive Only`、`DMA1_Stream0` Circular | 

### 4.3 内存域与链接脚本（防 CubeMX 覆盖方案）

STM32H723 的 `DTCMRAM` 无法被 `DMA1` 直接访问。为保证 `UART5_RX` DMA 正常工作，项目已将迁移至 **320 KB AXI SRAM（`RAM_D1`，起始 `0x24000000`）** 的链接脚本独立保存为根目录下的 **`STM32H723xG_ram_d1.ld`**（`.data`/`.tdata`/`.tbss`/`.bss` 位于 `RAM_D1`，`._user_heap_stack` 保留在 `DTCMRAM`），并在根目录 `CMakeLists.txt` 用户区通过 `string(REPLACE "STM32H723xG_flash.ld" "STM32H723xG_ram_d1.ld" CMAKE_EXE_LINKER_FLAGS ...)` 替换 `-T` 参数并绑定 `LINK_DEPENDS`。

> **维护保障**：此后即使 CubeMX 重新生成并覆盖默认的 `STM32H723xG_flash.ld` 与 `cmake/gcc-arm-none-eabi.cmake`，构建系统仍会自动使用 `STM32H723xG_ram_d1.ld`，无需手动恢复。

### 4.4 FreeRTOS 任务规划（CMSIS_V2，`TOTAL_HEAP_SIZE = 65535`）

| 任务名 | 入口函数 | 栈大小（Words） | 优先级 | 状态 | 
| ----- | ----- | ----- | ----- | ----- | 
| `dr16Task` | `dr16_task` | `1024` | `osPriorityAboveNormal1` | 已建立并编译通过 | 
| `chassisTask` | `chassis_task` | `1024` | `osPriorityAboveNormal` | 已建立并编译通过 | 
| `gimbalTask`（规划） | `gimbal_task` | `1024` | `osPriorityAboveNormal` | 底盘上车验收后接入 | 
| `shootTask` / `commTask`（规划） | `shoot_task` / `board_comm_task` | `1024` | `osPriorityNormal` | 按模块逐个接入 | 

## 5. 板间通信协议（`FDCAN3`，草案）

`FDCAN3` 采用固定 8 字节标准帧，主从定时心跳交互并带超时掉线保护（超时后从板自动卸力停机）：

| 帧 ID | 方向 | 推荐频率 | 核心载荷规划 | 
| ----- | ----- | ----- | ----- | 
| `0x300` | 主板 → 从板 | `100–200 Hz` | 整车使能/安全急停位、摩擦轮使能标志位、龙门架目标模式/目标位姿或速度指令、心跳计数 | 
| `0x301` | 从板 → 主板 | `100–200 Hz` | `friction_ready` 就绪标志位、龙门架到位/限位/故障状态位、从板在线心跳 | 

## 6. 裁判系统、电源管理与扩展规划

1. **裁判系统 & 电源管理模块（RM 2027 协议 V1.0.0）**

   * 机器人 ID：红方重装 `1`（客户端 `0x0101`）/ 蓝方重装 `101`（客户端 `0x0165`）。

   * 常规串口（`115200`）上报 `0x0202`（`10 Hz`, 14 字节）缓冲能量与 17mm/42mm 热量数据，用于底盘功率限制与拨盘防超热。

   * 电源管理模块统一负责全车模块供电与违规断电惩罚；固件需在电机掉线恢复时执行平滑复位（清除积分饱和、目标值重对齐当前位置），防止复电瞬间猛冲。

2. **后续扩展模块**

   * **图传遥控 `VT13`**：`921600` baud（`0x0311`/`0x0310` Protobuf），与 DR16 共用统一控制指令出口。

   * **陀螺仪 IMU**：优先利用板载 `SPI2`（已为 `PB13` 留出引脚冲突避让）或外置 CAN IMU，供云台自稳与底盘航向解算。

   * **功耗计**：接入底盘/整车功率监控，配合裁判 `0x0202` 实现更精细的实时功率闭环。

   * **视觉计算单元（MiniPC）**：预留 USB/UART 接口与主板直连，实现自瞄目标角下发与弹道解算。

## 7. 固件分层与编码规范

### 7.1 目录分层

```
HeavyRobotMainBoard/
├── Core/           # CubeMX 生成代码（仅在 USER CODE 区修改）
├── bsp/            # 板级支持包：bsp_can (FDCAN)、bsp_uart (DMA)、bsp_dwt、bsp_log
├── component/      # 通用组件与跨层指令结构（comp_cmd）
├── PID/            # 位置式 / 增量式 PID（已完成 5 项算法缺陷修复）
├── modules/        # 外设与执行器驱动：dr16、dj_motor、（后续 dm_motor、referee）
├── app/            # 器件管理与运动学：can_device、chassis_dynamics、（后续 board_comm）
├── calculate/      # 机构控制律：chassis_control_dr16、（后续 gimbal_control、feeder_control）
├── task/           # FreeRTOS 任务层：dr16_task、chassis_task、（后续 gimbal_task）
└── SEGGER/         # RTT 实时日志输出

```

### 7.2 团队编码约束

* **条件判断规范**：每个 `if` 只判断单一条件，避免冗长的 `||` / `&&` 复合链。

* **内存与调试规范**：禁止 `malloc` 动态分配，禁止多层指针间接引用；状态与调试数据使用扁平全局结构体（如 `g_dr16`、`g_chassis_dbg`、`g_gimbal_dbg`），便于 Live Watch 实时观测；可调参数以 `static const` 集中置于 `.c` 顶部。

* **开发节奏**：一次只推进一个模块，修改 `.c` 时同步更新 `.h`，每完成一个可验证阶段即用中文 commit message 提交 Git。

## 8. 分阶段联调路线图

1. **阶段 1（当前）**：提交 `HeavyRobotMainBoard` 至 `IronWorld-H7.git`，SWD 烧录实板验收 `POWER_5V`、DR16 在线（`g_dr16.online == true`）、RTT 日志与无 HardFault。

2. **阶段 2（新底盘到货）**：接入 `FDCAN2`，确认麦轮**顶 O 底 X**装法与 4 路 `M3508` 实测 ID，完成 H7 底盘闭环联调；验收通过后将 H7 `bsp/` 与 `.ld` 同步至 `HeavyRobotSlaveBoard` 并建仓。

3. **阶段 3（主板 `FDCAN1` 上装）**：依次开发并单测 `gimbal_control`（Yaw `GM6020` + 底盘跟随）→ 拨盘 `M2006`（角度环 + 防卡弹）→ 可选抬升 `2×M2006` → `dm_motor`（Pitch `DM4310P`）。

4. **阶段 4（双板联调）**：打通 `FDCAN3` `board_comm`（`0x300`/`0x301`），联调从板龙门架 `4×M3508` 与摩擦轮 `2×M3508`。

5. **阶段 5（赛场扩展）**：接入裁判系统串口（`0x0202` 功率/热量保护）、`VT13`、陀螺仪 IMU、功耗计与视觉自瞄。
