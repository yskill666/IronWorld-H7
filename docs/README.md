# （历史存档）RM 2027 重装机器人双板 STM32H7 系统架构草稿

> **[已归档 · 不再维护]** 本文是 2026-12-24 左右的前期架构规划，文中“规划/尚未实现/待联调”、旧的 M3508 龙门架、旧 CAN 分工、旧模式与旧 PID 参数均**不代表封存版固件**。最终实现、实际参数与后续 PID 调参请看仓库根目录 [README.md](../README.md)；从板见 HeavyRobotSlaveBoard 的根目录 README。以下正文仅保留作架构演进记录。

> **适用平台**：双达妙 H7 控制板（`DM-MC02` / `STM32H723VGT6`）
>
> **机械约束**：无滑环重装结构（云台 Yaw 采用软限位，不支持小陀螺）
>
> **仓库规划**：主从独立仓库管理（主板 `HeavyRobotMainBoard` → `IronWorld-H7.git`；从板 `HeavyRobotSlaveBoard` → 独立仓库）
>
> **当前状态（2026-12-24）**：`HeavyRobotMainBoard` 的 **4×M3508 麦轮底盘闭环**与 **DR16 遥控（UART5 + DMA）** 已在实板正常使用。其余机构与模块仍在规划中，详见第 8 节的实现状态。

> **说明**：架构图和下文标注为“目标蓝图 / 规划”的内容包含后续模块，不代表当前固件已实现；**与代码不一致处，以 `HeavyRobotMainBoard` 当前代码为准**。

![RM 2027 重装机器人双板 STM32H7 系统架构图（总体目标示意，含规划项）](architecture.png)

## 1. 总体系统架构（目标蓝图）

本机器人规划采用**双 STM32H723 主从分布式架构**。受限于无滑环机械结构，且自瞄链路对通信延迟与抖动敏感，与**视觉自瞄、姿态感知、云台跟踪和拨弹触发**强耦合的节点规划收口到**主板本地闭环**；**龙门架**与**摩擦轮**等相对独立、高电流或高通道占用的执行机构规划下沉至**从板**，两板之间仅通过 `FDCAN3` 交互轻量级指令与状态标志。

**裁判系统与电源管理模块（PMM）合一**为后续规划：统一负责全车各模块供电、按比赛规则执行断电惩罚，并通过常规串口向主板实时上报规则数据（底盘功率缓冲能量、17mm/42mm 枪口热量等）。

> 下面为总体目标架构的 Mermaid 描述，属于规划蓝图，当前仅主板底盘与 DR16 链路落地。

```mermaid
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
        CHASSIS["底盘机构<br/>4×M3508 (ID 1-4, 0x200)<br/>麦轮布局"]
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

    MAIN <-- "FDCAN3 · 0x300 / 0x301（规划）" --> SLAVE
    MAIN -- "FDCAN1 · 多组独立帧（规划）" --> GIMBAL
    MAIN -- "FDCAN2 · 0x200（已实现）" --> CHASSIS
    SLAVE -- "FDCAN1 · 0x200（规划）" --> GANTRY
    SLAVE -- "FDCAN2 · 0x200（规划）" --> FRIC
```

## 2. 主从板分工原则（规划）

| 维度 | 主控板（`HeavyRobotMainBoard`） | 从控板（`HeavyRobotSlaveBoard`） |
| ----- | ----- | ----- |
| **核心职责** | 已实现：DR16 接入、底盘运动学与四轮速度闭环；规划：整车状态机、裁判/视觉接入、云台 Yaw/Pitch、拨盘供弹、（可选）抬升 | 规划：龙门架 4 轴协调控制、摩擦轮定速闭环与就绪状态上报 |
| **外设接口** | 已使用：`FDCAN2`（底盘）、`UART5`（DR16）、`POWER_5V`；已初始化未接业务：`FDCAN1`、`FDCAN3`；预留：裁判 UART、VT13 / 视觉 / 陀螺仪 / 功耗计 | 规划：`FDCAN1/2/3`（无遥控器与视觉直连） |
| **控制耦合** | 当前由 `dr16Task` → `chassisTask` → `chassis_control_dr16` 完成本地闭环；视觉/IMU/云台/拨盘规划在主板本地 | 规划：目标摩擦轮转速配置在从板本地；主板仅下发使能位，从板回传 `friction_ready` |
| **工程隔离** | 独立仓库 `IronWorld-H7.git`，不使用跨板 `#ifdef` 混编 | 仍在规划；主板 `bsp/` 与链接脚本尚未同步到从板 |

## 3. CAN 总线与电机 ID 分配

三路 FDCAN 均按 **Classic CAN 1 Mbps** 配置（`FDCAN` 内核时钟 `104 MHz`，`NominalPrescaler=8, NominalSyncJumpWidth=3, NominalTimeSeg1=9, NominalTimeSeg2=3`）。当前固件初始化并启动三路 FDCAN，但只有 `FDCAN2` 接入了底盘电机业务。

### 3.1 主控板（`HeavyRobotMainBoard`）当前实现

| 总线 | 当前状态 | 用途 / 机构 | 代码中的实际配置 |
| ----- | ----- | ----- | ----- |
| `FDCAN2` | **已实现并实板正常使用** | 底盘 4×M3508 | `CHASSIS_CAN_BUS = BSP_CAN2`；控制帧 `0x200`，反馈帧 `0x201–0x204`；四轮 ID：`FL=1, FR=2, RL=3, RR=4`；方向反转均关闭 |
| `FDCAN1` | 底层就绪，暂无电机实例或控制业务 | 规划：Pitch / Yaw / 拨盘 / 可选抬升 | 已初始化并启动，`TxFifo=16`，接收路由 `RX_FIFO1`；业务待后续接入 |
| `FDCAN3` | 底层就绪，暂无板间通信任务 | 规划：主 ↔ 从板间通信 | 已初始化并启动，`TxFifo=16`，接收路由 `RX_FIFO0`；`board_comm` 未实现 |

`modules/motor/dj_motor` 是通用的大疆电机驱动/管理模块，代码中支持 `M3508`、`M2006`、`GM6020` 的路由推导、指令限幅与反馈换算；**当前实际注册到总线的只有底盘 4 个 `M3508`**。代码中没有 `DM4310P` 等达妙电机驱动实现，也没有云台/拨盘控制文件。

### 3.2 `FDCAN1` 后续规划明细（尚未实现）

| 总线 | 规划机构 | 电机型号 | 数量 | 规划电机 ID | 规划控制帧 ID | 规划反馈帧 ID |
| ----- | ----- | ----- | ----- | ----- | ----- | ----- |
| `FDCAN1` | Pitch 轴 | `DM4310P` | 1 | `0x01` | `0x01` | `0x11` |
| `FDCAN1` | 拨盘（供弹） | `M2006` | 1 | `1` | `0x200` | `0x201` |
| `FDCAN1` | Yaw 轴 | `GM6020` | 1 | `5` | `0x2FF` | `0x209` |
| `FDCAN1` | 抬升（可选） | `M2006` | 2 | `5, 6` | `0x1FF` | `0x205, 0x206` |

### 3.3 从控板（`HeavyRobotSlaveBoard`，规划，不在本仓库范围）

| 总线 | 用途 / 机构 | 电机型号 | 数量 | 电机 ID | 控制帧 ID | 反馈帧 ID |
| ----- | ----- | ----- | ----- | ----- | ----- | ----- |
| `FDCAN1` | 龙门架 | `M3508` | 4 | `1, 2, 3, 4` | `0x200` | `0x201–0x204` |
| `FDCAN2` | 摩擦轮 | `M3508` | 2 | `1, 2` | `0x200` | `0x201–0x202` |
| `FDCAN3` | 板间通信 | 主 ↔ 从 | — | — | `0x301`（从→主） | `0x300`（主→从） |

## 4. `DM-MC02`（STM32H723VGT6）硬件与底层配置

以下为 `HeavyRobotMainBoard` 当前 CubeMX 配置与底层实现；工程已通过全量编译（`0 error, 0 warning`），其中底盘闭环与 DR16 遥控已实板正常使用。

### 4.1 时钟与系统基础

| 配置项 | 参数 | 说明 |
| ----- | ----- | ----- |
| 外部晶振（HSE） | `24 MHz` | 板载晶振 |
| 主频（SYSCLK） | `520 MHz` | `PLL1: DIVM1=3, DIVN1=65, DIVP1=1, DIVQ1=5`；`main.c` 调用 `bsp_dwt_init(520U)` |
| 总线时钟 | `HCLK = 260 MHz`，`APB1–4 = 130 MHz` | `AHB` 与 `APB1/2/3/4` 均为 2 分频 |
| FDCAN 时钟 | `104 MHz`（`PLL1Q`） | 3 路 FDCAN 均为 Classic 1.000 Mbps，`FDCAN_MODE_NORMAL` |
| Cortex-M7 Cache | `ICache = Enabled`，`DCache = Disabled` | `main.c` 仅调用 `SCB_EnableICache()`；DMA 缓冲区放在 RAM_D1，不额外添加 Cache 维护代码 |
| HAL Timebase | `TIM4`（NVIC 优先级 `15`） | 避开 FreeRTOS SysTick |
| FreeRTOS Tick | `1000 Hz` | `configTICK_RATE_HZ = 1000`，1 tick = 1 ms |
| FreeRTOS Heap | `65535 B` | `configTOTAL_HEAP_SIZE = 65535`，CMSIS-RTOS2 动态创建任务使用 |
| SWD 调试口 | `PA13`（SWDIO）、`PA14`（SWCLK）、`GND`、`3V3` | 烧录与 Live Watch / RTT 调试 |

### 4.2 关键引脚与外设分配

| 外设 / 功能 | 引脚 | 关键参数 |
| ----- | ----- | ----- |
| 板载供电使能 | `PC15`（`POWER_5V`）、`PC14`（`POWER_24V_1`）、`PC13`（`POWER_24V_2`） | `MX_GPIO_Init()` 默认全部拉低；`USER CODE 2` 首先拉高 `POWER_5V` 给遥控接收机供电，`POWER_24V_1/2` 明确保持拉低 |
| `FDCAN1` | `PD0`（RX）/ `PD1`（TX） | `MessageRAMOffset = 0`，`StdFiltersNbr=8`，`RxFifo0=16`，`RxFifo1=8`，`TxFifoQueue=16`；接收路由 `RX_FIFO1`，NVIC 优先级 `5` |
| `FDCAN2` | `PB5`（RX）/ `PB6`（TX） | `MessageRAMOffset = 800`，`StdFiltersNbr=8`，`RxFifo0=16`，`RxFifo1=8`，`TxFifoQueue=16`；接收路由 `RX_FIFO0`，NVIC 优先级 `5` |
| `FDCAN3` | `PD12`（RX）/ `PD13`（TX） | `MessageRAMOffset = 1600`，`StdFiltersNbr=8`，`RxFifo0=16`，`RxFifo1=8`，`TxFifoQueue=16`；接收路由 `RX_FIFO0`，NVIC 优先级 `5` |
| `UART5`（DR16） | `PD2`（RX）/ `PC12`（TX，避让板载 IMU `SPI2_SCK/PB13`） | `100000` baud、`9 Bits (含偶校验)`、`Even`、`1 Stop`、`Receive Only`、`DMA1_Stream0` Circular、优先级 Low |

底层驱动当前边界：

- `bsp_can`：三路逻辑通道 `BSP_CAN1/2/3` 对应 `hfdcan1/2/3`；标准 ID `0x000–0x7FF` 范围全通，FDCAN1→FIFO1、FDCAN2/3→FIFO0。仅收发 Classic 数据帧（0–8 字节）；发送固定标准帧，`is_ext=true` 返回 `NOT_SUPPORT`；FIFO 满返回 `BUSY`。`bsp_can_init()` 只绑滤波器，`bsp_can_start()` 才启动并激活接收通知，启动后锁定订阅表。
- `bsp_uart`：当前句柄表只映射 `[BSP_UART5] = &huart5`，其余枚举号无硬件句柄。UART5 已启用循环 DMA 接收；软件双缓冲发送函数仍存在，但当前 `huart5` 没有 TX DMA（`hdmatx == NULL`），调用会返回 `INIT_ERR`。DR16 只使用接收通道。

### 4.3 内存域与链接脚本（防 CubeMX 覆盖方案）

STM32H723 的 `DTCMRAM` 无法被 `DMA1/DMA2` 直接访问。为保证 `UART5_RX` DMA 正常工作，项目将已改为 RAM_D1 的链接脚本独立保存为根目录下的 **`STM32H723xG_ram_d1.ld`**（`.data`/`.tdata`/`.tbss`/`.bss` 位于 `RAM_D1`，`._user_heap_stack` 保留在 `DTCMRAM`，`_estack` 仍在 DTCMRAM 顶端）。

根目录 `CMakeLists.txt` 用户区通过 `string(REPLACE "STM32H723xG_flash.ld" "STM32H723xG_ram_d1.ld" CMAKE_EXE_LINKER_FLAGS ...)` 替换 `-T` 参数，并为 `${CMAKE_PROJECT_NAME}` 设置 `LINK_DEPENDS` 指向 `${CMAKE_SOURCE_DIR}/STM32H723xG_ram_d1.ld`。`cmake/gcc-arm-none-eabi.cmake` 与 `cmake/stm32cubemx/CMakeLists.txt` 保持 CubeMX 生成内容。

> **维护保障**：此后即使 CubeMX 重新生成并覆盖默认的 `STM32H723xG_flash.ld`，构建系统仍使用 `STM32H723xG_ram_d1.ld`，无需手动恢复。当前链接验证：`_sdata = 0x24000000`、`_sbss = 0x24000088`、`s_uarts = 0x24011bac`（RAM_D1），`_estack = 0x20020000`（DTCMRAM）。

### 4.4 FreeRTOS 任务（CMSIS-RTOS2，当前实现）

| 任务名 | 入口函数 | 栈深度（字） | 优先级 | 当前状态与行为 |
| ----- | ----- | ----- | ----- | ----- |
| `defaultTask` | `StartDefaultTask` | `128` | `osPriorityNormal` | CubeMX 默认占位任务，循环 `osDelay(1)` |
| `dr16Task` | `dr16_task` | `1024` | `osPriorityAboveNormal1` | **已实现并实板正常**：绑定 `BSP_UART5`，订阅 DMA 空闲事件接收，等待任务通知解析 18 字节帧；60 ms 超时判离线并尝试恢复 RX |
| `chassisTask` | `chassis_task` | `1024` | `osPriorityAboveNormal` | **已实现并实板正常**：初始化四路速度环 PID 与运动学参数，循环调用 `Chassis_Mode()`，循环末 `vTaskDelay(pdMS_TO_TICKS(2U))` |

以下任务仅为规划，`Core/Src/freertos.c` 中尚未创建：`gimbalTask`（`gimbal_task`，1024 字，`osPriorityAboveNormal`）、`shootTask` / `commTask`（`shoot_task` / `board_comm_task`，1024 字，`osPriorityNormal`）。任务创建位于 `MX_FREERTOS_Init()`，由 `osKernelStart()` 启动调度。

## 5. 板间通信协议（`FDCAN3`，草案，尚未实现）

`FDCAN3` 底层已初始化，但当前代码没有 `board_comm` 模块、协议打包或定时收发任务。后续规划采用固定 8 字节标准帧，主从定时心跳交互并带超时掉线保护（超时后从板自动卸力停机）：

| 帧 ID | 方向 | 推荐频率 | 核心载荷规划 |
| ----- | ----- | ----- | ----- |
| `0x300` | 主板 → 从板 | `100–200 Hz` | 整车使能/安全急停位、摩擦轮使能标志位、龙门架目标模式/目标位姿或速度指令、心跳计数 |
| `0x301` | 从板 → 主板 | `100–200 Hz` | `friction_ready` 就绪标志位、龙门架到位/限位/故障状态位、从板在线心跳 |

## 6. 裁判系统、电源管理与扩展规划（均未实现）

1. **裁判系统 & 电源管理模块（RM 2027 协议 V1.0.0）**——规划。

   * 机器人 ID：红方重装 `1`（客户端 `0x0101`）/ 蓝方重装 `101`（客户端 `0x0165`）。

   * 常规串口（`115200`）上报 `0x0202`（`10 Hz`, 14 字节）缓冲能量与 17mm/42mm 热量数据，用于底盘功率限制与拨盘防超热。

   * 电源管理模块统一负责全车模块供电与违规断电惩罚；固件需在电机掉线恢复时执行平滑复位（清除积分饱和、目标值重对齐当前位置），防止复电瞬间猛冲。当前固件只控制 `POWER_5V` 与 `POWER_24V_1/2` 三个使能脚，没有裁判/功耗闭环。

2. **后续扩展模块**——规划。

   * **图传遥控 `VT13`**：`921600` baud（`0x0311`/`0x0310` Protobuf），与 DR16 共用统一控制指令出口。

   * **陀螺仪 IMU**：优先利用板载 `SPI2`（已为 `PB13` 留出引脚冲突避让）或外置 CAN IMU，供云台自稳与底盘航向解算。当前没有 IMU 驱动，`chassis_dynamics_set_attitude()` 尚无调用者。

   * **功耗计**：接入底盘/整车功率监控，配合裁判 `0x0202` 实现更精细的实时功率闭环。

   * **视觉计算单元（MiniPC）**：预留 USB/UART 接口与主板直连，实现自瞄目标角下发与弹道解算。

## 7. 固件框架与代码地图（以当前代码为准）

### 7.1 目录结构

```text
HeavyRobotMainBoard/
├── CMakeLists.txt                    # CubeMX 主工程 + 用户区：8 个自写子目录、RAM_D1 链接脚本替换
├── CMakePresets.json                 # Ninja Debug / Release 预设
├── NewWorld.STM32H723VGT6.ioc        # CubeMX 工程配置（唯一硬件配置源）
├── STM32H723xG_ram_d1.ld             # 实际使用的 RAM_D1 链接脚本（CubeMX 不覆盖）
├── STM32H723xG_flash.ld              # CubeMX 默认链接脚本（当前构建不使用）
├── startup_stm32h723xx.s             # 启动文件
├── cmake/
│   ├── gcc-arm-none-eabi.cmake       # 工具链与 CMAKE_EXE_LINKER_FLAGS（含原始 -T）
│   ├── starm-clang.cmake
│   └── stm32cubemx/CMakeLists.txt    # CubeMX 生成的源/库目标
├── Core/
│   ├── Inc/                          # CubeMX 生成头文件（main.h、FreeRTOSConfig.h、fdcan.h、usart.h 等）
│   └── Src/                          # main.c、freertos.c、fdcan.c、usart.c、dma.c、gpio.c、hal_msp 等
├── Drivers/                          # STM32H7 HAL 与 CMSIS（CubeMX 生成）
├── Middlewares/                      # FreeRTOS / CMSIS-RTOS2（CubeMX 生成）
├── SEGGER/
│   ├── Config/SEGGER_RTT_Conf.h
│   └── RTT/                          # SEGGER_RTT.c/.h、printf、ARMv7M 汇编实现
├── component/
│   ├── CMakeLists.txt
│   └── comp_cmd/comp_cmd.h           # 公共 err_t 与 OK/FAILED/PTR_NULL/... 错误码
├── bsp/
│   ├── CMakeLists.txt
│   ├── bsp_can/                      # bsp_can.c/.h：H7 FDCAN 封装（三路、订阅、过滤、收发）
│   ├── bsp_dwt/                      # bsp_dwt.c/.h：DWT CYCCNT 时间戳、延时和时间线
│   ├── bsp_log/                      # bsp_log.c/.h：RTT 日志、等级过滤、静态互斥锁
│   └── bsp_uart/                     # bsp_uart.c/.h：UART5 DMA 循环接收与回调分发
├── modules/
│   ├── CMakeLists.txt
│   ├── dr16/                         # dr16.c/.h：DR16 原始帧校验、归一化、在线/离线状态
│   └── motor/dj_motor/               # dj_motor_def.h、dj_motor_drv.c/.h、dj_motor_ctrl.c/.h
├── PID/
│   ├── CMakeLists.txt
│   ├── pid_incremental/              # 增量式 PID（底盘速度环当前使用）
│   └── pid_location/                 # 位置式 PID（算法库已编译，当前业务未调用）
├── app/
│   ├── CMakeLists.txt
│   ├── can_device/                   # can_device.c/.h：CAN 设备注册与总线启动总入口
│   └── chassis_dynamics/             # chassis_dynamics.c/.h：麦轮逆运动学、偏心权值、重力前馈
├── calculate/
│   ├── CMakeLists.txt
│   └── chassis_control_dr16/         # chassis_control_dr16.c/.h：DR16→底盘四轮控制
├── task/
│   ├── CMakeLists.txt
│   ├── chassis_task/                 # chassis_task.c/.h：2 ms 周期底盘任务
│   └── dr16_task/                    # dr16_task.c/.h：DR16 接收解析与离线恢复任务
└── docs/
    ├── README.md                     # 本文档
    └── architecture.png              # 总体目标架构图（含规划项，可能滞后于代码）
```

`build/` 为 CMake/Ninja 构建输出，已被 `.gitignore` 忽略，不属于源码框架；`Core/`、`Drivers/`、`Middlewares/`、`cmake/`、启动与 `.ioc` 为 CubeMX 生成/管理部分，自写业务仅在独立的八个目录（`component`、`SEGGER`、`bsp`、`PID`、`modules`、`app`、`calculate`、`task`）和根用户配置中。

### 7.2 分层职责与模块接口

| 层级 | 目录 | 当前实际职责与关键接口 |
| ----- | ----- | ----- |
| 生成/硬件基础 | `Core`、`Drivers`、`Middlewares` | 时钟、GPIO/DMA、FDCAN、UART5、FreeRTOS 内核与任务壳；`main.c` 的 USER CODE 2 完成启动前初始化；`freertos.c` 创建三个任务并定义 `chassis_task`/`dr16_task` 弱默认实现，被 `task/` 中强符号覆盖 |
| 公共组件 | `component` | `err_t` 错误码统一底层/模块/控制层返回值；`OK=0`，其余为 `FAILED`、`PTR_NULL`、`ARG_ERR`、`STATE_ERR`、`INIT_ERR`、`BUSY`、`TIMEOUT`、`FULL`、`NOT_FOUND`、`NO_BUFF`、`SIZE_ERR`、`OUT_OF_RANGE`、`PENDING`、`NOT_SUPPORT` |
| 板级支持 | `bsp` | `bsp_dwt` 提供 520 MHz 周期计数；`bsp_log` 通过 SEGGER RTT 输出（通道 0 Terminal、通道 1 为 1024 B 静态波形缓冲，默认等级 INFO，静态互斥锁，中断/关中断上下文拒绝写入）；`bsp_can` 两阶段初始化、最多 8 个订阅者/路；`bsp_uart` 当前仅 `BSP_UART5`、RX 环形 DMA 增量回调，TX API 因无 TX DMA 返回 `INIT_ERR` |
| 设备模块 | `modules` | `dr16`：UART5 18 字节帧、ISR 只做原始帧拷贝和任务通知，任务侧校验 364..1684 通道/拨杆并归一化，摇杆死区 0.03，60 ms 无合法帧判离线；`dj_motor`：M3508/M2006/GM6020 路由与限幅、反馈解码及单位换算、同组四槽“写齐再发”一帧、按总线仅占一个 `bsp_can` 订阅槽，反馈原始值在中断写入、浮点换算在任务侧 |
| 控制算法库 | `PID` | `pid_inc_*` 增量式与 `pid_loc_*` 位置式两套算法，可按位选配积分限幅、微分先行、梯形积分、变速积分、输出/微分滤波等改进项，时间基准来自 DWT；**当前底盘只使用 `pid_inc`**，`pid_loc` 尚未被业务调用 |
| 应用/设备管理 | `app` | `can_device_init()` = `bsp_can_init()` → `can_device_register_all()` → `bsp_can_start()`；当前注册表只调用 `chassis_control_init()`，失败进入 `Error_Handler()`。`chassis_dynamics` 输出顺序固定 `[FL, FR, RL, RR]`，提供麦轮逆运动学 `chassis_dynamics_inverse()`、质心偏心权重/单轮微调配置及坡度重力前馈；当前未接 IMU，姿态状态保持默认 0，前馈输出为 0 |
| 机构控制律 | `calculate` | `chassis_control_dr16`：初始化 FDCAN2 上的 `dj_motor_bus_t` 与 4 个 M3508，提供 `chassis_speed_pid_init()`、`Chassis_Mode()` 及预留云台跟随接口 `chassis_set_gimbal_yaw_norm()`/`chassis_set_follow_mode()`（暂无调用者） |
| 任务层 | `task` | `dr16Task` → `DR16_Init/Start/Update`，回调通过 `xTaskNotifyGiveFromISR` 唤醒；`chassisTask` → `chassis_speed_pid_init` 后循环 `Chassis_Mode()` 并延时 2 tick |
| 调试库 | `SEGGER` | RTT 非阻塞日志传输，供 `bsp_log` 使用；`LOG_INFO/DEBUG/...` 宏写终端通道，不依赖阻塞式 UART `printf` |

### 7.3 启动、中断与任务调用链

```text
main()
├── HAL_Init() → SystemClock_Config() → MX_GPIO/DMA/ADC/DAC/FDCAN1/FDCAN2/FDCAN3/UART5_Init()
├── USER CODE 2
│   ├── POWER_5V = SET；POWER_24V_1/POWER_24V_2 = RESET
│   ├── bsp_dwt_init(520U)
│   ├── bsp_log_init()                    // SEGGER_RTT_Init + 静态互斥锁，必须在调度器启动前
│   └── can_device_init()
│       ├── bsp_can_init()                // 仅配置标准 ID 全通过滤；FDCAN1→FIFO1，FDCAN2/3→FIFO0
│       ├── can_device_register_all()
│       │   └── chassis_control_init()
│       │       ├── dj_motor_bus_init(&s_chassis_bus, BSP_CAN2)
│       │       └── dj_motor_init × 4     // M3508：FL=1、FR=2、RL=3、RR=4，登记反馈路由
│       └── bsp_can_start()               // 启动 FDCAN1/2/3、激活 FIFO 新消息通知、锁定订阅
├── osKernelInitialize()
├── MX_FREERTOS_Init()                    // 创建 defaultTask、chassisTask、dr16Task
└── osKernelStart()
    ├── dr16Task: DR16_Init(&g_dr16, BSP_UART5) → DR16_Start（订阅并启动 UART5 循环 DMA RX）
    │             → 循环 DR16_Update(&g_dr16, 60 ms)，等待 ISR 任务通知并解析帧；超时/坏帧判离线
    └── chassisTask: chassis_speed_pid_init() → while(1) { Chassis_Mode(); vTaskDelay(2 ticks); }
```

中断到控制的关键数据流：

- **遥控上行**：UART5 RX DMA 环形缓冲 → `HAL_UARTEx_RxEventCallback()` 按 DMA 计数切出增量数据 → `DR16_RxCallback()` 仅接受 18 字节帧、保存快照并唤醒 `dr16Task` → `DR16_Update()` 校验/归一化写 `g_dr16.cmd` 与 `online` → `chassisTask` 调用 `DR16_GetCmd()` 取一致性快照。
- **底盘控制**：`Chassis_Mode()` 在 `g_dr16` 离线时调用 `chassis_stop()`；在线时仅左拨杆处于 `DR16_SW_MID` 才进入 `chassis_control()`，其余档位一律停车。控制中左摇杆 `ch_ly` 作前后、`-ch_lx` 作左右并经单位圆限幅；`ch_rx`（或启用跟随后的预留偏差）作旋转；逆运动学得出四轮目标转速并等比限幅，再逐轮增量 PID 加前馈、限幅后通过 `dj_motor_set_command()` 写命令；四轮同属 `0x200` 组，组内写齐后 `dj_motor_drv_send_group()` 打包 8 字节经 `bsp_can_send(BSP_CAN2, ...)` 发出。停车路径 `dj_motor_zero_and_flush()` 清零缓存并立即发全零帧。
- **电机反馈**：FDCAN2 RX FIFO0 新消息中断 → `HAL_FDCAN_RxFifo0Callback()` → `bsp_can` 分发 → `dj_motor_rx_callback()` 保存原始编码器/转速/电流/温度及时间戳 → 任务侧 `dj_motor_get_feedback()` 换算角度与输出轴角速度（`M3508` 减速比 `19:1`）。`bsp_can` 只把 Classic 数据帧交给订阅者，FD/远程帧读出后丢弃。

### 7.4 底盘当前实际参数与安全行为（`chassis_control_dr16.c`）

| 项目 | 当前代码值 / 行为 |
| ----- | ----- |
| CAN 通道与对象 | `CHASSIS_CAN_BUS = BSP_CAN2`；四轮 `M3508`，反馈 ID `0x201–0x204`，控制组 `DJ_MOTOR_GROUP_200 = 0x200` |
| 轮位与电机 ID | 输出顺序 `[FL, FR, RL, RR]`，对应电机 ID `[1, 2, 3, 4]`；`CHASSIS_REV_FL/FR/RL/RR` 均为 `false` |
| 运动学 | `chassis_dynamics_inverse()` 麦轮逆运动学；当前参数 `half_wheelbase_m=0.21`、`half_track_m=0.25`、`dx_m=-0.20`、`dy_m=0.0`、`com_gain=0`、`k_trim={1,1,1,1}`，即当前不启用偏心补偿 |
| 速度限制 | 左摇杆平移上限系数 `7071 rpm`、自转 `5000 rpm`、四轮目标等比限幅 `5000 rpm` |
| 速度环 | 四轮独立增量式 PID：`kp=12.0, ki=50.0, kd=0`，`max_out=12000`，`deadband=0`，`improve=NONE`；反馈为转子转速 `speed_rpm` |
| 电流与保护 | 目标控制量再叠加前馈并限幅到 `±16384`（M3508/C620 原始电流指令范围）；驾驶使能 `CHASSIS_ACTUATION_ENABLED=1`（当前实际发电流） |
| 遥控失联/档位保护 | `DR16_GetCmd()` 返回离线 → `chassis_stop()`；左拨杆非 `MID` → `chassis_stop()`；停车会清目标并立即下发/刷出全零控制帧 |
| 云台跟随 | `s_follow_gimbal` 默认 `false`；`chassis_set_gimbal_yaw_norm()`、`chassis_set_follow_mode()` 为预留接口，当前没有任务或模块调用 |
| 调试输出 | `CHASSIS_SCOPE_ENABLE=1`，每个控制周期用 `LOG_INFO("CHASSIS", ...)` 输出四轮目标/反馈转速；`g_chassis_dbg` 保留最近目标、反馈、指令快照供 Live Watch |

### 7.5 团队编码约束

* **条件判断规范**：每个 `if` 只判断单一条件，避免冗长的 `||` / `&&` 复合链。

* **内存与调试规范**：业务代码不自行使用 `malloc` 动态分配（FreeRTOS 内核堆由 CMSIS 配置），避免多层指针间接引用；状态与调试数据使用扁平全局结构体（如 `g_dr16`、`g_chassis_dbg`），便于 Live Watch 实时观测；可调参数以宏或 `static const` 集中置于 `.c` 顶部。

* **开发节奏**：一次只推进一个模块，修改 `.c` 时同步更新 `.h`，每完成一个可验证阶段即用中文 commit message 提交 Git。

## 8. 联调进度与后续路线

1. **已完成——主板底层移植与框架建立**：FDCAN、DMA 环形串口、DWT、RTT 日志、FreeRTOS 任务建立；独立 `STM32H723xG_ram_d1.ld` 防 CubeMX 覆盖，使全局缓冲与 `s_uarts` 位于 DMA 可访问的 RAM_D1；全量编译 0 error / 0 warning。

2. **已完成——DR16 遥控与 FDCAN2 底盘闭环（实板正常使用）**：UART5 DMA 接收 DR16，`dr16Task` 在线解析；`chassisTask` 驱动四路 M3508 完成逆运动学、增量式速度环、整车/停车保护；当前实际轮位映射为 `FL=1、FR=2、RL=3、RR=4`，`chassis_dynamics` 输出符号已按实车方向修正。

3. **下一阶段——主板 `FDCAN1` 上装**：依次开发并单测 `gimbal_control`（Yaw `GM6020` + 底盘跟随）→ 拨盘 `M2006`（角度环 + 防卡弹）→ 可选抬升 `2×M2006` → `dm_motor`（Pitch `DM4310P`）；当前这些文件/驱动尚未创建，FDCAN1 仅有底层。

4. **后续——双板联调**：实现 `board_comm` 打通 `FDCAN3` `0x300`/`0x301`，联调从板龙门架 `4×M3508` 与摩擦轮 `2×M3508`；主板验证过的 `bsp/` 与链接脚本再同步到 HeavyRobotSlaveBoard 独立仓库。

5. **后续——赛场扩展**：接入裁判系统串口（`0x0202` 功率/热量保护）、`VT13`、陀螺仪 IMU、功耗计与视觉自瞄。
