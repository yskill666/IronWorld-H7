/**
 * @file vtx_control_dr16.c
 * @brief 图传抬升（2×M2006 + PWM 舵机）控制实现
 *
 * @details
 * 硬件映射：
 *   - 左升降 M2006：FDCAN1，设备 ID 5 → 控制组 0x1FF 槽 0，反馈帧 0x205；
 *   - 右升降 M2006：FDCAN1，设备 ID 6 → 控制组 0x1FF 槽 1，反馈帧 0x206；
 *   - 升降两颗电机共用 0x1FF 一帧控制数据，且由 dj_motor 模块统一打包发送；
 *   - 舵机：CubeMX 已配置的 50 Hz PWM 定时器通道（默认编译开关关闭，仅算调试值）。
 *
 * 控制结构（每颗升降电机各有一套）：
 *   外环 pid_angle：目标输出轴角度(deg) − 实际多圈角度(deg) → 目标转子转速(rpm)；
 *   内环 pid_speed：目标转速(rpm) − 实测转子转速(rpm) → C610 电流指令；
 *   两轮目标角度相同，但编码器方向与安装方向独立处理，因此能同步抬升/下降。
 *
 * 安全设计：
 *   - 模式权限来自 robot_mode_get_perm()，全局急停/失权/遥控离线立即刷零；
 *   - 未使能或尚未上线时不发位置目标，只保持目标角并准备接管；
 *   - 首次进入工作态且两轮在线时，用两路实际角度平均值对齐目标，避免目标突变导致猛冲；
 *   - 任一升降电机离线时，整组 0x1FF 输出全零指令。
 */
#include "vtx_control_dr16.h"

#include "dr16.h"
#include "dr16_task.h"
#include "main.h"
#include "pos_tune.h"
#include "robot_mode.h"

/* ==================== 编译开关（首测安全配置） ==================== */

#define VTX_ACTUATION_ENABLED   (0) /* 0: 只解算不发电流；1: 正常发力 */
#define VTX_SERVO_PWM_ENABLED   (0) /* 1: 启用 CubeMX 50Hz PWM 定时器 */

/*
 * 舵机硬件输出只在 VTX_SERVO_PWM_ENABLED=1 时参与编译。
 * 前置条件：CubeMX 已配置 TIM1_CH1 为 50 Hz PWM 且计数时基使比较值对应 1 us；
 * 当前主板尚未生成 tim.h/htim1，因此默认保持 0，先只观察 g_vtx_dbg.servo_us。
 */
#if VTX_SERVO_PWM_ENABLED
#include "tim.h"
#define VTX_SERVO_HTIM          (&htim1)       /* 舵机使用的定时器句柄 */
#define VTX_SERVO_CHANNEL       TIM_CHANNEL_1  /* 舵机使用的定时器通道 */
#endif

/* ==================== 可调参数集中配置 ==================== */

/**
 * @brief 图传抬升/舵机的全部可调参数
 *
 * 上电首测前建议逐项核对：电机 ID、安装方向、升降上下限、舵机机械安全范围。
 */
typedef struct
{
    uint8_t  motor_id[VTX_LIFT_MOTOR_COUNT]; /* 两颗 M2006 的设备 ID（拨码 ID），决定控制槽位与反馈 ID */
    bool     reversed[VTX_LIFT_MOTOR_COUNT]; /* 单颗电机逻辑方向取反：true 时指令/反馈同时取反 */
    float    lift_min_deg;                   /* 升降目标下限（输出轴多圈角度，deg） */
    float    lift_max_deg;                   /* 升降目标上限（输出轴多圈角度，deg） */
    float    lift_dps;                       /* 升降档满杆目标积分速度（输出轴 deg/s） */
    float    servo_min_deg;                  /* 舵机软件下限角（deg，逻辑0..180） */
    float    servo_max_deg;                  /* 舵机软件上限角（deg，逻辑0..180） */
    float    servo_init_deg;                 /* 上电/初始化默认舵机角（deg） */
    float    servo_dps;                      /* 舵机档满杆角速度（deg/s） */
    float    dt_s;                           /* 积分调用周期（s），与 gimbal_task 的 2 ms 对齐 */
    float    deadband;                       /* 右摇杆回中死区（归一化通道值） */
    float    cmd_max;                        /* 升降电流指令绝对值上限（C610 原始值） */
    uint32_t offline_ms;                     /* 升降电机反馈离线超时（ms），超时即判不在线 */
} vtx_cfg_t;

static const vtx_cfg_t s_vtx_cfg =
{
    .motor_id       = {5U, 6U},      /* FDCAN1 组 0x1FF 槽 0/1，反馈 0x205/0x206 */
    .reversed       = {false, true}, /* 左正向、右逻辑取反，使两轮反馈/指令统一到同一抬升方向 */
    .lift_min_deg   = 0.0f,          /* 升降软下限：输出轴 0° */
    .lift_max_deg   = 720.0f,        /* 升降软上限：输出轴两圈 720°，机械上限实测后再调小/放宽 */
    .lift_dps       = 180.0f,        /* 满杆升降目标变化率：180°/s，2 ms 每步约 0.36° */
    .servo_min_deg  = 20.0f,         /* 舵机软件下限 20°，避免顶机械死点 */
    .servo_max_deg  = 160.0f,        /* 舵机软件上限 160° */
    .servo_init_deg = 90.0f,         /* 默认中位 90°，对应 1500 us */
    .servo_dps      = 90.0f,         /* 满杆舵机目标变化率：90°/s，2 ms 每步约 0.18° */
    .dt_s           = 0.002f,        /* 2 ms 控制周期，对应 gimbal_task 的 vTaskDelay(2 ticks) */
    .deadband       = 0.05f,         /* 右摇杆 5% 死区，防止回中漂移导致缓动 */
    .cmd_max        = 6000.0f,       /* 电流指令限幅 ±6000（M2006/C610 协议限值以内） */
    .offline_ms     = 50U,           /* 50 ms 收不到反馈判离线，整组卸力刷零 */
};

/* ==================== 编码器换算常量 ==================== */

/** 半圈计数：用于判断相邻两拍原始值是否跨过 0/8191 边界（4096） */
static const int32_t s_half_ecd = (int32_t)(DJ_MOTOR_ENCODER_RESOLUTION / 2U);

/**
 * 单个编码器计数对应的输出轴角度：
 * 转子一圈 8192 计数，经 M2006 减速比 36:1 后输出轴转 360°，
 * 即每编码器计数 = 360 / (8192 × 36) deg。
 */
static const float s_ecd_to_out_deg =
    360.0f / ((float)DJ_MOTOR_ENCODER_RESOLUTION * DJ_MOTOR_M2006_REDUCTION_RATIO);

/* ==================== 静态对象与调试量 ==================== */

static vtx_ctrl_t s_vtx; /* 图传控制单实例（.bss，位于 RAM_D1） */
vtx_dbg_t g_vtx_dbg;     /* Live Watch 可观测的扁平调试量 */

#if SAFE_TUNE_ENABLED
__attribute__((used)) pos_tune_t    g_vtx_tune    = {0};
__attribute__((used)) pos_tune_fb_t g_vtx_tune_fb = {0};
static uint32_t s_vtx_tune_last_seq = 0U;
#endif

/*
 * 升降外环位置 PID：
 *   kp = 150 deg误差→rpm 比例，ki = 30 仅作小幅积分消除静差，kd = 0；
 *   输出限幅 2000 rpm，误差死区 0.2° 避免到位后来回抖；
 *   开启 PID_LOC_IMPROVE_INTEGRAL_LIMIT：积分累计项限幅 ±600，并在输出饱和且
 *   积分仍会加深饱和时停止本拍积分（抗饱和）。
 */
static const pid_loc_cfg_t s_angle_pid_cfg =
{
    .kp             = 150.0f,
    .ki             = 30.0f,
    .kd             = 0.0f,
    .max_out        = 2000.0f,
    .deadband       = 0.2f,
    .improve        = PID_LOC_IMPROVE_INTEGRAL_LIMIT,
    .integral_limit = 600.0f,
};

/*
 * 升降内环速度 PID：
 *   kp = 12 rpm误差→电流原始值，ki/kd = 0（纯比例，避免内环积分拖慢响应）；
 *   输出限幅 6000，与最终电流指令限幅一致，无死区、无附加改进项。
 */
static const pid_loc_cfg_t s_speed_pid_cfg =
{
    .kp             = 12.0f,
    .ki             = 0.0f,
    .kd             = 0.0f,
    .max_out        = 6000.0f,
    .deadband       = 0.0f,
    .improve        = PID_LOC_IMPROVE_NONE,
};

/* ==================== 内部辅助函数 ==================== */

/**
 * @brief 把浮点值钳位到闭区间 [min_v, max_v]
 * @return 限幅后的值
 */
static float clamp_range(float val, float min_v, float max_v)
{
    if (val < min_v)
    {
        return min_v;
    }
    if (val > max_v)
    {
        return max_v;
    }
    return val;
}

/**
 * @brief 对归一化右摇杆输入做回中死区处理
 * @return 绝对值不超过 deadband 时输出 0，否则原样返回（保留比例，不做死区外重映射）
 */
static float apply_deadband(float x)
{
    if (x > s_vtx_cfg.deadband)
    {
        return x;
    }
    if (x < -s_vtx_cfg.deadband)
    {
        return x;
    }
    return 0.0f;
}

/**
 * @brief 用单圈编码器反馈更新多圈输出轴角度
 * @param enc      单颗电机的编码器累加状态
 * @param raw_ecd  本拍 C610 反馈的原始编码器值（0..8191）
 * @param reversed 该电机逻辑方向是否取反
 * @return 相对首拍基准、按逻辑方向统一后的输出轴累计角度（deg，可正可负、可多圈）
 *
 * 步进：
 *   1. 第一拍只记录 last_ecd 并清零 total_ecd，作为零点基准，返回 0°；
 *   2. 计算相邻两拍差值，若差值超过半圈说明跨过 0/8191 边界，折回 ±4096 内；
 *   3. 反向安装时把增量取反，再累加到 total_ecd；
 *   4. 乘 s_ecd_to_out_deg 转成 M2006 输出轴角度（已含 36:1 减速比）。
 */
static float vtx_enc_update(vtx_enc_t *enc, uint16_t raw_ecd, bool reversed)
{
    if (!enc->has_last)
    {
        enc->last_ecd  = raw_ecd;
        enc->total_ecd = 0;
        enc->has_last  = true;
        return 0.0f;
    }

    int32_t delta = (int32_t)raw_ecd - (int32_t)enc->last_ecd;
    if (delta > s_half_ecd)
    {
        delta -= (int32_t)DJ_MOTOR_ENCODER_RESOLUTION;
    }
    if (delta < -s_half_ecd)
    {
        delta += (int32_t)DJ_MOTOR_ENCODER_RESOLUTION;
    }

    enc->last_ecd = raw_ecd;
    if (reversed)
    {
        delta = -delta;
    }
    enc->total_ecd += delta;
    return (float)enc->total_ecd * s_ecd_to_out_deg;
}

/**
 * @brief 将舵机逻辑角度换算为 PWM 脉宽并刷新调试量
 * @param deg 舵机目标角（逻辑 0..180 deg）
 *
 * 脉宽映射：0°→500 us，180°→2500 us，线性比例 2000/180 us/deg；
 * 标准舵机周期 20 ms(50 Hz)，中位 90° 对应 1500 us。
 * 仅当 VTX_SERVO_PWM_ENABLED=1 时才真正写定时器比较寄存器，
 * 宏为 0 时只更新 g_vtx_dbg.servo_deg / servo_us，不申请/操作 TIM 外设。
 */
static void vtx_servo_apply(float deg)
{
    uint16_t pulse_us   = (uint16_t)(500.0f + ((deg / 180.0f) * 2000.0f));
    g_vtx_dbg.servo_deg = deg;
    g_vtx_dbg.servo_us  = pulse_us;

#if VTX_SERVO_PWM_ENABLED
    __HAL_TIM_SET_COMPARE(VTX_SERVO_HTIM, VTX_SERVO_CHANNEL, pulse_us);
#endif
}

/**
 * @brief 图传失能：复位两轴 PID、清调试指令并给 0x1FF 整组发全零帧
 *
 * 与单颗电机置零不同，这里调 dj_motor_zero_and_flush() 会同时清零该组所有槽位缓存，
 * 避免组内另一颗电机残留上一拍命令；was_enabled 清零，下次恢复时重新做平滑接管。
 * 舵机不在这里回中，保持当前 servo_deg，避免每次失能都甩舵机。
 */
static void vtx_stop(void)
{
#if SAFE_TUNE_ENABLED
    g_vtx_tune_fb.active = 0U;
    g_vtx_tune.enable    = 0U;
#endif
    s_vtx.was_enabled = false;
    for (uint8_t i = 0U; i < VTX_LIFT_MOTOR_COUNT; i++)
    {
        pid_loc_reset(&s_vtx.pid_angle[i]);
        pid_loc_reset(&s_vtx.pid_speed[i]);
        g_vtx_dbg.cmd[i] = 0;
    }
    dj_motor_zero_and_flush(s_vtx.bus, DJ_MOTOR_GROUP_1FF);
}

/* ==================== 对外接口 ==================== */

/**
 * @brief 初始化图传升降两颗 M2006 在 FDCAN1 共享总线上的路由与订阅
 * @param can1_bus FDCAN1 的大疆电机总线对象（与拨盘、Yaw 共用；升降用独立槽位 ID5/6）
 * @return OK 成功；其他为 dj_motor_init() 返回的错误码
 *
 * 说明：
 *   - 两颗电机分别注册，ID 5/6 自动推导到控制组 0x1FF 的槽 0/1；
 *   - 同一总线只消耗 dj_motor_bus_init 已占用的一个 bsp_can 订阅槽；
 *   - 初始化只登记路由，不使能、不发帧，实际输出由 Vtx_Mode 控制。
 */
err_t vtx_control_init(dj_motor_bus_t *can1_bus)
{
    for (uint8_t i = 0U; i < VTX_LIFT_MOTOR_COUNT; i++)
    {
        err_t ret = dj_motor_init(&s_vtx.motors[i], can1_bus, DJ_MOTOR_M2006,
                                  s_vtx_cfg.motor_id[i], s_vtx_cfg.reversed[i]);
        if (ret != OK)
        {
            return ret;
        }
    }

    s_vtx.bus         = can1_bus;
    s_vtx.was_enabled = false;
    s_vtx.target_deg  = 0.0f;
    s_vtx.servo_deg   = s_vtx_cfg.servo_init_deg;
    s_vtx.inited      = true;
    return OK;
}

/**
 * @brief 初始化两路升降电机的角度/速度 PID，并应用舵机初始位置
 *
 * PWM 宏为 1 时先启动 HAL_TIM_PWM_Start 再写初始比较值，确保上电即输出 servo_init_deg；
 * PWM 宏为 0 时仅把初始角度/脉宽写入调试结构。此函数由 gimbal_task 在任务循环前调用一次。
 */
void vtx_pid_init(void)
{
    for (uint8_t i = 0U; i < VTX_LIFT_MOTOR_COUNT; i++)
    {
        (void)pid_loc_init(&s_vtx.pid_angle[i], &s_angle_pid_cfg);
        (void)pid_loc_init(&s_vtx.pid_speed[i], &s_speed_pid_cfg);
    }

#if VTX_SERVO_PWM_ENABLED
    (void)HAL_TIM_PWM_Start(VTX_SERVO_HTIM, VTX_SERVO_CHANNEL);
#endif
    vtx_servo_apply(s_vtx.servo_deg);
}

/**
 * @brief 图传抬升 + 舵机周期控制（2 ms 调用一次）
 *
 * 执行顺序与安全逻辑：
 *   1. 逐颗读取 M2006 反馈；成功则累加多圈角度并刷新 g_vtx_dbg.actual_deg；
 *      任一读失败/反馈超过 offline_ms 未更新，都置 all_online=false；
 *   2. 查统一权限表：enable_all 为 false 直接 vtx_stop()；遥控快照离线同样停机；
 *   3. 舵机：仅当 vtx_servo_en=true 时按 ch_ry 积分（先死区），始终 clamp 到软件上下限；
 *      随后每拍都调用 vtx_servo_apply，权限关闭时保持当前角度、不自动回中；
 *   4. 升降首次从停机进入工作态（was_enabled=false）：若两轮在线则目标角对齐当前
 *      两轮平均高度并限幅，防跳变；随后置 was_enabled=true（若当时离线则保留原目标，
 *      待上线后按该目标闭环）；
 *   5. 升降：仅当 vtx_lift_en=true 时按 wheel 积分改变目标高度（先死区）并限幅；否则保持目标；
 *   6. 任一颗升降反馈不在线：整组 0x1FF 刷全零并直接返回，不跑 PID、不写正电流；
 *   7. 两轮均在线：各自位置外环→速度内环串联计算电流指令，限幅 ±cmd_max 后写 g_vtx_dbg.cmd；
 *      VTX_ACTUATION_ENABLED=1 才真正发该电流，默认 0 时两轮均写 0（只观测闭环解算）。
 *
 * 注意：两颗升降同处 0x1FF 组，循环内两颗都调用 dj_motor_set_command 后，
 * dj_motor 的“写齐再发”机制才会把 0x1FF 组帧通过 FDCAN1 发出。
 */
void Vtx_Mode(void)
{
    if (!s_vtx.inited)
    {
        return;
    }

    uint32_t now_tick = HAL_GetTick();
    dj_motor_feedback_t fb[VTX_LIFT_MOTOR_COUNT];   /* 本拍两颗 M2006 的反馈快照 */
    float actual_deg[VTX_LIFT_MOTOR_COUNT];         /* 本拍两颗升降输出轴累计角度（deg） */
    bool all_online = true;                         /* 两轮都在线且反馈有效才允许闭环输出 */

    /* ---------- 1. 读取两轮反馈并解算多圈角度 ---------- */
    for (uint8_t i = 0U; i < VTX_LIFT_MOTOR_COUNT; i++)
    {
        if (dj_motor_get_feedback(&s_vtx.motors[i], &fb[i]) != OK)
        {
            all_online    = false;
            actual_deg[i] = 0.0f;
            continue;
        }
        actual_deg[i]           = vtx_enc_update(&s_vtx.enc[i], fb[i].encoder_raw, s_vtx_cfg.reversed[i]);
        g_vtx_dbg.actual_deg[i] = actual_deg[i];

        if (!dj_motor_is_online(&s_vtx.motors[i], now_tick, s_vtx_cfg.offline_ms))
        {
            all_online = false;
        }
    }

    /* ---------- 2. 统一模式仲裁：急停/离线/无总使能一律停机 ---------- */
    const robot_perm_t *perm = robot_mode_get_perm();
    if (!perm->enable_all)
    {
        vtx_stop();
        return;
    }

    dr16_cmd_t rc;
    if (!DR16_GetCmd(&g_dr16, &rc))
    {
        vtx_stop();
        return;
    }

#if SAFE_TUNE_ENABLED
    g_vtx_tune_fb.active        = 1U;
    g_vtx_tune_fb.limit_min_deg = s_vtx_cfg.lift_min_deg;
    g_vtx_tune_fb.limit_max_deg = s_vtx_cfg.lift_max_deg;
#endif

    /* ---------- 3. 舵机俯仰：仅 VTX_ADJUST 档允许 ch_ry 积分，其余档保持 ---------- */
    if (perm->vtx_servo_en)
    {
        float ry        = apply_deadband(rc.ch_ry);
        float next_sdeg = s_vtx.servo_deg + (ry * s_vtx_cfg.servo_dps * s_vtx_cfg.dt_s);
        s_vtx.servo_deg = clamp_range(next_sdeg, s_vtx_cfg.servo_min_deg, s_vtx_cfg.servo_max_deg);
    }
    vtx_servo_apply(s_vtx.servo_deg);

    /* ---------- 4. 从停机恢复到工作态：目标高度对齐当前实际平均高度 ---------- */
    if (!s_vtx.was_enabled)
    {
        if (all_online)
        {
            float avg_deg    = 0.5f * (actual_deg[VTX_LIFT_L] + actual_deg[VTX_LIFT_R]);
            s_vtx.target_deg = clamp_range(avg_deg, s_vtx_cfg.lift_min_deg, s_vtx_cfg.lift_max_deg);
        }
        s_vtx.was_enabled = true;
    }

    /* ---------- 5. 升降目标：仅 vtx_lift_en=true 时 wheel 积分，否则保持 ---------- */
#if SAFE_TUNE_ENABLED
    if (g_vtx_tune.enable != 0U)
    {
        /* 调参接管：跳过 wheel 增量，左右两套双环同步写参数并共用目标角 */
        (void)pos_tune_apply_dual(&g_vtx_tune, &s_vtx_tune_last_seq,
                                  &s_vtx.pid_angle[VTX_LIFT_L], &s_vtx.pid_speed[VTX_LIFT_L],
                                  &s_vtx.pid_angle[VTX_LIFT_R], &s_vtx.pid_speed[VTX_LIFT_R],
                                  &s_vtx.target_deg);
    }
    else
    {
        if (perm->vtx_lift_en)
        {
            float wheel      = apply_deadband(rc.wheel);
            float next_ldeg  = s_vtx.target_deg + (wheel * s_vtx_cfg.lift_dps * s_vtx_cfg.dt_s);
            s_vtx.target_deg = clamp_range(next_ldeg, s_vtx_cfg.lift_min_deg, s_vtx_cfg.lift_max_deg);
        }
    }
    /* 调参目标同样必须经过原有升降软限位 */
    s_vtx.target_deg = clamp_range(s_vtx.target_deg, s_vtx_cfg.lift_min_deg, s_vtx_cfg.lift_max_deg);
#else
    if (perm->vtx_lift_en)
    {
        float wheel      = apply_deadband(rc.wheel);
        float next_ldeg  = s_vtx.target_deg + (wheel * s_vtx_cfg.lift_dps * s_vtx_cfg.dt_s);
        s_vtx.target_deg = clamp_range(next_ldeg, s_vtx_cfg.lift_min_deg, s_vtx_cfg.lift_max_deg);
    }
#endif
    g_vtx_dbg.target_deg = s_vtx.target_deg;

    /* ---------- 6. 升降任一颗离线：整组全零，绝不带病闭环 ---------- */
    if (!all_online)
    {
#if SAFE_TUNE_ENABLED
        g_vtx_tune_fb.active = 0U;
        g_vtx_tune.enable    = 0U;
#endif
        dj_motor_zero_and_flush(s_vtx.bus, DJ_MOTOR_GROUP_1FF);
        return;
    }

    /* ---------- 7. 两轮在线：各自位置/速度串联双环，限幅后写指令 ---------- */
    for (uint8_t i = 0U; i < VTX_LIFT_MOTOR_COUNT; i++)
    {
        /* 外环：目标输出角度 vs 实际输出角度 → 目标转子转速 rpm */
        float target_rpm = pid_loc_calc(&s_vtx.pid_angle[i], s_vtx.target_deg, actual_deg[i]);
        /* 内环：目标转子转速 vs 实际转子转速 → C610 电流原始值 */
        float cmd_f      = pid_loc_calc(&s_vtx.pid_speed[i], target_rpm, (float)fb[i].speed_rpm);
        int16_t cmd      = (int16_t)clamp_range(cmd_f, -s_vtx_cfg.cmd_max, s_vtx_cfg.cmd_max);
        g_vtx_dbg.cmd[i] = cmd;

#if VTX_ACTUATION_ENABLED
        (void)dj_motor_set_command(&s_vtx.motors[i], cmd);
#else
        (void)dj_motor_set_command(&s_vtx.motors[i], 0);
#endif
    }

#if SAFE_TUNE_ENABLED
    g_vtx_tune_fb.target_deg = s_vtx.target_deg;
    g_vtx_tune_fb.actual_deg = actual_deg[VTX_LIFT_L];
    g_vtx_tune_fb.speed_rpm  = fb[VTX_LIFT_L].speed_rpm;
    g_vtx_tune_fb.cmd        = g_vtx_dbg.cmd[VTX_LIFT_L];
#endif
}
