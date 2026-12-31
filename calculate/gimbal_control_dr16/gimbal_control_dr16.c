/**
 * @file gimbal_control_dr16.c
 * @brief 云台 Yaw（GM6020）双环控制实现
 */
#include "gimbal_control_dr16.h"

#include "chassis_control_dr16.h"
#include "dr16.h"
#include "dr16_task.h"
#include "main.h"
#include "pos_tune.h"
#include "robot_mode.h"

/* ==================== 硬件与安全配置 ==================== */

#define GIMBAL_YAW_ID               (5U)        /* GM6020 ID 5 -> 组 0x2FF 槽 0，反馈 0x209 */
#define GIMBAL_YAW_REVERSED         (false)     /* 转向相反时改 true */
#define GIMBAL_YAW_ZERO_ECD         (7840U)        /* 机械正中位的 encoder_raw（上电后实测填入） */
#define GIMBAL_ACTUATION_ENABLED    (1)         /* 0: 只读编码器不发力；1: 正常发电压 */

#define GIMBAL_OFFLINE_MS           (50U)
#define GIMBAL_CTRL_DT_S            (0.002f)    /* 2ms 控制周期 */
#define GIMBAL_HALF_ECD             (DJ_MOTOR_ENCODER_RESOLUTION / 2U)
#define GIMBAL_ECD_TO_DEG           (360.0f / (float)DJ_MOTOR_ENCODER_RESOLUTION)

#define GIMBAL_YAW_LIMIT_DEG        (35.0f)     /* 外层左右限位 ±90° */
#define GIMBAL_INTEG_DPS            (90.0f)     /* 独立积分档满杆角速度（deg/s） */
#define GIMBAL_STICK_DEADBAND       (0.03f)     /* 摇杆微小回中死区 */

#define GIMBAL_OUTER_MAX_RPM        (120.0f)    /* 外环限速（首测保守值，调顺后可放宽） */
#define GIMBAL_CMD_MAX              (25000.0f)  /* GM6020 电压上限（协议最大 30000） */
#define GIMBAL_SPEED_I_LIMIT        (8000.0f)

/* ==================== 静态控制块与参数 ==================== */

static gimbal_ctrl_t s_gimbal;
gimbal_dbg_t g_gimbal_dbg;

#if SAFE_TUNE_ENABLED
__attribute__((used)) pos_tune_t    g_gimbal_tune    = {0};
__attribute__((used)) pos_tune_fb_t g_gimbal_tune_fb = {0};
static uint32_t s_gimbal_tune_last_seq = 0U;
#endif

static const pid_loc_cfg_t s_angle_pid_cfg =
{
    .kp             = 35.0f,
    .ki             = 0.0f,
    .kd             = 0.0f,
    .max_out        = GIMBAL_OUTER_MAX_RPM,
    .deadband       = 0.3f,
    .improve        = PID_LOC_IMPROVE_NONE,
};

static const pid_loc_cfg_t s_speed_pid_cfg =
{
    .kp             = 60.0f,
    .ki             = 0.0f,
    .kd             = 0.0f,
    .max_out        = GIMBAL_CMD_MAX,
    .deadband       = 0.0f,
    .improve        = PID_LOC_IMPROVE_INTEGRAL_LIMIT,
    .integral_limit = GIMBAL_SPEED_I_LIMIT,
};

/* ==================== 内部辅助函数 ==================== */

static float clamp_f(float val, float limit)
{
    if (val > limit)
    {
        return limit;
    }
    if (val < -limit)
    {
        return -limit;
    }
    return val;
}

static float apply_stick_deadband(float x)
{
    if (x > GIMBAL_STICK_DEADBAND)
    {
        return x;
    }
    if (x < -GIMBAL_STICK_DEADBAND)
    {
        return x;
    }
    return 0.0f;
}

/* 原始编码器 -> 相对中位有符号角度 (-180°, +180°]，已处理 0/8191 过零与反向 */
static float gimbal_ecd_to_deg(uint16_t ecd, uint16_t zero_ecd)
{
    int32_t diff = (int32_t)ecd - (int32_t)zero_ecd;
    if (diff > (int32_t)GIMBAL_HALF_ECD)
    {
        diff -= (int32_t)DJ_MOTOR_ENCODER_RESOLUTION;
    }
    if (diff < -(int32_t)GIMBAL_HALF_ECD)
    {
        diff += (int32_t)DJ_MOTOR_ENCODER_RESOLUTION;
    }

    float deg = (float)diff * GIMBAL_ECD_TO_DEG;
    if (GIMBAL_YAW_REVERSED)
    {
        deg = -deg;
    }
    return deg;
}

static void gimbal_stop(void)
{
#if SAFE_TUNE_ENABLED
    g_gimbal_tune_fb.active = 0U;
    g_gimbal_tune.enable    = 0U;
#endif
    s_gimbal.mode = ROBOT_GIMBAL_DISABLE;
    pid_loc_reset(&s_gimbal.pid_angle);
    pid_loc_reset(&s_gimbal.pid_speed);
    dj_motor_zero_and_flush(s_gimbal.bus, DJ_MOTOR_GROUP_2FF);
    chassis_set_gimbal_yaw_norm(0.0f);

    g_gimbal_dbg.cmd  = 0;
    g_gimbal_dbg.mode = (uint8_t)ROBOT_GIMBAL_DISABLE;
}

static void gimbal_update_target(robot_gimbal_mode_e next_mode, float rx, float actual_deg)
{
    if (next_mode == ROBOT_GIMBAL_LOCK_CENTER)
    {
        s_gimbal.target_deg = 0.0f;
        return;
    }

    if (next_mode == ROBOT_GIMBAL_FOLLOW_DIRECT)
    {
        s_gimbal.target_deg = clamp_f(rx * GIMBAL_YAW_LIMIT_DEG, GIMBAL_YAW_LIMIT_DEG);
        return;
    }

    /* 刚切进独立积分档时从当前角度无缝接管，不猛甩 */
    if (s_gimbal.mode != ROBOT_GIMBAL_INDEP_INTEG)
    {
        s_gimbal.target_deg = clamp_f(actual_deg, GIMBAL_YAW_LIMIT_DEG);
    }

    float next_deg = s_gimbal.target_deg + (rx * GIMBAL_INTEG_DPS * GIMBAL_CTRL_DT_S);
    s_gimbal.target_deg = clamp_f(next_deg, GIMBAL_YAW_LIMIT_DEG);
}

/* ==================== 对外接口 ==================== */

err_t gimbal_control_init(dj_motor_bus_t *can1_bus)
{
    err_t ret = dj_motor_init(&s_gimbal.motor, can1_bus,
                              DJ_MOTOR_GM6020, GIMBAL_YAW_ID, GIMBAL_YAW_REVERSED);
    if (ret != OK)
    {
        return ret;
    }

    s_gimbal.bus        = can1_bus;
    s_gimbal.mode       = ROBOT_GIMBAL_DISABLE;
    s_gimbal.target_deg = 0.0f;
    s_gimbal.inited     = true;
    return OK;
}

void gimbal_pid_init(void)
{
    (void)pid_loc_init(&s_gimbal.pid_angle, &s_angle_pid_cfg);
    (void)pid_loc_init(&s_gimbal.pid_speed, &s_speed_pid_cfg);
}

void Gimbal_Mode(void)
{
    if (!s_gimbal.inited)
    {
        return;
    }

    dj_motor_feedback_t fb;
    if (dj_motor_get_feedback(&s_gimbal.motor, &fb) != OK)
    {
        gimbal_stop();
        return;
    }

    float actual_deg = gimbal_ecd_to_deg(fb.encoder_raw, GIMBAL_YAW_ZERO_ECD);
    g_gimbal_dbg.ecd_raw    = fb.encoder_raw;
    g_gimbal_dbg.actual_deg = actual_deg;
    g_gimbal_dbg.speed_rpm  = fb.speed_rpm;

    if (!dj_motor_is_online(&s_gimbal.motor, HAL_GetTick(), GIMBAL_OFFLINE_MS))
    {
        gimbal_stop();
        return;
    }

    dr16_cmd_t rc;
    if (!DR16_GetCmd(&g_dr16, &rc))
    {
        gimbal_stop();
        return;
    }

    const robot_perm_t *perm = robot_mode_get_perm();
    robot_gimbal_mode_e next_mode = perm->gimbal_mode;
    if (next_mode == ROBOT_GIMBAL_DISABLE)
    {
        gimbal_stop();
        return;
    }

#if SAFE_TUNE_ENABLED
    g_gimbal_tune_fb.active        = 1U;
    g_gimbal_tune_fb.limit_min_deg = -GIMBAL_YAW_LIMIT_DEG;
    g_gimbal_tune_fb.limit_max_deg = GIMBAL_YAW_LIMIT_DEG;
#endif

    float rx = apply_stick_deadband(rc.ch_rx);
#if SAFE_TUNE_ENABLED
    if (g_gimbal_tune.enable != 0U)
    {
        /* 调参接管：跳过遥控器目标映射，先写原始目标与双环参数，随后仍走软限位 */
        (void)pos_tune_apply_single(&g_gimbal_tune, &s_gimbal_tune_last_seq,
                                    &s_gimbal.pid_angle, &s_gimbal.pid_speed,
                                    &s_gimbal.target_deg);
    }
    else
    {
        gimbal_update_target(next_mode, rx, actual_deg);
    }
    s_gimbal.target_deg = clamp_f(s_gimbal.target_deg, GIMBAL_YAW_LIMIT_DEG);
#else
    gimbal_update_target(next_mode, rx, actual_deg);
#endif
    s_gimbal.mode = next_mode;

    /* 始终把归一化角度喂给底盘，底盘自己决定跟不跟 */
    chassis_set_gimbal_yaw_norm(actual_deg / GIMBAL_YAW_LIMIT_DEG);

    float target_rpm = pid_loc_calc(&s_gimbal.pid_angle, s_gimbal.target_deg, actual_deg);
    float cmd_f      = pid_loc_calc(&s_gimbal.pid_speed, target_rpm, (float)fb.speed_rpm);
    int16_t cmd      = (int16_t)clamp_f(cmd_f, GIMBAL_CMD_MAX);

    g_gimbal_dbg.target_deg = s_gimbal.target_deg;
    g_gimbal_dbg.cmd        = cmd;
    g_gimbal_dbg.mode       = (uint8_t)s_gimbal.mode;

#if SAFE_TUNE_ENABLED
    g_gimbal_tune_fb.target_deg = s_gimbal.target_deg;
    g_gimbal_tune_fb.actual_deg = actual_deg;
    g_gimbal_tune_fb.speed_rpm  = fb.speed_rpm;
    g_gimbal_tune_fb.cmd        = cmd;
#endif

#if GIMBAL_ACTUATION_ENABLED
    (void)dj_motor_set_command(&s_gimbal.motor, cmd);
#else
    (void)dj_motor_set_command(&s_gimbal.motor, 0);
#endif
}
