/**
 * @file chassis_control_dr16.c
 * @brief 麦克纳姆轮/全向轮底盘控制实现
 */
#include "chassis_control_dr16.h"

#include <math.h>
#include <stdbool.h>

#include "bsp_can.h"
#include "bsp_log.h"
#include "chassis_dynamics.h"
#include "dj_motor_ctrl.h"
#include "dr16.h"
#include "dr16_task.h"
#include "pid_incremental.h"
#include "robot_mode.h"
/* ==================== 硬件与安全配置 ==================== */

#define CHASSIS_CAN_BUS             BSP_CAN2

/* 实车电机 ID（0x201 ~ 0x204 对应 1 ~ 4 号） */
#define CHASSIS_ID_FL               (1U)
#define CHASSIS_ID_FR               (2U)
#define CHASSIS_ID_RL               (3U)
#define CHASSIS_ID_RR               (4U)

/* 电机方向反转（首轮上电测转向后按实车修改） */
#define CHASSIS_REV_FL              (false)
#define CHASSIS_REV_FR              (false)
#define CHASSIS_REV_RL              (false)
#define CHASSIS_REV_RR              (false)

/* 0：只解算不发电流（首轮上电安全锁）；1：正常发电流 */
#define CHASSIS_ACTUATION_ENABLED   (1)

/* 1：每周期输出四轮 目标,反馈 供调参；调完改 0 */
#define CHASSIS_SCOPE_ENABLE        (1)
/* 云台跟随接口 */
#define CHASSIS_FOLLOW_GAIN         (1.0f)  /* 云台跟随比例系数 */
#define CHASSIS_FOLLOW_DEADBAND     (0.17f) /* 大死区：约 ±15° 内底盘不跟转 */
/* ==================== 摇杆速度上限（M3508 转子 RPM 当量） ====================
 * 逆运动学直推带 √2/2，直推满杆到 5000 rpm 需要填 5000 / 0.7071 = 7071。
 * 自转满杆直接对应 5000 rpm；平移+旋转叠加时再用 5000 rpm 做等比限幅。 */
#define CHASSIS_MAX_LINEAR_SPEED    (7071.0f)
#define CHASSIS_MAX_ANGULAR_RATE    (3500.0f)
#define CHASSIS_MAX_WHEEL_RPM       (4000.0f)

#define CHASSIS_M3508_CURRENT_MAX   (16384.0f)
#define CHASSIS_PID_MAX_OUT         (12000.0f)

/* ==================== 静态控制块 ==================== */

static dj_motor_bus_t s_chassis_bus;
static dj_motor_t s_chassis_motors[CHASSIS_MOTOR_COUNT];
static pid_inc_t s_pid_speed[CHASSIS_MOTOR_COUNT];
static chassis_control_state_t s_chassis_state;

/* 保留非 static，方便调试器/RTT 任务直接观察目标转速 */
float motor_target_speed[CHASSIS_MOTOR_COUNT];
static float s_torque_ff_current[CHASSIS_MOTOR_COUNT];
static bool s_inited = false;

chassis_dbg_t g_chassis_dbg;

/* ==================== SWD 在线自动调参注入口 ==================== */
#define CHASSIS_TUNE_MAX_RPM (3000.0f)

typedef struct
{
    uint32_t enable;
    float    step_rpm;
    float    kp;
    float    ki;
    float    kd;
    float    kf;
    uint32_t apply_seq;
} chassis_tune_t;

volatile chassis_tune_t g_chassis_tune;
static uint32_t s_last_tune_seq = 0U;
/* 四轮速度环 PID 参数（顺序固定：FL, FR, RL, RR） */
const pid_inc_cfg_t s_chassis_pid_cfg[CHASSIS_MOTOR_COUNT] = 
{
    [CHASSIS_MOTOR_FL] = {.kp = 10.0f, .ki = 150.0f, .kd = 0.0f, .max_out = CHASSIS_PID_MAX_OUT, .deadband = 0.0f, .improve = PID_INC_IMPROVE_NONE},
    [CHASSIS_MOTOR_FR] = {.kp = 10.0f, .ki = 150.0f, .kd = 0.0f, .max_out = CHASSIS_PID_MAX_OUT, .deadband = 0.0f, .improve = PID_INC_IMPROVE_NONE},
    [CHASSIS_MOTOR_RL] = {.kp = 10.0f, .ki = 150.0f, .kd = 0.0f, .max_out = CHASSIS_PID_MAX_OUT, .deadband = 0.0f, .improve = PID_INC_IMPROVE_NONE},
    [CHASSIS_MOTOR_RR] = {.kp = 10.0f, .ki = 150.0f, .kd = 0.0f, .max_out = CHASSIS_PID_MAX_OUT, .deadband = 0.0f, .improve = PID_INC_IMPROVE_NONE},
};

/* 质心偏置配置（首轮 com_gain = 0.0f 用对称解，量完尺寸直接改这里） */
static const chassis_dynamics_config_t s_chassis_dyn_cfg = 
{
    .half_wheelbase_m = 0.21f,
    .half_track_m     = 0.25f,
    .dx_m             = -.20f,
    .dy_m             = 0.0f,
    .com_gain         = 0.0f,
    .k_trim           = {1.0f, 1.0f, 1.0f, 1.0f},
};

/*云台变量*/
static volatile float s_gimbal_yaw_norm = 0.0f;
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

/* 左摇杆单位圆限幅：防止斜推满杆比直推快 √2 倍 */
static void chassis_clamp_stick_vector(float *x, float *y)
{
    if (x == NULL)
    {
        return;
    }
    if (y == NULL)
    {
        return;
    }

    float mag_sq = (*x * *x) + (*y * *y);
    if (mag_sq > 1.0f)
    {
        float scale = 1.0f / sqrtf(mag_sq);
        *x *= scale;
        *y *= scale;
    }
}

/* 四轮目标转速等比限幅：平移+旋转叠加时不因单轮饱和导致跑偏 */
static void chassis_scale_wheel_speed(float wheel_speed[CHASSIS_MOTOR_COUNT],
                                      float max_rpm)
{
    float max_abs = 0.0f;
    for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
    {
        float v_abs = fabsf(wheel_speed[i]);
        if (v_abs > max_abs)
        {
            max_abs = v_abs;
        }
    }

    if (max_abs > max_rpm)
    {
        float scale = max_rpm / max_abs;
        for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
        {
            wheel_speed[i] *= scale;
        }
    }
}

static void chassis_stop(void)
{
    s_chassis_state.command.vx = 0.0f;
    s_chassis_state.command.vy = 0.0f;
    s_chassis_state.command.wz = 0.0f;
    s_chassis_state.enabled    = 0U;

    for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
    {
        pid_inc_reset(&s_pid_speed[i]);
        motor_target_speed[i] = 0.0f;
        g_chassis_dbg.target[i] = 0.0f;
        g_chassis_dbg.cmd[i]    = 0;
    }

    dj_motor_zero_and_flush(&s_chassis_bus, DJ_MOTOR_GROUP_200);
}

static void chassis_motor_pid_control_speed(uint8_t motor_index,
                                            float target_speed)
{
    if (motor_index >= CHASSIS_MOTOR_COUNT)
    {
        return;
    }

    dj_motor_feedback_t fb;
    if (dj_motor_get_feedback(&s_chassis_motors[motor_index], &fb) != OK)
    {
        return;
    }

    float current = pid_inc_calc(&s_pid_speed[motor_index],
                                 target_speed,
                                 (float)fb.speed_rpm);
    current += s_torque_ff_current[motor_index];
    current = clamp_f(current, CHASSIS_M3508_CURRENT_MAX);

    g_chassis_dbg.target[motor_index] = target_speed;
    g_chassis_dbg.speed[motor_index]  = fb.speed_rpm;
    g_chassis_dbg.cmd[motor_index]    = (int16_t)current;

#if CHASSIS_ACTUATION_ENABLED
    dj_motor_set_command(&s_chassis_motors[motor_index], (int16_t)current);
#else
    (void)current;
    dj_motor_set_command(&s_chassis_motors[motor_index], 0);
#endif
}

static void chassis_tune_step(void)
{
    if (g_chassis_tune.apply_seq != s_last_tune_seq)
    {
        s_last_tune_seq = g_chassis_tune.apply_seq;
        for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
        {
            s_pid_speed[i].cfg.kp = g_chassis_tune.kp;
            s_pid_speed[i].cfg.ki = g_chassis_tune.ki;
            s_pid_speed[i].cfg.kd = g_chassis_tune.kd;
            s_pid_speed[i].cfg.kf = g_chassis_tune.kf;
            if (g_chassis_tune.kf > 0.0f)
            {
                s_pid_speed[i].cfg.improve = PID_INC_IMPROVE_FEEDFORWARD;
            }
            else
            {
                s_pid_speed[i].cfg.improve = PID_INC_IMPROVE_NONE;
            }
            pid_inc_reset(&s_pid_speed[i]);
        }
    }

    float rpm = clamp_f(g_chassis_tune.step_rpm, CHASSIS_TUNE_MAX_RPM);
    for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
    {
        motor_target_speed[i] = rpm;
        chassis_motor_pid_control_speed(i, rpm);
    }
}

/* 云台跟随变化函数 */
static float chassis_calc_wz_norm(const dr16_cmd_t *rc, robot_chassis_wz_e wz_mode)
{
    if (wz_mode == ROBOT_CHASSIS_WZ_ZERO)
    {
        return 0.0f;
    }
    if (wz_mode == ROBOT_CHASSIS_WZ_DIRECT_RX)
    {
        return rc->ch_rx;
    }

    float err     = s_gimbal_yaw_norm;
    float abs_err = fabsf(err);
    if (abs_err <= CHASSIS_FOLLOW_DEADBAND)
    {
        return 0.0f;
    }

    /* 减去死区后平滑重映射到 0..1，跨过死区边界时不突跳 */
    float mag = (abs_err - CHASSIS_FOLLOW_DEADBAND) / (1.0f - CHASSIS_FOLLOW_DEADBAND);
    if (err < 0.0f)
    {
        mag = -mag;
    }
    return clamp_f(mag * CHASSIS_FOLLOW_GAIN, 1.0f);
}

static void chassis_control(const dr16_cmd_t *rc, robot_chassis_wz_e wz_mode)
{
    if (rc == NULL)
    {
        return;
    }

    s_chassis_state.enabled = 1U;
    chassis_dynamics_feedforward(s_torque_ff_current);

    /*
     * 统一底盘坐标系：+X 前，+Y 左，+wz 顺时针
     * DR16 摇杆通道默认右正上正：前后直接取 ch_ly，左移取 -ch_lx，顺时针取 ch_rx
     * 如果实车方向相反，只改这里正负号即可
     */
    float stick_x = rc->ch_ly;
    float stick_y = -rc->ch_lx;
    chassis_clamp_stick_vector(&stick_x, &stick_y);

    s_chassis_state.command.vx = stick_x * CHASSIS_MAX_LINEAR_SPEED;
    s_chassis_state.command.vy = stick_y * CHASSIS_MAX_LINEAR_SPEED;
    s_chassis_state.command.wz = chassis_calc_wz_norm(rc, wz_mode) * CHASSIS_MAX_ANGULAR_RATE;

    chassis_dynamics_inverse(s_chassis_state.command.vx,
                             s_chassis_state.command.vy,
                             s_chassis_state.command.wz,
                             motor_target_speed);
    chassis_scale_wheel_speed(motor_target_speed, CHASSIS_MAX_WHEEL_RPM);

    for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
    {
        chassis_motor_pid_control_speed(i, motor_target_speed[i]);
    }

#if CHASSIS_SCOPE_ENABLE
    dj_motor_feedback_t fb[CHASSIS_MOTOR_COUNT];
    for (uint8_t i = 0; i < CHASSIS_MOTOR_COUNT; i++)
    {
        (void)dj_motor_get_feedback(&s_chassis_motors[i], &fb[i]);
    }
LOG_INFO("CHASSIS", "%d,%d,%d,%d,%d,%d,%d,%d",
         (int)motor_target_speed[CHASSIS_MOTOR_FL], (int)fb[CHASSIS_MOTOR_FL].speed_rpm,
         (int)motor_target_speed[CHASSIS_MOTOR_FR], (int)fb[CHASSIS_MOTOR_FR].speed_rpm,
         (int)motor_target_speed[CHASSIS_MOTOR_RL], (int)fb[CHASSIS_MOTOR_RL].speed_rpm,
         (int)motor_target_speed[CHASSIS_MOTOR_RR], (int)fb[CHASSIS_MOTOR_RR].speed_rpm);
#endif
}


/* ==================== 对外接口 ==================== */

err_t chassis_control_init(void)
{
    err_t ret = dj_motor_bus_init(&s_chassis_bus, CHASSIS_CAN_BUS);
    if (ret != OK)
    {
        return ret;
    }

    ret = dj_motor_init(&s_chassis_motors[CHASSIS_MOTOR_FL], &s_chassis_bus,
                        DJ_MOTOR_M3508, CHASSIS_ID_FL, CHASSIS_REV_FL);
    if (ret != OK)
    {
        return ret;
    }

    ret = dj_motor_init(&s_chassis_motors[CHASSIS_MOTOR_FR], &s_chassis_bus,
                        DJ_MOTOR_M3508, CHASSIS_ID_FR, CHASSIS_REV_FR);
    if (ret != OK)
    {
        return ret;
    }

    ret = dj_motor_init(&s_chassis_motors[CHASSIS_MOTOR_RL], &s_chassis_bus,
                        DJ_MOTOR_M3508, CHASSIS_ID_RL, CHASSIS_REV_RL);
    if (ret != OK)
    {
        return ret;
    }

    ret = dj_motor_init(&s_chassis_motors[CHASSIS_MOTOR_RR], &s_chassis_bus,
                        DJ_MOTOR_M3508, CHASSIS_ID_RR, CHASSIS_REV_RR);
    if (ret != OK)
    {
        return ret;
    }

    s_inited = true;
    return OK;
}

void chassis_speed_pid_init(void)
{
    (void)pid_inc_init(&s_pid_speed[CHASSIS_MOTOR_FL], &s_chassis_pid_cfg[CHASSIS_MOTOR_FL]);
    (void)pid_inc_init(&s_pid_speed[CHASSIS_MOTOR_FR], &s_chassis_pid_cfg[CHASSIS_MOTOR_FR]);
    (void)pid_inc_init(&s_pid_speed[CHASSIS_MOTOR_RL], &s_chassis_pid_cfg[CHASSIS_MOTOR_RL]);
    (void)pid_inc_init(&s_pid_speed[CHASSIS_MOTOR_RR], &s_chassis_pid_cfg[CHASSIS_MOTOR_RR]);

    chassis_dynamics_set_config(&s_chassis_dyn_cfg);
}

/* 云台跟随接口 */
void chassis_set_gimbal_yaw_norm(float yaw_norm)
{
    s_gimbal_yaw_norm = clamp_f(yaw_norm, 1.0f);
}

void Chassis_Mode(void)
{
    if (!s_inited)
    {
        return;
    }

    dr16_cmd_t rc;
    if (!DR16_GetCmd(&g_dr16, &rc))
    {
        chassis_stop();
        return;
    }

    const robot_perm_t *perm = robot_mode_get_perm();
    if (!perm->chassis_en)
    {
        /* 急停/GANTRY 等底盘失能挡：调参也必须让位，关掉使能并强制零输出，避免残余调参指令驱动底盘 */
        g_chassis_tune.enable = 0U;
        chassis_stop();
        return;
    }

    /* 仅在底盘已被当前挡位允许时进入自动调参；不会绕过 ESTOP/GANTRY 的底盘停机 */
    if (g_chassis_tune.enable != 0U)
    {
        chassis_tune_step();
        return;
    }
    chassis_control(&rc, perm->chassis_wz);
}
