/**
 * @file shoot_control_dr16.c
 * @brief 发射机构拨盘控制实现（M3508 ID1 @ FDCAN1）
 */
#include "shoot_control_dr16.h"

#include <stdbool.h>
#include <string.h>

#include "board_comm.h"
#include "dj_motor_ctrl.h"
#include "dr16.h"
#include "dr16_task.h"
#include "main.h"
#include "robot_mode.h"

/* ==================== 1. 硬件与参数配置 ==================== */

#define SHOOT_MOTOR_ID           (1U)
#define SHOOT_MOTOR_REVERSED     (true)
#define SHOOT_ACTUATION_ENABLED  (1)       /* 0: 只解算不发电流；1: 正常发电流 */
#define SHOOT_BOARD_INTERLOCK_BYPASS (1)   /* 1: 单测拨弹时旁路从板摩擦轮就绪互锁 */

#define SHOOT_CONTROL_PERIOD_MS  (2U)
#define SHOOT_MOTOR_TIMEOUT_MS   (100U)

#define SHOOT_WHEEL_SIGN         (1.0f)    /* 方向反了改 -1.0f */
#define SHOOT_WHEEL_TH           (0.5f)
#define SHOOT_REDUCTION_RATIO    (3591.0f / 187.0f) /* M3508 精确减速比 3591/187 ≈ 19.2032 */

#define SHOOT_ENCODER_FULL_REV   ((int32_t)DJ_MOTOR_ENCODER_RESOLUTION)
#define SHOOT_ENCODER_HALF_REV   ((int32_t)(DJ_MOTOR_ENCODER_RESOLUTION / 2U))
#define SHOOT_DEG_PER_REV        (360.0f)
#define SHOOT_MAX_ROTOR_RPM      (2800.0f)
#define SHOOT_CURRENT_LIMIT      (8000.0f)

/* ==================== 2. 静态控制块与参数 ==================== */

static shoot_ctrl_t s_shoot;
shoot_dbg_t g_shoot_dbg;

static const pid_loc_cfg_t s_angle_pid_cfg =
{
    .kp       = 100.0f,  /* 120 -> 250，拉高刚度 */
    .ki       = 0.0f,
    .kd       = 0.0f,    /* 双环外环先关掉 D */
    .max_out  = SHOOT_MAX_ROTOR_RPM,
    .deadband = 0.1f,    /* 0.5 -> 0.1，缩小死区 */
    .improve  = PID_LOC_IMPROVE_INTEGRAL_LIMIT,
};

static const pid_loc_cfg_t s_speed_pid_cfg =
{
    .kp             = 10.0f,  /* 6 -> 10 */
    .ki             = 15.0f,  /* 15 -> 50，加快消静差 */
    .kd             = 0.0f,
    .max_out        = SHOOT_CURRENT_LIMIT,
    .deadband       = 0.0f,
    .improve        = PID_LOC_IMPROVE_INTEGRAL_LIMIT,
    .integral_limit = 3000.0f,
};

static const shoot_dynamics_cfg_t s_shoot_dyn_cfg =
{
    .slots_per_rev      = SHOOT_DEFAULT_SLOTS_PER_REV,
    .jam_current_th     = 5500.0f,
    .jam_speed_th_rpm   = 60.0f,
    .jam_time_ms        = 180U,
    .jam_reverse_deg    = 25.0f,
    .jam_reverse_max_ms = 350U,
    .jam_done_tol_deg   = 3.0f,
    .jam_max_retries    = 3U,
};

/* ==================== 3. 内部辅助函数 ==================== */

static float shoot_clamp_f(float val, float limit)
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

static bool shoot_read_motor(void)
{
    if (dj_motor_get_feedback(&s_shoot.motor, &s_shoot.fb) != OK)
    {
        return false;
    }

    if (s_shoot.fb.valid)
    {
        uint16_t raw = s_shoot.fb.encoder_raw;
        if (!s_shoot.enc.inited)
        {
            s_shoot.enc.last_raw = raw;
            s_shoot.enc.inited   = true;
        }
        else
        {
            int32_t delta = (int32_t)raw - (int32_t)s_shoot.enc.last_raw;
            if (delta > SHOOT_ENCODER_HALF_REV)
            {
                delta -= SHOOT_ENCODER_FULL_REV;
            }
            else if (delta < -SHOOT_ENCODER_HALF_REV)
            {
                delta += SHOOT_ENCODER_FULL_REV;
            }
            if (SHOOT_MOTOR_REVERSED)
            {
                delta = -delta;
            }

            s_shoot.enc.last_raw = raw;
            s_shoot.enc.total   += (int64_t)delta;

            float enc_per_rev = (float)DJ_MOTOR_ENCODER_RESOLUTION *
                                SHOOT_REDUCTION_RATIO;
            s_shoot.enc.deg = ((float)s_shoot.enc.total / enc_per_rev) *
                              SHOOT_DEG_PER_REV;
        }
    }

    return dj_motor_is_online(&s_shoot.motor, HAL_GetTick(), SHOOT_MOTOR_TIMEOUT_MS);
}

static void shoot_stop(void)
{
    (void)shoot_read_motor();
    s_shoot.last_pressed = false;
    (void)shoot_dynamics_step(&s_shoot.dyn, false, false,
                              s_shoot.enc.deg, 0.0f, 0.0f, 0U);
    pid_loc_reset(&s_shoot.pid_angle);
    pid_loc_reset(&s_shoot.pid_speed);
    (void)dj_motor_set_command(&s_shoot.motor, 0);

    g_shoot_dbg.target_deg = s_shoot.dyn.target_deg;
    g_shoot_dbg.actual_deg = s_shoot.enc.deg;
    g_shoot_dbg.actual_rpm = s_shoot.fb.speed_rpm;
    g_shoot_dbg.cmd_out    = 0;
    g_shoot_dbg.state      = (uint8_t)s_shoot.dyn.state;
}

static void shoot_run(float wheel)
{
    if (!shoot_read_motor())
    {
        shoot_stop();
        return;
    }

    bool pressed = ((wheel * SHOOT_WHEEL_SIGN) > SHOOT_WHEEL_TH);
    bool fire    = false;
    if (pressed)
    {
        if (!s_shoot.last_pressed)
        {
            fire = true;
        }
    }
    s_shoot.last_pressed = pressed;

    bool run_pid = shoot_dynamics_step(&s_shoot.dyn,
                                       true,
                                       fire,
                                       s_shoot.enc.deg,
                                       (float)s_shoot.fb.speed_rpm,
                                       (float)s_shoot.fb.current,
                                       SHOOT_CONTROL_PERIOD_MS);
    if (!run_pid)
    {
        pid_loc_reset(&s_shoot.pid_angle);
        pid_loc_reset(&s_shoot.pid_speed);
        (void)dj_motor_set_command(&s_shoot.motor, 0);
        g_shoot_dbg.cmd_out = 0;
        g_shoot_dbg.state   = (uint8_t)s_shoot.dyn.state;
        return;
    }

    float target_rpm = pid_loc_calc(&s_shoot.pid_angle,
                                    s_shoot.dyn.target_deg,
                                    s_shoot.enc.deg);
    target_rpm = shoot_clamp_f(target_rpm, SHOOT_MAX_ROTOR_RPM);

    float current = pid_loc_calc(&s_shoot.pid_speed,
                                 target_rpm,
                                 (float)s_shoot.fb.speed_rpm);
    int16_t cmd_out = (int16_t)shoot_clamp_f(current, SHOOT_CURRENT_LIMIT);

#if SHOOT_ACTUATION_ENABLED
    (void)dj_motor_set_command(&s_shoot.motor, cmd_out);
#else
    (void)dj_motor_set_command(&s_shoot.motor, 0);
#endif

    g_shoot_dbg.target_deg = s_shoot.dyn.target_deg;
    g_shoot_dbg.actual_deg = s_shoot.enc.deg;
    g_shoot_dbg.actual_rpm = s_shoot.fb.speed_rpm;
    g_shoot_dbg.cmd_out    = cmd_out;
    g_shoot_dbg.state      = (uint8_t)s_shoot.dyn.state;
}

/* ==================== 4. 对外接口 ==================== */

err_t shoot_control_init(dj_motor_bus_t *can1_bus)
{
    if (can1_bus == NULL)
    {
        return PTR_NULL;
    }

    memset(&s_shoot, 0, sizeof(s_shoot));

    err_t ret = dj_motor_init(&s_shoot.motor, can1_bus,
                              DJ_MOTOR_M3508, SHOOT_MOTOR_ID, SHOOT_MOTOR_REVERSED);
    if (ret != OK)
    {
        return ret;
    }

    s_shoot.inited = true;
    return OK;
}

void shoot_pid_init(void)
{
    (void)pid_loc_init(&s_shoot.pid_angle, &s_angle_pid_cfg);
    (void)pid_loc_init(&s_shoot.pid_speed, &s_speed_pid_cfg);
    shoot_dynamics_init(&s_shoot.dyn, &s_shoot_dyn_cfg);
}

void Shoot_Mode(void)
{
    if (!s_shoot.inited)
    {
        return;
    }

    dr16_cmd_t rc;
    if (!DR16_GetCmd(&g_dr16, &rc))
    {
        shoot_stop();
        return;
    }

    const robot_perm_t *perm = robot_mode_get_perm();
    if (perm->shoot_en)
    {
#if !SHOOT_BOARD_INTERLOCK_BYPASS
        if (!board_comm_friction_ready(HAL_GetTick()))
        {
            shoot_stop();
            return;
        }
#endif
        shoot_run(rc.wheel);
        return;
    }

    shoot_stop();
}
