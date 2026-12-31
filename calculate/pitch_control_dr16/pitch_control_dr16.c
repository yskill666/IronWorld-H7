/**
 * @file pitch_control_dr16.c
 * @brief Pitch 轴（DM4310P POS_SPD 模式）控制实现
 */
#include "pitch_control_dr16.h"

#include "dr16.h"
#include "dr16_task.h"
#include "main.h"
#include "robot_mode.h"

/* ==================== 上位机参数与限位（连上位机后按实物改这里） ==================== */

#define PITCH_CAN_BUS               BSP_CAN1
#define PITCH_CMD_ID                (0x0AU)     /* ESC_ID（POS_SPD 实际发 0x10A） */
#define PITCH_MST_ID                (0x20U)     /* MST_ID（电机反馈帧 ID） */
#define PITCH_PMAX_RAD              (12.5f)     /* 须与达妙上位机 PMAX 一致 */
#define PITCH_VMAX_RAD_S            (100.0f)     /* 须与达妙上位机 VMAX 一致 */
#define PITCH_TMAX_NM               (10.0f)     /* 须与达妙上位机 TMAX 一致 */
#define PITCH_REVERSED              (true)     /* 推杆向下若低头则改 true */

/* 0：只读反馈不使能不发位置（首次上电核对 ID 与限位）；1：正常使能控制 */
#define PITCH_ACTUATION_ENABLED     (1)

#define PITCH_DEG_TO_RAD            (0.0174532925f)
#define PITCH_RAD_TO_DEG            (57.2957795f)

/* 机械软限位（deg，首测先保守，实测后再放宽） */
#define PITCH_MIN_DEG               (12.0f)
#define PITCH_MAX_DEG               (65.0f)
#define PITCH_MIN_RAD               (PITCH_MIN_DEG * PITCH_DEG_TO_RAD)
#define PITCH_MAX_RAD               (PITCH_MAX_DEG * PITCH_DEG_TO_RAD)

#define PITCH_CTRL_DT_S             (0.002f)    /* 2ms 控制周期 */
#define PITCH_INTEG_RAD_S           (1.2f)      /* 满杆俯仰角速度（rad/s，约 69°/s） */
#define PITCH_TRACK_VEL_RAD_S       (3.0f)      /* POS_SPD 内部速度上限（rad/s） */
#define PITCH_STICK_DEADBAND        (0.03f)
#define PITCH_OFFLINE_MS            (100U)
#define PITCH_ENABLE_RETRY_MS       (50U)

#define DM_STATE_DISABLED           (0U)
#define DM_STATE_ENABLED            (1U)
#define DM_STATE_FAULT_MIN          (8U)

/* ==================== 静态控制块 ==================== */

static pitch_ctrl_t s_pitch;
pitch_dbg_t g_pitch_dbg;

/* ==================== 内部辅助函数 ==================== */

#if PITCH_ACTUATION_ENABLED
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

static float apply_deadband(float x)
{
    if (x > PITCH_STICK_DEADBAND)
    {
        return x;
    }
    if (x < -PITCH_STICK_DEADBAND)
    {
        return x;
    }
    return 0.0f;
}
#endif

static void pitch_stop(uint32_t now_tick)
{
    s_pitch.mode = PITCH_MODE_DISABLE;
    g_pitch_dbg.mode = (uint8_t)PITCH_MODE_DISABLE;

#if PITCH_ACTUATION_ENABLED
    if (s_pitch.enabled_sent)
    {
        (void)dm_motor_disable(&s_pitch.motor);
        s_pitch.enabled_sent  = false;
        s_pitch.last_cmd_tick = now_tick;
    }
#else
    (void)now_tick;
#endif
}

/* 自动清错与重使能（防止电机比主控晚通电导致不响应） */
#if PITCH_ACTUATION_ENABLED
static bool pitch_ensure_enabled(const dm_motor_fb_t *fb, uint32_t now_tick)
{
    if (fb->state == DM_STATE_ENABLED)
    {
        s_pitch.enabled_sent = true;
        return true;
    }

    if ((uint32_t)(now_tick - s_pitch.last_cmd_tick) < PITCH_ENABLE_RETRY_MS)
    {
        return false;
    }

    s_pitch.last_cmd_tick = now_tick;
    if (fb->state >= DM_STATE_FAULT_MIN)
    {
        (void)dm_motor_clear_err(&s_pitch.motor);
        return false;
    }

    (void)dm_motor_enable(&s_pitch.motor);
    s_pitch.enabled_sent = true;
    return false;
}
#endif

/* ==================== 对外接口 ==================== */

err_t pitch_control_init(void)
{
    dm_motor_cfg_t cfg =
    {
        .can_id   = PITCH_CAN_BUS,
        .cmd_id   = PITCH_CMD_ID,
        .mst_id   = PITCH_MST_ID,
        .mode     = DM_MOTOR_MODE_POS_SPD,
        .pmax     = PITCH_PMAX_RAD,
        .vmax     = PITCH_VMAX_RAD_S,
        .tmax     = PITCH_TMAX_NM,
        .reversed = PITCH_REVERSED,
    };

    err_t ret = dm_motor_init(&s_pitch.motor, &cfg);
    if (ret != OK)
    {
        return ret;
    }

    s_pitch.mode          = PITCH_MODE_DISABLE;
    s_pitch.target_rad    = 0.0f;
    s_pitch.last_cmd_tick = 0U;
    s_pitch.enabled_sent  = false;
    s_pitch.inited        = true;
    return OK;
}

void Pitch_Mode(void)
{
    if (!s_pitch.inited)
    {
        return;
    }

    uint32_t now_tick = HAL_GetTick();
    dm_motor_fb_t fb;
    if (dm_motor_get_feedback(&s_pitch.motor, &fb) != OK)
    {
        return;
    }

    g_pitch_dbg.actual_deg = fb.pos_rad * PITCH_RAD_TO_DEG;
    g_pitch_dbg.vel_rad_s  = fb.vel_rad_s;
    g_pitch_dbg.tor_nm     = fb.tor_nm;
    g_pitch_dbg.state      = fb.state;

    dr16_cmd_t rc;
    if (!DR16_GetCmd(&g_dr16, &rc))
    {
        pitch_stop(now_tick);
        return;
    }

    const robot_perm_t *perm = robot_mode_get_perm();
    pitch_mode_e next_mode = PITCH_MODE_HOLD;
    if (perm->pitch_active)
    {
        next_mode = PITCH_MODE_ACTIVE;
    }

#if !PITCH_ACTUATION_ENABLED
    /* 失能态也每 20 ms 发一次 0xFD：电机不出力，但会持续回传 0x20 实时反馈 */
    if ((uint32_t)(now_tick - s_pitch.last_cmd_tick) >= 20U)
    {
        s_pitch.last_cmd_tick = now_tick;
        (void)dm_motor_disable(&s_pitch.motor);
    }

    s_pitch.mode           = next_mode;
    g_pitch_dbg.mode       = (uint8_t)next_mode;
    g_pitch_dbg.target_deg = g_pitch_dbg.actual_deg;
    return;
#else
    if (!perm->enable_all)
    {
        pitch_stop(now_tick);
        return;
    }

    /* 从失能切到工作档时，先对齐当前实际位置，防止上电猛抬头 */
    if (s_pitch.mode == PITCH_MODE_DISABLE)
    {
        if (fb.valid)
        {
            s_pitch.target_rad = clamp_range(fb.pos_rad, PITCH_MIN_RAD, PITCH_MAX_RAD);
        }
    }

    /* 未在线或未使能时先补发使能，不发位置指令 */
    if (!dm_motor_is_online(&s_pitch.motor, now_tick, PITCH_OFFLINE_MS))
    {
        if ((uint32_t)(now_tick - s_pitch.last_cmd_tick) >= PITCH_ENABLE_RETRY_MS)
        {
            s_pitch.last_cmd_tick = now_tick;
            (void)dm_motor_enable(&s_pitch.motor);
        }
        return;
    }

    if (!pitch_ensure_enabled(&fb, now_tick))
    {
        return;
    }

    if (next_mode == PITCH_MODE_ACTIVE)
    {
        float ry       = apply_deadband(rc.ch_ry);
        float next_rad = s_pitch.target_rad + (ry * PITCH_INTEG_RAD_S * PITCH_CTRL_DT_S);
        s_pitch.target_rad = clamp_range(next_rad, PITCH_MIN_RAD, PITCH_MAX_RAD);
    }

    s_pitch.mode           = next_mode;
    g_pitch_dbg.target_deg = s_pitch.target_rad * PITCH_RAD_TO_DEG;
    g_pitch_dbg.mode       = (uint8_t)next_mode;

    (void)dm_motor_send_pos_spd(&s_pitch.motor, s_pitch.target_rad, PITCH_TRACK_VEL_RAD_S);
#endif
}
