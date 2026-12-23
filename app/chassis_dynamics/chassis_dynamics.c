#include "chassis_dynamics.h"

#include <math.h>
#include <stddef.h>

/* ==================== 物理常量 ==================== */
#define CHASSIS_GRAVITY_N         (20.0f)   /* 车重等效项（用于 IMU 重力前馈） */
#define CHASSIS_WHEEL_RADIUS_M    (0.076f)  /* 轮子半径 (m) */
#define CHASSIS_TORQUE_TO_CURRENT (1000.0f) /* 力矩到电流换算系数 */
#define CHASSIS_SQRT2_OVER_2      (0.70710678118f)

#define CHASSIS_COM_GAIN_MAX      (3.0f)    /* 偏心补偿强度上限 */
#define CHASSIS_COM_RATIO_MAX     (0.8f)    /* 等效偏移安全上限，防单侧趋近 0 */
#define CHASSIS_TRIM_MIN          (0.05f)
#define CHASSIS_TRIM_MAX          (1.0f)

/* ==================== 内部状态 ==================== */
/* 分轴解耦权重：dy 只影响 vx（直走），dx 只影响 vy（横移），wz 保持对称 */
static float s_wx_left  = 1.0f;
static float s_wx_right = 1.0f;
static float s_wy_front = 1.0f;
static float s_wy_rear  = 1.0f;

static float s_k_trim[CHASSIS_DYNAMICS_WHEEL_COUNT] = 
{
    1.0f, 1.0f, 1.0f, 1.0f
};

static float s_pitch = 0.0f;
static float s_roll  = 0.0f;
static float s_mp    = 0.0f;

static float clamp_range(float val, float min_val, float max_val)
{
    if (val < min_val)
    {
        return min_val;
    }
    if (val > max_val)
    {
        return max_val;
    }
    return val;
}
void chassis_dynamics_set_config(const chassis_dynamics_config_t *cfg)
{
    if (cfg == NULL)
    {
        return;
    }
    if (cfg->half_wheelbase_m <= 0.0f)
    {
        return;
    }
    if (cfg->half_track_m <= 0.0f)
    {
        return;
    }

    float l_sum = cfg->half_wheelbase_m + cfg->half_track_m;
    float gain  = clamp_range(cfg->com_gain, 0.0f, CHASSIS_COM_GAIN_MAX);
    float dx    = clamp_range(gain * (cfg->dx_m / l_sum),
                              -CHASSIS_COM_RATIO_MAX, CHASSIS_COM_RATIO_MAX);
    float dy    = clamp_range(gain * (cfg->dy_m / l_sum),
                              -CHASSIS_COM_RATIO_MAX, CHASSIS_COM_RATIO_MAX);

    float inv_x = 1.0f / (1.0f + fabsf(dy));
    float inv_y = 1.0f / (1.0f + fabsf(dx));

    /* 左右偏心 dy -> 调节左右侧直走 vx 权重 */
    s_wx_left  = (1.0f + dy) * inv_x;
    s_wx_right = (1.0f - dy) * inv_x;

    /* 前后偏心 dx -> 调节前后侧横移 vy 权重 */
    s_wy_front = (1.0f + dx) * inv_y;
    s_wy_rear  = (1.0f - dx) * inv_y;

    for (unsigned i = 0U; i < CHASSIS_DYNAMICS_WHEEL_COUNT; i++)
    {
        s_k_trim[i] = clamp_range(cfg->k_trim[i], CHASSIS_TRIM_MIN, CHASSIS_TRIM_MAX);
    }
}

void chassis_dynamics_set_attitude(float y, float p, float r,
                                   float my, float mp)
{
    (void)y;
    (void)my;
    s_pitch = p;
    s_roll  = r;
    s_mp    = mp;
}

void chassis_dynamics_inverse(float vx, float vy, float wz,
                              float o[CHASSIS_DYNAMICS_WHEEL_COUNT])
{
    if (o == NULL)
    {
        return;
    }

    const float s = CHASSIS_SQRT2_OVER_2;

    /* 按实车验证通过的符号矩阵，输出顺序 [FL, FR, RL, RR] = [4, 3, 2, 1] */
    /* 当前 [FL, FR, RL, RR] = [3, 2, 4, 1] */
    o[0] = ( s * vx * s_wx_left  + s * vy * s_wy_front + wz) * s_k_trim[0]; /* FL: 左前 (3号) */
    o[1] = (-s * vx * s_wx_right + s * vy * s_wy_front + wz) * s_k_trim[1]; /* FR: 右前 (2号) */
    o[2] = ( s * vx * s_wx_left  - s * vy * s_wy_rear  + wz) * s_k_trim[2]; /* RL: 左后 (4号) */
    o[3] = (-s * vx * s_wx_right - s * vy * s_wy_rear  + wz) * s_k_trim[3]; /* RR: 右后 (1号) */
}

void chassis_dynamics_feedforward(float o[CHASSIS_DYNAMICS_WHEEL_COUNT])
{
    if (o == NULL)
    {
        return;
    }

    float p = s_pitch - s_mp;
    float r = s_roll;
    float q = 1.41421356237f * CHASSIS_WHEEL_RADIUS_M * CHASSIS_TORQUE_TO_CURRENT;

    /* 未接 IMU 时 s_pitch / s_roll / s_mp 均为 0，输出自然为 0 */
    o[0] = (-CHASSIS_GRAVITY_N * sinf(r) - CHASSIS_GRAVITY_N * sinf(p)) * q;
    o[1] = ( CHASSIS_GRAVITY_N * sinf(r) - CHASSIS_GRAVITY_N * sinf(p)) * q;
    o[2] = (-CHASSIS_GRAVITY_N * sinf(r) + CHASSIS_GRAVITY_N * sinf(p)) * q;
    o[3] = ( CHASSIS_GRAVITY_N * sinf(r) + CHASSIS_GRAVITY_N * sinf(p)) * q;
}