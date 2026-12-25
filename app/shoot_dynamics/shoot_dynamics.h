/**
 * @file shoot_dynamics.h
 * @brief 拨盘发射状态机（单发步进 + 堵转自动反拨 + 连续卡弹保护）
 */
#ifndef APP_SHOOT_DYNAMICS_H
#define APP_SHOOT_DYNAMICS_H

#include <stdbool.h>
#include <stdint.h>

#define SHOOT_DEFAULT_SLOTS_PER_REV (6U)
#define SHOOT_FULL_CIRCLE_DEG       (360.0f)

typedef enum
{
    SHOOT_STATE_IDLE = 0, /* 停机待命 */
    SHOOT_STATE_TRACK,    /* 正常跟踪目标角 */
    SHOOT_STATE_REVERSE,  /* 卡弹反拨退弹 */
    SHOOT_STATE_FAULT,    /* 连续反拨失败，锁止输出，切回停机即复位 */
} shoot_state_e;

typedef struct
{
    uint8_t  slots_per_rev;      /* 拨盘每圈弹槽数（6 槽 = 60 deg/发） */
    float    jam_current_th;     /* 堵转电流阈值（M2006 原始值） */
    float    jam_speed_th_rpm;   /* 堵转转速阈值（转子 RPM） */
    uint32_t jam_time_ms;        /* 堵转持续判定时间 (ms) */
    float    jam_reverse_deg;    /* 反拨回退角度 (deg) */
    uint32_t jam_reverse_max_ms; /* 反拨最长超时 (ms) */
    float    jam_done_tol_deg;   /* 到位判稳容差 (deg) */
    uint8_t  jam_max_retries;    /* 最大连续反拨次数 */
} shoot_dynamics_cfg_t;

typedef struct
{
    shoot_dynamics_cfg_t cfg;
    shoot_state_e        state;

    float    step_deg;
    float    target_deg;
    float    resume_deg;
    uint32_t jam_timer_ms;
    uint32_t rev_timer_ms;
    uint8_t  jam_retries;
    uint32_t shot_cnt;
    uint32_t jam_total_cnt;
} shoot_dynamics_t;

void shoot_dynamics_init(shoot_dynamics_t *dyn, const shoot_dynamics_cfg_t *cfg);

/**
 * @brief 状态机单步更新（自动处理步进、卡弹反拨与故障锁止）
 * @return true: 使用 dyn->target_deg 跑双环 PID；false: 清 PID 发 0
 */
bool shoot_dynamics_step(shoot_dynamics_t *dyn,
                         bool enable,
                         bool fire,
                         float actual_deg,
                         float speed_rpm,
                         float current,
                         uint32_t dt_ms);

#endif /* APP_SHOOT_DYNAMICS_H */