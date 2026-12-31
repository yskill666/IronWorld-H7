#ifndef POS_TUNE_H
#define POS_TUNE_H

#include <stdint.h>
#include "pid_location.h"

/* 编译期总开关：1=开启自动调参安全测试钩子；0=上场彻底编译移除 */
#ifndef SAFE_TUNE_ENABLED
#define SAFE_TUNE_ENABLED 1U
#endif

/* 28 字节：与 auto_tune_pos_swd.py TUNE_FMT="<IfffffI" 严格对齐 */
typedef struct
{
    volatile uint32_t enable;
    volatile float    target_deg;
    volatile float    angle_kp;
    volatile float    angle_ki;
    volatile float    angle_max_rpm;
    volatile float    speed_kp;
    volatile uint32_t apply_seq;
} pos_tune_t;

/* 24 字节：与 auto_tune_pos_swd.py FB_FMT="<ffhhIff" 严格对齐 */
typedef struct
{
    volatile float    target_deg;
    volatile float    actual_deg;
    volatile int16_t  speed_rpm;
    volatile int16_t  cmd;
    volatile uint32_t active;
    volatile float    limit_min_deg; /* 软限位下限（无限位填 0.0f） */
    volatile float    limit_max_deg; /* 软限位上限（无限位填 0.0f） */
} pos_tune_fb_t;

/* 单电机轴应用钩子：返回 1 表示本次已触发新目标与新参数 */
static inline uint8_t pos_tune_apply_single(pos_tune_t *tune,
                                            uint32_t *last_seq,
                                            pid_loc_t *angle_pid,
                                            pid_loc_t *speed_pid,
                                            float *target_deg)
{
    if (tune->enable == 0U)
    {
        return 0U;
    }

    if (tune->apply_seq == *last_seq)
    {
        return 0U;
    }

    *last_seq = tune->apply_seq;

    angle_pid->cfg.kp      = tune->angle_kp;
    angle_pid->cfg.ki      = tune->angle_ki;
    angle_pid->cfg.max_out = tune->angle_max_rpm;
    speed_pid->cfg.kp      = tune->speed_kp;

    *target_deg = tune->target_deg;
    return 1U;
}

/* 双电机同步轴应用钩子：同时更新左右两侧 PID 参数并接管共享目标值 */
static inline uint8_t pos_tune_apply_dual(pos_tune_t *tune,
                                          uint32_t *last_seq,
                                          pid_loc_t *angle_pid_a,
                                          pid_loc_t *speed_pid_a,
                                          pid_loc_t *angle_pid_b,
                                          pid_loc_t *speed_pid_b,
                                          float *target_deg)
{
    if (tune->enable == 0U)
    {
        return 0U;
    }

    if (tune->apply_seq == *last_seq)
    {
        return 0U;
    }

    *last_seq = tune->apply_seq;

    angle_pid_a->cfg.kp      = tune->angle_kp;
    angle_pid_a->cfg.ki      = tune->angle_ki;
    angle_pid_a->cfg.max_out = tune->angle_max_rpm;
    speed_pid_a->cfg.kp      = tune->speed_kp;

    angle_pid_b->cfg.kp      = tune->angle_kp;
    angle_pid_b->cfg.ki      = tune->angle_ki;
    angle_pid_b->cfg.max_out = tune->angle_max_rpm;
    speed_pid_b->cfg.kp      = tune->speed_kp;

    *target_deg = tune->target_deg;
    return 1U;
}

#endif /* POS_TUNE_H */
