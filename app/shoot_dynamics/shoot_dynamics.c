/**
 * @file shoot_dynamics.c
 * @brief 拨盘发射状态机实现
 */
#include "shoot_dynamics.h"

#include <math.h>
#include <string.h>

static bool shoot_is_jamming(const shoot_dynamics_t *dyn,
                             float actual_deg,
                             float speed_rpm,
                             float current)
{
    if (fabsf(dyn->target_deg - actual_deg) <= dyn->cfg.jam_done_tol_deg)
    {
        return false;
    }
    if (fabsf(current) < dyn->cfg.jam_current_th)
    {
        return false;
    }
    if (fabsf(speed_rpm) > dyn->cfg.jam_speed_th_rpm)
    {
        return false;
    }
    return true;
}

static bool shoot_handle_track(shoot_dynamics_t *dyn,
                               bool fire,
                               float actual_deg,
                               float speed_rpm,
                               float current,
                               uint32_t dt_ms)
{
    if (fire)
    {
        dyn->target_deg += dyn->step_deg;
        dyn->shot_cnt++;
    }

    if (!shoot_is_jamming(dyn, actual_deg, speed_rpm, current))
    {
        dyn->jam_timer_ms = 0U;
        if (fabsf(dyn->target_deg - actual_deg) <= dyn->cfg.jam_done_tol_deg)
        {
            dyn->jam_retries = 0U;
        }
        return true;
    }

    dyn->jam_timer_ms += dt_ms;
    if (dyn->jam_timer_ms < dyn->cfg.jam_time_ms)
    {
        return true;
    }

    if (dyn->jam_retries == 0U)
    {
        dyn->jam_total_cnt++;
    }
    dyn->jam_retries++;

    if (dyn->jam_retries > dyn->cfg.jam_max_retries)
    {
        dyn->state = SHOOT_STATE_FAULT;
        return false;
    }

    dyn->resume_deg   = dyn->target_deg;
    dyn->target_deg   = actual_deg - dyn->cfg.jam_reverse_deg;
    dyn->jam_timer_ms = 0U;
    dyn->rev_timer_ms = 0U;
    dyn->state        = SHOOT_STATE_REVERSE;
    return true;
}

static void shoot_handle_reverse(shoot_dynamics_t *dyn,
                                 float actual_deg,
                                 uint32_t dt_ms)
{
    dyn->rev_timer_ms += dt_ms;

    bool done = false;
    if (fabsf(dyn->target_deg - actual_deg) <= dyn->cfg.jam_done_tol_deg)
    {
        done = true;
    }
    if (dyn->rev_timer_ms >= dyn->cfg.jam_reverse_max_ms)
    {
        done = true;
    }

    if (done)
    {
        dyn->target_deg   = dyn->resume_deg;
        dyn->jam_timer_ms = 0U;
        dyn->rev_timer_ms = 0U;
        dyn->state        = SHOOT_STATE_TRACK;
    }
}

void shoot_dynamics_init(shoot_dynamics_t *dyn, const shoot_dynamics_cfg_t *cfg)
{
    if (dyn == NULL)
    {
        return;
    }
    if (cfg == NULL)
    {
        return;
    }

    memset(dyn, 0, sizeof(*dyn));
    dyn->cfg = *cfg;

    if (dyn->cfg.slots_per_rev == 0U)
    {
        dyn->cfg.slots_per_rev = SHOOT_DEFAULT_SLOTS_PER_REV;
    }

    dyn->step_deg = SHOOT_FULL_CIRCLE_DEG / (float)dyn->cfg.slots_per_rev;
    dyn->state    = SHOOT_STATE_IDLE;
}

bool shoot_dynamics_step(shoot_dynamics_t *dyn,
                         bool enable,
                         bool fire,
                         float actual_deg,
                         float speed_rpm,
                         float current,
                         uint32_t dt_ms)
{
    if (dyn == NULL)
    {
        return false;
    }

    if (!enable)
    {
        dyn->state        = SHOOT_STATE_IDLE;
        dyn->target_deg   = actual_deg;
        dyn->jam_timer_ms = 0U;
        dyn->rev_timer_ms = 0U;
        dyn->jam_retries  = 0U;
        return false;
    }

    if (dyn->state == SHOOT_STATE_IDLE)
    {
        dyn->target_deg   = actual_deg;
        dyn->jam_timer_ms = 0U;
        dyn->rev_timer_ms = 0U;
        dyn->jam_retries  = 0U;
        dyn->state        = SHOOT_STATE_TRACK;
    }

    if (dyn->state == SHOOT_STATE_FAULT)
    {
        return false;
    }

    if (dyn->state == SHOOT_STATE_TRACK)
    {
        return shoot_handle_track(dyn, fire, actual_deg, speed_rpm, current, dt_ms);
    }

    shoot_handle_reverse(dyn, actual_deg, dt_ms);
    return true;
}