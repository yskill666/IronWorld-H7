#include "pid_location.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "bsp_dwt.h"
#include "comp_cmd.h"

/*内部辅助函数区*/
/*对传入的值限幅，limit是限制值*/
static float clamp_f(float val,float limit)
{
    if(limit<=0.0f)     return 0.0f;
    if(val>limit)       return limit;
    if(val<-limit)      return -limit;
    return val; 
}
/* 1. 算积分项（含梯形积分、变速积分、积分限幅抗饱和） */
static void calc_integral(pid_loc_t *pid, float dt)
{
    if (pid->cfg.ki == 0.0f) 
    {
        pid->i_term = 0.0f;
        pid->i_out  = 0.0f;
        return;
    }

    /* 梯形积分 vs 普通矩形积分 */
    if ((pid->cfg.improve & PID_LOC_IMPROVE_TRAPEZOID_INTEGRAL) && pid->has_last) 
    {
        pid->i_term = pid->cfg.ki * 0.5f * (pid->err + pid->last_err) * dt;
    } 
    else 
    {
        pid->i_term = pid->cfg.ki * pid->err * dt;
    }

    /* 变速积分（只当误差和积分同向、且有开启标志时才削弱） */
    if ((pid->cfg.improve & PID_LOC_IMPROVE_CHANGING_INTEGRATION_RATE) &&
        (pid->err * pid->i_out > 0.0f) &&
        (pid->cfg.coef_a > 0.0f)) 
    {
        float abs_err = fabsf(pid->err);
        if (abs_err > pid->cfg.coef_a + pid->cfg.coef_b) 
        {
            pid->i_term = 0.0f;
        } 
        else if (abs_err > pid->cfg.coef_b) 
        {
            pid->i_term *= (pid->cfg.coef_a + pid->cfg.coef_b - abs_err) / pid->cfg.coef_a;
        }
    }

    /* 积分限幅与抗饱和 */
    if (!(pid->cfg.improve & PID_LOC_IMPROVE_INTEGRAL_LIMIT)) 
    {
        pid->i_out += pid->i_term;
        return;
    }

   float temp_out = pid->p_out + pid->i_out + pid->i_term + pid->d_out;
    if (fabsf(temp_out) > pid->cfg.max_out)
    {
        if (pid->i_term * temp_out > 0.0f)
        {
            pid->i_term = 0.0f;
        }
    }
    pid->i_out = clamp_f(pid->i_out + pid->i_term, pid->cfg.integral_limit);
}

/* 2. 算微分项（含微分先行、微分滤波，首帧清零防冲击） */
static void calc_derivative(pid_loc_t *pid, float dt)
{
    if (!pid->has_last || pid->cfg.kd == 0.0f) 
    {
        pid->d_out = 0.0f;
        return;
    }

    if (pid->cfg.improve & PID_LOC_IMPROVE_DERIVATIVE_ON_MEASUREMENT) 
    {
        pid->d_out = pid->cfg.kd * (pid->last_measure - pid->measure) / dt;
    } 
    else 
    {
        pid->d_out = pid->cfg.kd * (pid->err - pid->last_err) / dt;
    }

    if (!(pid->cfg.improve & PID_LOC_IMPROVE_DERIVATIVE_FILTER))
    {
        return;
    }
    if (pid->cfg.derivative_lpf_rc <= 0.0f) 
    {
        return;
    }

    float alpha = dt / (pid->cfg.derivative_lpf_rc + dt);
    pid->d_out  = alpha * pid->d_out + (1.0f - alpha) * pid->last_d_out;
}
/*初始化*/

err_t pid_loc_init(pid_loc_t *pid, const pid_loc_cfg_t *cfg)
{
    if(pid==NULL) return PTR_NULL;
    if(cfg==NULL) return PTR_NULL;
    if (cfg->max_out<0.0f) return ARG_ERR;
    if (cfg->integral_limit<0.0f) return ARG_ERR;
    if(cfg->deadband<0.0f) return ARG_ERR;

    memset(pid, 0, sizeof(*pid));
    pid->cfg         = *cfg;
    pid->initialized = true;
    (void)bsp_dwt_get_delta_t(&pid->dwt_cnt);
    return OK;
    
}

void pid_loc_reset(pid_loc_t *pid)
{
    if (pid == NULL) {
        return;
    }
    pid->target       = 0.0f;
    pid->measure      = 0.0f;
    pid->last_measure = 0.0f;
    pid->err          = 0.0f;
    pid->last_err     = 0.0f;
    pid->p_out        = 0.0f;
    pid->i_out        = 0.0f;
    pid->i_term       = 0.0f;
    pid->d_out        = 0.0f;
    pid->last_d_out   = 0.0f;
    pid->out          = 0.0f;
    pid->last_out     = 0.0f;
    pid->has_last = false;
    (void)bsp_dwt_get_delta_t(&pid->dwt_cnt);
}

float pid_loc_calc(pid_loc_t *pid, float target, float measure)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    if (!pid->initialized)
    {
        return 0.0f;
    }
    if (!isfinite(target))
    {
        return 0.0f;
    }
    if (!isfinite(measure))
    {
        return 0.0f;
    }

    float dt = bsp_dwt_get_delta_t(&pid->dwt_cnt);

    if (!isfinite(dt))
    {
        return pid->out;
    }
    if (dt <= 1e-6f)
    {
        return pid->out;
    }

    pid->dt      = dt;
    pid->target  = target;
    pid->measure = measure;
    pid->err     = target - measure;

    bool in_deadband = false;
    if (pid->cfg.deadband > 0.0f)
    {
        if (fabsf(pid->err) <= pid->cfg.deadband)
        {
            in_deadband = true;
        }
    }

    if (in_deadband)
    {
        pid->i_term = 0.0f;
        pid->out    = 0.0f;
    }
    else
    {
        pid->p_out = pid->cfg.kp * pid->err;
        calc_derivative(pid, dt);
        calc_integral(pid, dt);

        pid->out = pid->p_out + pid->i_out + pid->d_out;

        if ((pid->cfg.improve & PID_LOC_IMPROVE_OUTPUT_FILTER) != 0U)
        {
            if (pid->cfg.output_lpf_rc > 0.0f)
            {
                if (pid->has_last)
                {
                    float alpha = dt / (pid->cfg.output_lpf_rc + dt);
                    pid->out    = alpha * pid->out + (1.0f - alpha) * pid->last_out;
                }
            }
        }
        pid->out = clamp_f(pid->out, pid->cfg.max_out);
    }

    pid->last_measure = pid->measure;
    pid->last_err     = pid->err;
    pid->last_d_out   = pid->d_out;
    pid->last_out     = pid->out;
    pid->has_last     = true;
    return pid->out;
}