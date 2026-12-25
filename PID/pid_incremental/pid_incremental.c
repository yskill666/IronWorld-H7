#include "pid_incremental.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "bsp_dwt.h"

/* 对称限幅：把 val 死死卡在 [-limit, +limit] 之间 */
static float clamp_f(float val, float limit)
{
    if (limit <= 0.0f) return 0.0f;   /* 限幅值非法，直接返回 0 */
    if (val > limit)   return limit;  /* 超过上限，卡在 +limit */
    if (val < -limit)  return -limit; /* 低于下限，卡在 -limit */
    return val;
}

/* 计算本轮积分增量 ΔI */
static void calc_integral_inc(pid_inc_t *pid, float dt)
{
    if (pid->cfg.ki == 0.0f) 
    {
        pid->i_inc = 0.0f;
        return;
    }

    /* 梯形积分（可选）：用相邻两次误差的平均值算积分，500Hz 下一般不开 */
    if ((pid->cfg.improve & PID_INC_IMPROVE_TRAPEZOID_INTEGRAL) && pid->sample_cnt >= 1U) 
    {
        pid->i_inc = pid->cfg.ki * 0.5f * (pid->err + pid->last_err) * dt;
    } 
    else 
    {
        /* 普通矩形积分：ΔI = Ki * e(k) * dt */
        pid->i_inc = pid->cfg.ki * pid->err * dt;
    }

    /* 变速积分（可选）：误差小时满额积分，误差大时削弱/停掉积分，防启动超调 */
    if ((pid->cfg.improve & PID_INC_IMPROVE_CHANGING_INTEGRATION_RATE) && pid->cfg.coef_a > 0.0f) 
    {
        float abs_err = fabsf(pid->err);
        if (abs_err > pid->cfg.coef_a + pid->cfg.coef_b) 
        {
            pid->i_inc = 0.0f; /* 误差太大，本轮不积分 */
        } 
        else if (abs_err > pid->cfg.coef_b) 
        {
            /* 过渡区：按比例线性削弱积分 */
            pid->i_inc *= (pid->cfg.coef_a + pid->cfg.coef_b - abs_err) / pid->cfg.coef_a;
        }
    }

    /* 积分增量限幅：防止单步增量过大 */
    if (pid->cfg.improve & PID_INC_IMPROVE_INTEGRAL_LIMIT)
    {
        pid->i_inc = clamp_f(pid->i_inc, pid->cfg.integral_limit);
    }
}

/* 计算本轮微分增量 ΔD */
static void calc_derivative_inc(pid_inc_t *pid, float dt)
{
    /* 前两帧历史误差还没攒够，不做微分，防止刚上电猛抽一下 */
    if (pid->sample_cnt < 2U || pid->cfg.kd == 0.0f) 
    {
        pid->d_inc      = 0.0f;
        pid->last_d_inc = 0.0f;
        return;
    }

    /* 微分先行（可选）：只对实际反馈求二阶差分，目标值突变时不会产生尖峰 */
    if (pid->cfg.improve & PID_INC_IMPROVE_DERIVATIVE_ON_MEASUREMENT) 
    {
        pid->d_inc = -pid->cfg.kd * (pid->measure - 2.0f * pid->last_measure + pid->last2_measure) / dt;
    } 
    else 
    {
        /* 标准增量式微分：ΔD = Kd * (e(k) - 2*e(k-1) + e(k-2)) / dt */
        pid->d_inc = pid->cfg.kd * (pid->err - 2.0f * pid->last_err + pid->last2_err) / dt;
    }

    /* 微分低通滤波（可选）：平滑编码器测速噪声 */
    if ((pid->cfg.improve & PID_INC_IMPROVE_DERIVATIVE_FILTER) && pid->cfg.derivative_lpf_rc > 0.0f) 
    {
        float alpha = dt / (pid->cfg.derivative_lpf_rc + dt);
        pid->d_inc  = alpha * pid->d_inc + (1.0f - alpha) * pid->last_d_inc;
    }
    pid->last_d_inc = pid->d_inc;
}

/* 计算本轮前馈增量 ΔFF（可选）：目标变化越快，提前给一点输出补偿 */
static float calc_feedforward_inc(const pid_inc_t *pid)
{
    if ((pid->cfg.improve & PID_INC_IMPROVE_FEEDFORWARD) == 0U)
    {
        return 0.0f;
    }
    if (pid->sample_cnt < 1U)
    {
        return 0.0f;
    }

    float ff_inc = pid->cfg.kf * (pid->target - pid->last_target);
    if (pid->cfg.feedforward_max > 0.0f)
    {
        ff_inc = clamp_f(ff_inc, pid->cfg.feedforward_max);
    }
    return ff_inc;
}

/* 初始化增量式 PID：拷贝配置、清零状态、打下第一次 DWT 时间戳 */
err_t pid_inc_init(pid_inc_t *pid, const pid_inc_cfg_t *cfg)
{
    if (pid == NULL)  return PTR_NULL;
    if (cfg == NULL)  return PTR_NULL;
    
    if(cfg->max_out < 0.0f)         return ARG_ERR;
    if(cfg->integral_limit < 0.0f)  return ARG_ERR;
    if(cfg->deadband < 0.0f)        return ARG_ERR;
    if(cfg->feedforward_max < 0.0f) return ARG_ERR;

    memset(pid, 0, sizeof(*pid));
    pid->cfg         = *cfg;
    pid->initialized = true;
    (void)bsp_dwt_get_delta_t(&pid->dwt_cnt); /* 记录起始时刻，避免首帧 dt 巨大 */
    return OK;
}

/* 复位运行状态（急停、掉线恢复、切模式时调用，保留 kp/ki/kd 配置） */
void pid_inc_reset(pid_inc_t *pid)
{
    if (pid == NULL) 
    {
        return;
    }
    pid->target        = 0.0f;
    pid->last_target   = 0.0f;
    pid->measure       = 0.0f;
    pid->last_measure  = 0.0f;
    pid->last2_measure = 0.0f;
    pid->err           = 0.0f;
    pid->last_err      = 0.0f;
    pid->last2_err     = 0.0f;
    pid->p_inc         = 0.0f;
    pid->i_inc         = 0.0f;
    pid->d_inc         = 0.0f;
    pid->last_d_inc    = 0.0f;
    pid->out_inc       = 0.0f;
    pid->raw_out       = 0.0f;
    pid->out           = 0.0f;
    pid->last_out      = 0.0f;
    pid->sample_cnt    = 0U;
    (void)bsp_dwt_get_delta_t(&pid->dwt_cnt); /* 同步刷新时间戳 */
}

float pid_inc_calc(pid_inc_t *pid, float target, float measure)
{
    if (pid == NULL || !pid->initialized) 
    {
        return 0.0f;
    }
    if (!isfinite(target) || !isfinite(measure)) 
    {
        return 0.0f; /* 防 NaN / Inf 炸掉整个控制输出 */
    }

    /* 自动计算距离上次调用过了多少秒 */
    float dt = bsp_dwt_get_delta_t(&pid->dwt_cnt);
    if (!isfinite(dt) || dt <= 1e-6f) 
    {
        return pid->out; /* 时间间隔太小，防除以 0，直接沿用上次输出 */
    }

    /* 1. 滚动保存历史值（上上次 <- 上次 <- 本次） */
    pid->dt            = dt;
    pid->last2_measure = pid->last_measure;
    pid->last_measure  = pid->measure;
    pid->last_target   = pid->target;
    pid->last2_err     = pid->last_err;
    pid->last_err      = pid->err;

    /* 2. 更新本轮目标、反馈和误差 */
    pid->target  = target;
    pid->measure = measure;
    pid->err     = target - measure;

/* 3. 死区内不增加也不减少输出，保持上次输出稳定 */
    if (pid->cfg.deadband > 0.0f)
    {
        if (fabsf(pid->err) <= pid->cfg.deadband)
        {
            pid->out_inc = 0.0f;
            pid->i_inc   = 0.0f;
            if (pid->sample_cnt < 2U)
            {
                pid->sample_cnt++;
            }
            return pid->out;
        }
    }

    /* 4. 分别算出 ΔP、ΔI、ΔD、ΔFF */
    pid->p_inc = pid->cfg.kp * (pid->err - pid->last_err);
    calc_integral_inc(pid, dt);
    calc_derivative_inc(pid, dt);
    float ff_inc = calc_feedforward_inc(pid);

    /* 5. 累加总增量：u_raw(k) = u_raw(k-1) + Δu(k)（与输出滤波解耦） */
    pid->out_inc = pid->p_inc + pid->i_inc + pid->d_inc + ff_inc;
    pid->raw_out = clamp_f(pid->raw_out + pid->out_inc, pid->cfg.max_out);

    /* 6. 输出低通滤波（可选）：仅平滑 raw_out -> out，不衰减内部增益 */
    bool use_out_lpf = false;
    if ((pid->cfg.improve & PID_INC_IMPROVE_OUTPUT_FILTER) != 0U)
    {
        if (pid->cfg.output_lpf_rc > 0.0f)
        {
            if (pid->sample_cnt >= 1U)
            {
                use_out_lpf = true;
            }
        }
    }

    if (use_out_lpf)
    {
        float alpha = dt / (pid->cfg.output_lpf_rc + dt);
        pid->out    = alpha * pid->raw_out + (1.0f - alpha) * pid->last_out;
    }
    else
    {
        pid->out = pid->raw_out;
    }

    /* 7. 最终输出限幅（最后一道安全防线） */
    pid->out      = clamp_f(pid->out, pid->cfg.max_out);
    pid->last_out = pid->out;

    if (pid->sample_cnt < 2U) 
    {
        pid->sample_cnt++;
    }
    return pid->out;
}