#ifndef PID_INCREMENTAL_H
#define PID_INCREMENTAL_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"

/* 增量式 PID 改进功能位掩码（独立前缀，可与 pid_location.h 同时引用） */
typedef enum 
{
    PID_INC_IMPROVE_NONE                      = 0x00U,
    PID_INC_IMPROVE_INTEGRAL_LIMIT            = 0x01U, /* 单步积分增量限幅 */
    PID_INC_IMPROVE_DERIVATIVE_ON_MEASUREMENT = 0x02U, /* 微分先行 */
    PID_INC_IMPROVE_TRAPEZOID_INTEGRAL        = 0x04U, /* 梯形积分 */
    PID_INC_IMPROVE_FEEDFORWARD               = 0x08U, /* 目标变化率前馈 */
    PID_INC_IMPROVE_OUTPUT_FILTER             = 0x10U, /* 输出一阶低通滤波 */
    PID_INC_IMPROVE_CHANGING_INTEGRATION_RATE = 0x20U, /* 变速积分 */
    PID_INC_IMPROVE_DERIVATIVE_FILTER         = 0x40U, /* 微分项低通滤波 */
} pid_inc_improve_e;

/* 增量式 PID 配置参数 */
typedef struct 
{
    float kp;
    float ki;
    float kd;
    float max_out;           /* 总输出限幅 (> 0) */
    float deadband;          /* 误差死区 (>= 0) */

    uint32_t improve;        /* pid_inc_improve_e 按位或组合 */
    float integral_limit;    /* 单步积分增量限幅 (> 0) */
    float coef_a;            /* 变速积分区间宽 A (> 0) */
    float coef_b;            /* 变速积分全额区间 B (>= 0) */
    float output_lpf_rc;     /* 输出低通 RC */
    float derivative_lpf_rc; /* 微分低通 RC */
    float kf;                /* 前馈系数 */
    float feedforward_max;   /* 前馈限幅 (> 0) */
} pid_inc_cfg_t;

/* 增量式 PID 运行实例 */
typedef struct 
{
    pid_inc_cfg_t cfg;

    float target;
    float last_target;
    float measure;
    float last_measure;
    float last2_measure;

    float err;
    float last_err;
    float last2_err;

    float p_inc;
    float i_inc;
    float d_inc;
    float last_d_inc;
    float out_inc;

    float out;
    float last_out;
    float raw_out;      /* 未经输出滤波的累加输出 */

    uint32_t dwt_cnt;
    float dt;
    uint8_t sample_cnt;
    bool initialized;
} pid_inc_t;

err_t pid_inc_init(pid_inc_t *pid, const pid_inc_cfg_t *cfg);
void  pid_inc_reset(pid_inc_t *pid);
float pid_inc_calc(pid_inc_t *pid, float target, float measure);

#endif /* PID_INCREMENTAL_H */