#ifndef PID_LOCATION_H
#define PID_LOCATION_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"

/* 位置式 PID 改进功能位掩码（可按位或 | 组合） */
typedef enum 
{
    PID_LOC_IMPROVE_NONE                      = 0x00U,
    PID_LOC_IMPROVE_INTEGRAL_LIMIT            = 0x01U, /* 积分限幅 + 抗饱和 */
    PID_LOC_IMPROVE_DERIVATIVE_ON_MEASUREMENT = 0x02U, /* 微分先行（防目标阶跃冲击） */
    PID_LOC_IMPROVE_TRAPEZOID_INTEGRAL        = 0x04U, /* 梯形积分 */
    PID_LOC_IMPROVE_OUTPUT_FILTER             = 0x08U, /* 输出一阶低通滤波 */
    PID_LOC_IMPROVE_CHANGING_INTEGRATION_RATE = 0x10U, /* 变速积分（积分分离） */
    PID_LOC_IMPROVE_DERIVATIVE_FILTER         = 0x20U, /* 微分项一阶低通滤波 */
} pid_loc_improve_e;

/* 位置式 PID 配置参数 */
typedef struct 
{
    float kp;
    float ki;
    float kd;
    float max_out;           /* 总输出限幅 (> 0) */
    float deadband;          /* 误差死区 (>= 0) */

    uint32_t improve;        /* pid_loc_improve_e 按位或组合 */
    float integral_limit;    /* 积分限幅 (> 0) */
    float coef_a;            /* 变速积分区间宽 A (> 0) */
    float coef_b;            /* 变速积分全额区间 B (>= 0) */
    float output_lpf_rc;     /* 输出低通 RC = 1 / (2π * fc) */
    float derivative_lpf_rc; /* 微分低通 RC */
} pid_loc_cfg_t;

/* 位置式 PID 运行实例 */
typedef struct 
{
    pid_loc_cfg_t cfg;

    float target;
    float measure;
    float last_measure;
    float err;
    float last_err;

    float p_out;
    float i_out;
    float i_term;
    float d_out;
    float last_d_out;

    float out;
    float last_out;

    uint32_t dwt_cnt;
    float dt;
    bool has_last;
    bool initialized;
} pid_loc_t;

err_t pid_loc_init(pid_loc_t *pid, const pid_loc_cfg_t *cfg);
void  pid_loc_reset(pid_loc_t *pid);
float pid_loc_calc(pid_loc_t *pid, float target, float measure);

#endif /* PID_LOCATION_H */