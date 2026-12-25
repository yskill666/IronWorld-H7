/**
 * @file shoot_control_dr16.h
 * @brief 发射机构拨盘控制接口（M2006 双环位置控制 + DR16 调控）
 */
#ifndef CALCULATE_SHOOT_CONTROL_DR16_H
#define CALCULATE_SHOOT_CONTROL_DR16_H

#include <stdbool.h>
#include <stdint.h>

#include "comp_cmd.h"
#include "dj_motor_def.h"
#include "pid_location.h"
#include "shoot_dynamics.h"

typedef struct
{
    bool     inited;
    uint16_t last_raw;
    int64_t  total;
    float    deg;
} shoot_enc_t;

typedef struct
{
    dj_motor_t          motor;
    dj_motor_feedback_t fb;
    pid_loc_t           pid_angle;
    pid_loc_t           pid_speed;
    shoot_dynamics_t    dyn;
    shoot_enc_t         enc;
    bool                inited;
    bool                last_pressed;
} shoot_ctrl_t;

typedef struct
{
    float   target_deg;
    float   actual_deg;
    int16_t actual_rpm;
    int16_t cmd_out;
    uint8_t state;
} shoot_dbg_t;

extern shoot_dbg_t g_shoot_dbg;

err_t shoot_control_init(dj_motor_bus_t *can1_bus);
void  shoot_pid_init(void);
void  Shoot_Mode(void);

#endif /* CALCULATE_SHOOT_CONTROL_DR16_H */