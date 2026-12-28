/**
 * @file pitch_control_dr16.h
 * @brief Pitch 轴（DM4310P 位置-速度模式）独立控制接口
 */
#ifndef CALCULATE_PITCH_CONTROL_DR16_H
#define CALCULATE_PITCH_CONTROL_DR16_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"
#include "dm_motor.h"
#include "robot_mode.h"

typedef enum
{
    PITCH_MODE_DISABLE = 0, /* 失能（急停或离线） */
    PITCH_MODE_HOLD,        /* 保持当前目标角（图传调整 / 纯底盘直控） */
    PITCH_MODE_ACTIVE       /* ch_ry 积分控制俯仰 */
} pitch_mode_e;

typedef struct
{
    dm_motor_t   motor;
    pitch_mode_e mode;
    float        target_rad;
    uint32_t     last_cmd_tick;
    bool         enabled_sent;
    bool         inited;
} pitch_ctrl_t;

/* 供 Live Watch 观测 */
typedef struct
{
    float   target_deg; /* 目标角度（deg） */
    float   actual_deg; /* 实际角度（deg） */
    float   vel_rad_s;  /* 实际角速度（rad/s） */
    float   tor_nm;     /* 实际力矩（N·m） */
    uint8_t state;      /* 电机状态：0失能 1使能 >=8故障 */
    uint8_t mode;       /* 当前 pitch_mode_e */
} pitch_dbg_t;

extern pitch_dbg_t g_pitch_dbg;

err_t pitch_control_init(void);
void  Pitch_Mode(void);

#endif /* CALCULATE_PITCH_CONTROL_DR16_H */
