/**
 * @file gimbal_control_dr16.h
 * @brief 云台 Yaw（GM6020）控制接口
 */
#ifndef CALCULATE_GIMBAL_CONTROL_DR16_H
#define CALCULATE_GIMBAL_CONTROL_DR16_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "pid_location.h"
#include "robot_mode.h"

typedef struct
{
    dj_motor_bus_t *bus;
    dj_motor_t      motor;
    pid_loc_t       pid_angle;
    pid_loc_t       pid_speed;
    robot_gimbal_mode_e mode;
    float           target_deg;
    bool            inited;
} gimbal_ctrl_t;

/* 供 Live Watch 观测的扁平调试结构 */
typedef struct
{
    uint16_t ecd_raw;    /* 原始编码器值（标定中位时直接抄这个数） */
    float    target_deg; /* 目标角度（deg） */
    float    actual_deg; /* 实际角度（deg） */
    int16_t  speed_rpm;  /* 实际转速（rpm） */
    int16_t  cmd;        /* 下发电压指令 */
    uint8_t  mode;       /* 当前 robot_gimbal_mode_e */
} gimbal_dbg_t;

extern gimbal_dbg_t g_gimbal_dbg;

err_t gimbal_control_init(dj_motor_bus_t *can1_bus);
void  gimbal_pid_init(void);
void  Gimbal_Mode(void);

#endif /* CALCULATE_GIMBAL_CONTROL_DR16_H */
