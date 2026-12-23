/**
 * @file chassis_control_dr16.h
 * @brief 麦克纳姆轮/全向轮底盘控制接口（对标原工程）
 */
#ifndef CALCULATE_CHASSIS_CONTROL_DR16_H
#define CALCULATE_CHASSIS_CONTROL_DR16_H

#include <stdint.h>
#include <stdbool.h>
#include "comp_cmd.h"

/** 底盘电机数量（四轮） */
#define CHASSIS_MOTOR_COUNT (4U)
/* 专供 Live Watch 观测：一屏看齐四轮，不用翻多层结构体 */
typedef struct 
{
    float   target[CHASSIS_MOTOR_COUNT]; /* FL, FR, RL, RR 目标转速 */
    int16_t speed[CHASSIS_MOTOR_COUNT];  /* FL, FR, RL, RR 实际转速 */
    int16_t cmd[CHASSIS_MOTOR_COUNT];    /* FL, FR, RL, RR 下发电流 */
} chassis_dbg_t;
/** 底盘电机索引枚举，固定 [FL, FR, RL, RR] */
typedef enum {
    CHASSIS_MOTOR_FL = 0, /* 左前轮：3 号电机 */
    CHASSIS_MOTOR_FR = 1, /* 右前轮：2 号电机 */
    CHASSIS_MOTOR_RL = 2, /* 左后轮：4 号电机 */
    CHASSIS_MOTOR_RR = 3  /* 右后轮：1 号电机 */
} chassis_motor_index_e;

typedef struct {
    float vx;
    float vy;
    float wz;
} chassis_control_command_t;

typedef struct {
    chassis_control_command_t command;
    uint8_t enabled;
} chassis_control_state_t;

/**
 * @brief 初始化底盘 CAN 总线与 4 个 M3508 电机（须在 bsp_can_start 之前调用）
 * @return OK 成功；其他为错误码
 */
err_t chassis_control_init(void);

/**
 * @brief 初始化底盘速度环 PID 与质心偏置参数
 */
void chassis_speed_pid_init(void);

/**
 * @brief 底盘模式与周期控制入口（供 chassis_task 固定周期调用）
 */
void Chassis_Mode(void);
/*云台跟随接口*/
void chassis_set_gimbal_yaw_norm(float yaw_norm);
void chassis_set_follow_mode(bool enable);
#endif /* CALCULATE_CHASSIS_CONTROL_DR16_H */