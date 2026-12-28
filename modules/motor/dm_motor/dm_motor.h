/**
 * @file dm_motor.h
 * @brief 达妙电机（DM4310P 等）极简 CAN 驱动接口
 */
#ifndef MODULES_DM_MOTOR_H
#define MODULES_DM_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "comp_cmd.h"

/* 控制模式（数值即 CAN 标准帧 ID 偏移量） */
typedef enum
{
    DM_MOTOR_MODE_MIT     = 0x000U, /* MIT 阻抗控制：cmd_id + 0x000 */
    DM_MOTOR_MODE_POS_SPD = 0x100U, /* 位置-速度控制：cmd_id + 0x100 */
    DM_MOTOR_MODE_SPD     = 0x200U  /* 纯速度控制：cmd_id + 0x200 */
} dm_motor_mode_e;

/* 达妙电机配置（pmax/vmax/tmax 须与上位机内参数一致） */
typedef struct
{
    bsp_can_id_t    can_id;   /* 所属 CAN 总线，如 BSP_CAN1 */
    uint16_t        cmd_id;   /* 电机接收基础 ID（ESC_ID，如 0x01） */
    uint16_t        mst_id;   /* 电机反馈 ID（MST_ID，如 0x11） */
    dm_motor_mode_e mode;     /* 控制模式 */
    float           pmax;     /* 位置量程上限（rad，如 12.5f 或 3.141593f） */
    float           vmax;     /* 速度量程上限（rad/s，如 30.0f） */
    float           tmax;     /* 力矩量程上限（N·m，如 10.0f） */
    bool            reversed; /* true：逻辑方向取反 */
} dm_motor_cfg_t;

/* 中断侧保存的原始整数反馈 */
typedef struct
{
    uint8_t  id;
    uint8_t  state;     /* 0:失能 1:使能 8~E:故障码 */
    uint16_t p_int;
    uint16_t v_int;
    uint16_t t_int;
    uint8_t  temp_mos;
    uint8_t  temp_coil;
} dm_motor_raw_fb_t;

/* 任务侧读取的物理量反馈 */
typedef struct
{
    uint8_t  id;
    uint8_t  state;
    float    pos_rad;
    float    vel_rad_s;
    float    tor_nm;
    uint8_t  temp_mos;
    uint8_t  temp_coil;
    uint32_t last_fb_tick;
    bool     valid;
} dm_motor_fb_t;

/* 单个达妙电机对象 */
typedef struct
{
    dm_motor_cfg_t    cfg;
    dm_motor_raw_fb_t raw_fb;
    uint32_t          last_fb_tick;
    bool              fb_valid;
    bool              initialized;
} dm_motor_t;

err_t dm_motor_init(dm_motor_t *motor, const dm_motor_cfg_t *cfg);
err_t dm_motor_enable(const dm_motor_t *motor);
err_t dm_motor_disable(const dm_motor_t *motor);
err_t dm_motor_clear_err(const dm_motor_t *motor);
err_t dm_motor_save_zero(const dm_motor_t *motor);

err_t dm_motor_send_mit(const dm_motor_t *motor,
                        float pos_rad, float vel_rad_s,
                        float kp, float kd, float tor_nm);
err_t dm_motor_send_pos_spd(const dm_motor_t *motor,
                            float pos_rad, float vel_rad_s);

err_t dm_motor_get_feedback(const dm_motor_t *motor, dm_motor_fb_t *fb);
bool  dm_motor_is_online(const dm_motor_t *motor, uint32_t now_tick,
                         uint32_t timeout_ticks);

#endif /* MODULES_DM_MOTOR_H */
