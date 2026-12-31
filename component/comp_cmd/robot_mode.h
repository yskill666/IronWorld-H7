#ifndef COMP_CMD_ROBOT_MODE_H
#define COMP_CMD_ROBOT_MODE_H

#include <stdbool.h>
#include <stdint.h>
#include "dr16.h"

typedef enum
{
    ROBOT_MODE_ESTOP = 0,       /* 左上：全局急停 */
    ROBOT_MODE_VTX_ADJUST,      /* 左中+右上：图传调整，底盘 rx 直控、Yaw 锁中 */
    ROBOT_MODE_DRIVE,           /* 左中+右中：普通行驶，底盘 rx 直控、Yaw 锁中 */
    ROBOT_MODE_CHASSIS_DIRECT,  /* 左中+右下：纯底盘直控，Yaw 锁中、可调 Pitch */
    ROBOT_MODE_AIM_FIRE,        /* 左下+右上：开火，底盘 rx 直控、Yaw 锁中 */
    ROBOT_MODE_RUN_FIRE,        /* 左下+右中：跑打开火，底盘 rx 直控、Yaw 锁中 */
    ROBOT_MODE_GANTRY,          /* 左下+右下：龙门架对接，底盘完全停机、Yaw 锁中、不调 Pitch */
    ROBOT_MODE_COUNT
} robot_mode_e;

typedef enum
{
    ROBOT_CHASSIS_WZ_ZERO = 0,  /* wz = 0（定点瞄准仅平移） */
    ROBOT_CHASSIS_WZ_DIRECT_RX, /* wz = rc->ch_rx（纯底盘直控） */
    ROBOT_CHASSIS_WZ_FOLLOW     /* wz = 大死区平滑跟随云台 */
} robot_chassis_wz_e;

typedef enum
{
    ROBOT_GIMBAL_DISABLE = 0,   /* 失能 */
    ROBOT_GIMBAL_LOCK_CENTER,   /* 锁中位 0° */
    ROBOT_GIMBAL_FOLLOW_DIRECT, /* ch_rx 直映 ±90°，松手回中 */
    ROBOT_GIMBAL_INDEP_INTEG    /* ch_rx 积分保持 ±90° */
} robot_gimbal_mode_e;

typedef struct
{
    bool                enable_all;   /* 非急停且遥控在线 */
    bool                chassis_en;   /* 底盘使能 */
    robot_chassis_wz_e  chassis_wz;   /* 底盘旋转来源 */
    robot_gimbal_mode_e gimbal_mode;  /* 云台 Yaw 目标模式 */
    bool                pitch_active; /* true: ch_ry 控 Pitch；false: 保持 */
    bool                shoot_en;     /* true: 摩擦轮+拨弹使能（wheel 归拨弹） */
    bool                vtx_lift_en;  /* true: wheel 控图传 2×2006 升降 */
    bool                vtx_servo_en; /* true: ch_ry 控图传舵机俯仰 */
    bool                gantry_en;    /* true: lx/ly 控从板龙门架 */
} robot_perm_t;

void                robot_mode_update(const dr16_cmd_t *rc);
robot_mode_e        robot_mode_get(void);
const robot_perm_t *robot_mode_get_perm(void);

#endif /* COMP_CMD_ROBOT_MODE_H */
