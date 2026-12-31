#include "robot_mode.h"

#include <stddef.h>

static volatile robot_mode_e s_robot_mode = ROBOT_MODE_ESTOP;

static const robot_perm_t s_mode_table[ROBOT_MODE_COUNT] =
{
    [ROBOT_MODE_ESTOP] =
    {
        .enable_all   = false,
        .chassis_en   = false,
        .chassis_wz   = ROBOT_CHASSIS_WZ_ZERO,
        .gimbal_mode  = ROBOT_GIMBAL_DISABLE,
        .pitch_active = false,
        .shoot_en     = false,
        .vtx_lift_en  = false,
        .vtx_servo_en = false,
        .gantry_en    = false,
    },
    [ROBOT_MODE_VTX_ADJUST] =
    {
        .enable_all   = true,
        .chassis_en   = true,
        .chassis_wz   = ROBOT_CHASSIS_WZ_DIRECT_RX,
        .gimbal_mode  = ROBOT_GIMBAL_LOCK_CENTER,
        .pitch_active = false,
        .shoot_en     = false,
        .vtx_lift_en  = true,
        .vtx_servo_en = true,
        .gantry_en    = false,
    },
    [ROBOT_MODE_DRIVE] =
    {
        .enable_all   = true,
        .chassis_en   = true,
        .chassis_wz   = ROBOT_CHASSIS_WZ_DIRECT_RX,
        .gimbal_mode  = ROBOT_GIMBAL_LOCK_CENTER,
        .pitch_active = true,
        .shoot_en     = false,
        .vtx_lift_en  = true,
        .vtx_servo_en = false,
        .gantry_en    = false,
    },
    [ROBOT_MODE_CHASSIS_DIRECT] =
    {
        .enable_all   = true,
        .chassis_en   = true,
        .chassis_wz   = ROBOT_CHASSIS_WZ_DIRECT_RX,
        .gimbal_mode  = ROBOT_GIMBAL_LOCK_CENTER,
        .pitch_active = true,
        .shoot_en     = false,
        .vtx_lift_en  = true,
        .vtx_servo_en = false,
        .gantry_en    = false,
    },
    [ROBOT_MODE_AIM_FIRE] =
    {
        .enable_all   = true,
        .chassis_en   = true,
        .chassis_wz   = ROBOT_CHASSIS_WZ_DIRECT_RX,
        .gimbal_mode  = ROBOT_GIMBAL_LOCK_CENTER,
        .pitch_active = true,
        .shoot_en     = true,
        .vtx_lift_en  = false,
        .vtx_servo_en = false,
        .gantry_en    = false,
    },
    [ROBOT_MODE_RUN_FIRE] =
    {
        .enable_all   = true,
        .chassis_en   = true,
        .chassis_wz   = ROBOT_CHASSIS_WZ_DIRECT_RX,
        .gimbal_mode  = ROBOT_GIMBAL_LOCK_CENTER,
        .pitch_active = true,
        .shoot_en     = true,
        .vtx_lift_en  = false,
        .vtx_servo_en = false,
        .gantry_en    = false,
    },
    [ROBOT_MODE_GANTRY] =
    {
        .enable_all   = true,
        .chassis_en   = false,
        .chassis_wz   = ROBOT_CHASSIS_WZ_ZERO,
        .gimbal_mode  = ROBOT_GIMBAL_LOCK_CENTER,
        .pitch_active = false,
        .shoot_en     = false,
        .vtx_lift_en  = true,
        .vtx_servo_en = false,
        .gantry_en    = true,
    },
};

static robot_mode_e robot_mode_decode(const dr16_cmd_t *rc)
{
    if (rc->sw_l == DR16_SW_MID)
    {
        if (rc->sw_r == DR16_SW_UP)
        {
            return ROBOT_MODE_VTX_ADJUST;
        }
        if (rc->sw_r == DR16_SW_MID)
        {
            return ROBOT_MODE_DRIVE;
        }
        if (rc->sw_r == DR16_SW_DOWN)
        {
            return ROBOT_MODE_CHASSIS_DIRECT;
        }
        return ROBOT_MODE_ESTOP;
    }

    if (rc->sw_l == DR16_SW_DOWN)
    {
        if (rc->sw_r == DR16_SW_UP)
        {
            return ROBOT_MODE_AIM_FIRE;
        }
        if (rc->sw_r == DR16_SW_MID)
        {
            return ROBOT_MODE_RUN_FIRE;
        }
        if (rc->sw_r == DR16_SW_DOWN)
        {
            return ROBOT_MODE_GANTRY;
        }
        return ROBOT_MODE_ESTOP;
    }

    return ROBOT_MODE_ESTOP;
}

void robot_mode_update(const dr16_cmd_t *rc)
{
    if (rc == NULL)
    {
        s_robot_mode = ROBOT_MODE_ESTOP;
        return;
    }
    s_robot_mode = robot_mode_decode(rc);
}

robot_mode_e robot_mode_get(void)
{
    return s_robot_mode;
}

const robot_perm_t *robot_mode_get_perm(void)
{
    robot_mode_e m = s_robot_mode;
    if ((unsigned)m >= (unsigned)ROBOT_MODE_COUNT)
    {
        return &s_mode_table[ROBOT_MODE_ESTOP];
    }
    return &s_mode_table[m];
}
