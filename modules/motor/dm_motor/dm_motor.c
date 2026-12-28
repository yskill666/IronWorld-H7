/**
 * @file dm_motor.c
 * @brief 达妙电机 CAN 协议编解码与订阅实现
 */
#include "dm_motor.h"

#include <math.h>
#include <string.h>
#include "main.h"

#define DM_MIT_KP_MIN       (0.0f)
#define DM_MIT_KP_MAX       (500.0f)
#define DM_MIT_KD_MIN       (0.0f)
#define DM_MIT_KD_MAX       (5.0f)

#define DM_CMD_ENABLE       (0xFCU)
#define DM_CMD_DISABLE      (0xFDU)
#define DM_CMD_SAVE_ZERO    (0xFEU)
#define DM_CMD_CLEAR_ERR    (0xFBU)

/* ==================== 内部工具 ==================== */

static uint32_t dm_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void dm_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static uint16_t dm_float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    if (x < x_min)
    {
        x = x_min;
    }
    if (x > x_max)
    {
        x = x_max;
    }

    float span   = x_max - x_min;
    float max_i  = (float)((1U << bits) - 1U);
    return (uint16_t)(((x - x_min) * max_i) / span);
}

static float dm_uint_to_float(uint16_t x_int, float x_min, float x_max, uint8_t bits)
{
    float span  = x_max - x_min;
    float max_i = (float)((1U << bits) - 1U);
    return (((float)x_int * span) / max_i) + x_min;
}

static err_t dm_send_special(const dm_motor_t *motor, uint8_t cmd_byte)
{
    if (motor == NULL)
    {
        return PTR_NULL;
    }
    if (!motor->initialized)
    {
        return ARG_ERR;
    }

    bsp_can_frame_t frame;
    frame.id     = (uint32_t)motor->cfg.cmd_id + (uint32_t)motor->cfg.mode;
    frame.is_ext = false;
    frame.len    = BSP_CAN_DATA_SIZE;
    memset(frame.data, 0xFF, BSP_CAN_DATA_SIZE);
    frame.data[7] = cmd_byte;

    return bsp_can_send(motor->cfg.can_id, &frame);
}

/* ==================== CAN 中断接收回调 ==================== */

static void dm_motor_rx_cb(bsp_can_id_t can_id,
                           const bsp_can_frame_t *frame,
                           void *ctx)
{
    dm_motor_t *motor = (dm_motor_t *)ctx;
    if (motor == NULL)
    {
        return;
    }
    if (frame == NULL)
    {
        return;
    }
    if (!motor->initialized)
    {
        return;
    }
    if (motor->cfg.can_id != can_id)
    {
        return;
    }
    if (frame->is_ext)
    {
        return;
    }
    if (frame->len != BSP_CAN_DATA_SIZE)
    {
        return;
    }
    if (frame->id != motor->cfg.mst_id)
    {
        return;
    }

    const uint8_t *d = frame->data;
    motor->raw_fb.id        = (uint8_t)(d[0] & 0x0FU);
    motor->raw_fb.state     = (uint8_t)(d[0] >> 4);
    motor->raw_fb.p_int     = (uint16_t)(((uint16_t)d[1] << 8) | d[2]);
    motor->raw_fb.v_int     = (uint16_t)(((uint16_t)d[3] << 4) | (d[4] >> 4));
    motor->raw_fb.t_int     = (uint16_t)((((uint16_t)(d[4] & 0x0FU)) << 8) | d[5]);
    motor->raw_fb.temp_mos  = d[6];
    motor->raw_fb.temp_coil = d[7];

    motor->last_fb_tick = HAL_GetTick();
    motor->fb_valid     = true;
}

/* ==================== 公开接口 ==================== */

err_t dm_motor_init(dm_motor_t *motor, const dm_motor_cfg_t *cfg)
{
    if (motor == NULL)
    {
        return PTR_NULL;
    }
    if (cfg == NULL)
    {
        return PTR_NULL;
    }
    if ((unsigned)cfg->can_id >= BSP_CAN_COUNT)
    {
        return ARG_ERR;
    }
    if (cfg->pmax <= 0.0f)
    {
        return ARG_ERR;
    }
    if (cfg->vmax <= 0.0f)
    {
        return ARG_ERR;
    }
    if (cfg->tmax <= 0.0f)
    {
        return ARG_ERR;
    }

    memset(motor, 0, sizeof(*motor));
    motor->cfg = *cfg;

    err_t ret = bsp_can_subscribe(cfg->can_id, dm_motor_rx_cb, motor);
    if (ret != OK)
    {
        memset(motor, 0, sizeof(*motor));
        return ret;
    }

    motor->initialized = true;
    return OK;
}

err_t dm_motor_enable(const dm_motor_t *motor)
{
    return dm_send_special(motor, DM_CMD_ENABLE);
}

err_t dm_motor_disable(const dm_motor_t *motor)
{
    return dm_send_special(motor, DM_CMD_DISABLE);
}

err_t dm_motor_clear_err(const dm_motor_t *motor)
{
    return dm_send_special(motor, DM_CMD_CLEAR_ERR);
}

err_t dm_motor_save_zero(const dm_motor_t *motor)
{
    return dm_send_special(motor, DM_CMD_SAVE_ZERO);
}

err_t dm_motor_send_mit(const dm_motor_t *motor,
                        float pos_rad, float vel_rad_s,
                        float kp, float kd, float tor_nm)
{
    if (motor == NULL)
    {
        return PTR_NULL;
    }
    if (!motor->initialized)
    {
        return ARG_ERR;
    }

    if (motor->cfg.reversed)
    {
        pos_rad   = -pos_rad;
        vel_rad_s = -vel_rad_s;
        tor_nm    = -tor_nm;
    }

    uint16_t p_u = dm_float_to_uint(pos_rad,   -motor->cfg.pmax, motor->cfg.pmax, 16U);
    uint16_t v_u = dm_float_to_uint(vel_rad_s, -motor->cfg.vmax, motor->cfg.vmax, 12U);
    uint16_t k_p = dm_float_to_uint(kp,         DM_MIT_KP_MIN,   DM_MIT_KP_MAX,   12U);
    uint16_t k_d = dm_float_to_uint(kd,         DM_MIT_KD_MIN,   DM_MIT_KD_MAX,   12U);
    uint16_t t_u = dm_float_to_uint(tor_nm,    -motor->cfg.tmax, motor->cfg.tmax, 12U);

    bsp_can_frame_t frame;
    frame.id      = (uint32_t)motor->cfg.cmd_id + (uint32_t)DM_MOTOR_MODE_MIT;
    frame.is_ext  = false;
    frame.len     = BSP_CAN_DATA_SIZE;
    frame.data[0] = (uint8_t)(p_u >> 8);
    frame.data[1] = (uint8_t)(p_u & 0xFFU);
    frame.data[2] = (uint8_t)(v_u >> 4);
    frame.data[3] = (uint8_t)(((v_u & 0x0FU) << 4) | (k_p >> 8));
    frame.data[4] = (uint8_t)(k_p & 0xFFU);
    frame.data[5] = (uint8_t)(k_d >> 4);
    frame.data[6] = (uint8_t)(((k_d & 0x0FU) << 4) | (t_u >> 8));
    frame.data[7] = (uint8_t)(t_u & 0xFFU);

    return bsp_can_send(motor->cfg.can_id, &frame);
}

err_t dm_motor_send_pos_spd(const dm_motor_t *motor,
                            float pos_rad, float vel_rad_s)
{
    if (motor == NULL)
    {
        return PTR_NULL;
    }
    if (!motor->initialized)
    {
        return ARG_ERR;
    }

    if (motor->cfg.reversed)
    {
        pos_rad = -pos_rad;
    }
    float vel_abs = fabsf(vel_rad_s);

    bsp_can_frame_t frame;
    frame.id     = (uint32_t)motor->cfg.cmd_id + (uint32_t)DM_MOTOR_MODE_POS_SPD;
    frame.is_ext = false;
    frame.len    = BSP_CAN_DATA_SIZE;
    memcpy(&frame.data[0], &pos_rad, sizeof(float));
    memcpy(&frame.data[4], &vel_abs, sizeof(float));

    return bsp_can_send(motor->cfg.can_id, &frame);
}

err_t dm_motor_get_feedback(const dm_motor_t *motor, dm_motor_fb_t *fb)
{
    if (motor == NULL)
    {
        return PTR_NULL;
    }
    if (fb == NULL)
    {
        return PTR_NULL;
    }
    if (!motor->initialized)
    {
        return ARG_ERR;
    }

    uint32_t primask = dm_lock();
    dm_motor_raw_fb_t raw = motor->raw_fb;
    uint32_t tick         = motor->last_fb_tick;
    bool valid            = motor->fb_valid;
    dm_unlock(primask);

    float pos = dm_uint_to_float(raw.p_int, -motor->cfg.pmax, motor->cfg.pmax, 16U);
    float vel = dm_uint_to_float(raw.v_int, -motor->cfg.vmax, motor->cfg.vmax, 12U);
    float tor = dm_uint_to_float(raw.t_int, -motor->cfg.tmax, motor->cfg.tmax, 12U);

    if (motor->cfg.reversed)
    {
        pos = -pos;
        vel = -vel;
        tor = -tor;
    }

    fb->id           = raw.id;
    fb->state        = raw.state;
    fb->pos_rad      = pos;
    fb->vel_rad_s    = vel;
    fb->tor_nm       = tor;
    fb->temp_mos     = raw.temp_mos;
    fb->temp_coil    = raw.temp_coil;
    fb->last_fb_tick = tick;
    fb->valid        = valid;
    return OK;
}

bool dm_motor_is_online(const dm_motor_t *motor, uint32_t now_tick,
                        uint32_t timeout_ticks)
{
    if (motor == NULL)
    {
        return false;
    }
    if (!motor->initialized)
    {
        return false;
    }

    uint32_t primask = dm_lock();
    bool valid    = motor->fb_valid;
    uint32_t tick = motor->last_fb_tick;
    dm_unlock(primask);

    if (!valid)
    {
        return false;
    }
    return ((uint32_t)(now_tick - tick) <= timeout_ticks);
}
