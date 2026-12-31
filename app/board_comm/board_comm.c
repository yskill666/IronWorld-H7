/**
 * @file board_comm.c
 * @brief 主板侧 FDCAN3 主从通信实现
 */
#include "board_comm.h"

#include <string.h>
#include "bsp_can.h"
#include "dr16.h"
#include "dr16_task.h"
#include "main.h"
#include "robot_mode.h"

typedef struct
{
    board_fb_t rx_fb;
    uint32_t   last_rx_tick;
    uint32_t   last_tx_tick;
    uint8_t    tx_seq;
    bool       rx_valid;
    bool       inited;
} board_comm_ctx_t;

static board_comm_ctx_t s_bc;
board_comm_dbg_t g_board_dbg;

static uint32_t bc_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void bc_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static int16_t bc_scale_stick(float val)
{
    float scaled = val * (float)BOARD_GANTRY_CMD_LIMIT;
    if (scaled > (float)BOARD_GANTRY_CMD_LIMIT)
    {
        return (int16_t)BOARD_GANTRY_CMD_LIMIT;
    }
    if (scaled < (float)(-BOARD_GANTRY_CMD_LIMIT))
    {
        return (int16_t)(-BOARD_GANTRY_CMD_LIMIT);
    }
    return (int16_t)scaled;
}

static void bc_rx_cb(bsp_can_id_t can_id, const bsp_can_frame_t *frame, void *ctx)
{
    (void)ctx;

    if (can_id != BSP_CAN3)
    {
        return;
    }
    if (frame == NULL)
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
    if (frame->id != BOARD_CAN_ID_FB)
    {
        return;
    }

    board_fb_t fb;
    board_unpack_fb(frame->data, &fb);
    s_bc.rx_fb        = fb;
    s_bc.last_rx_tick = HAL_GetTick();
    s_bc.rx_valid     = true;
}

err_t board_comm_init(void)
{
    memset(&s_bc, 0, sizeof(s_bc));
    memset(&g_board_dbg, 0, sizeof(g_board_dbg));

#ifndef FDCAN3
    return NOT_SUPPORT;
#else
    err_t ret = bsp_can_subscribe(BSP_CAN3, bc_rx_cb, NULL);
    if (ret != OK)
    {
        return ret;
    }

    s_bc.inited = true;
    return OK;
#endif
}

bool board_comm_is_online(uint32_t now_tick)
{
    uint32_t primask = bc_lock();
    bool valid       = s_bc.rx_valid;
    uint32_t tick    = s_bc.last_rx_tick;
    bc_unlock(primask);

    if (!valid)
    {
        return false;
    }
    return ((uint32_t)(now_tick - tick) <= BOARD_COMM_TIMEOUT_MS);
}

bool board_comm_get_fb(board_fb_t *out_fb)
{
    if (out_fb == NULL)
    {
        return false;
    }

    uint32_t primask = bc_lock();
    bool valid       = s_bc.rx_valid;
    board_fb_t fb    = s_bc.rx_fb;
    bc_unlock(primask);

    if (!valid)
    {
        return false;
    }
    *out_fb = fb;
    return true;
}

bool board_comm_friction_ready(uint32_t now_tick)
{
    if (!board_comm_is_online(now_tick))
    {
        return false;
    }

    board_fb_t fb;
    if (!board_comm_get_fb(&fb))
    {
        return false;
    }
    return ((fb.status & BOARD_STAT_FRICTION_READY) != 0U);
}

void board_comm_step(void)
{
    if (!s_bc.inited)
    {
        return;
    }

    uint32_t now_tick  = HAL_GetTick();
    bool online        = board_comm_is_online(now_tick);
    g_board_dbg.online = online ? 1U : 0U;

    board_fb_t fb;
    if (board_comm_get_fb(&fb))
    {
        g_board_dbg.rx_status = fb.status;
        g_board_dbg.rx_seq    = fb.seq;
        g_board_dbg.rx_rpm_l  = fb.friction_rpm_l;
        g_board_dbg.rx_rpm_r  = fb.friction_rpm_r;
    }

    if ((uint32_t)(now_tick - s_bc.last_tx_tick) < BOARD_CMD_PERIOD_MS)
    {
        return;
    }
    s_bc.last_tx_tick = now_tick;

    const robot_perm_t *perm = robot_mode_get_perm();
    board_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));

    if (perm->enable_all)
    {
        cmd.flags |= BOARD_FLAG_ENABLE_ALL;
    }
    if (perm->shoot_en)
    {
        cmd.flags |= BOARD_FLAG_FRICTION_EN;
    }
    if (perm->gantry_en)
    {
        cmd.flags |= BOARD_FLAG_GANTRY_EN;
        dr16_cmd_t rc;
        if (DR16_GetCmd(&g_dr16, &rc))
        {
            /* 龙门架：gantry_x 对应 X 轴 ID1/2 ← 左摇杆上下 ch_ly；gantry_z 对应 Z 轴 ID3/4 ← 右摇杆上下 ch_ry */
            cmd.gantry_x = bc_scale_stick(rc.ch_ly);
            cmd.gantry_z = bc_scale_stick(rc.ch_ry);
        }
    }

    s_bc.tx_seq++;
    cmd.seq = s_bc.tx_seq;

    g_board_dbg.tx_flags    = cmd.flags;
    g_board_dbg.tx_seq      = cmd.seq;
    g_board_dbg.tx_gantry_x = cmd.gantry_x;
    g_board_dbg.tx_gantry_z = cmd.gantry_z;

    bsp_can_frame_t frame;
    frame.id     = BOARD_CAN_ID_CMD;
    frame.is_ext = false;
    frame.len    = BSP_CAN_DATA_SIZE;
    board_pack_cmd(&cmd, frame.data);

    (void)bsp_can_send(BSP_CAN3, &frame);
}
