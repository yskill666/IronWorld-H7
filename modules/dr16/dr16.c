#include "dr16.h"

#include <math.h>
#include <string.h>

#include "main.h"

#ifndef DR16_STICK_DEADBAND
#define DR16_STICK_DEADBAND (0.03f)
#endif

/* ISR -> dr16_task 原始帧交接缓冲 */
static uint8_t       s_rx_buf[DR16_FRAME_SIZE];
static volatile bool s_frame_ready = false;

static uint32_t dr16_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void dr16_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* ==================== 原始帧校验与解析 ==================== */

static bool ch_invalid(uint16_t ch)
{
    if (ch < DR16_CH_VALUE_MIN)
    {
        return true;
    }
    if (ch > DR16_CH_VALUE_MAX)
    {
        return true;
    }
    return false;
}

static bool DR16_DataCorrupted(const dr16_raw_t *raw)
{
    if (raw == NULL)
    {
        return true;
    }
    if (ch_invalid(raw->ch_r_x))
    {
        return true;
    }
    if (ch_invalid(raw->ch_r_y))
    {
        return true;
    }
    if (ch_invalid(raw->ch_l_x))
    {
        return true;
    }
    if (ch_invalid(raw->ch_l_y))
    {
        return true;
    }
    if (raw->sw_l == DR16_SW_ERR)
    {
        return true;
    }
    if (raw->sw_r == DR16_SW_ERR)
    {
        return true;
    }
    return false;
}

static float norm_ch(uint16_t raw_ch)
{
    float v = 2.0f * ((float)raw_ch - (float)DR16_CH_VALUE_MID) /
              (float)(DR16_CH_VALUE_MAX - DR16_CH_VALUE_MIN);
    if (fabsf(v) < DR16_STICK_DEADBAND)
    {
        return 0.0f;
    }
    return v;
}

static err_t DR16_ParseRc(const dr16_raw_t *raw, dr16_cmd_t *cmd)
{
    if (raw == NULL)
    {
        return PTR_NULL;
    }
    if (cmd == NULL)
    {
        return PTR_NULL;
    }
    if (DR16_DataCorrupted(raw))
    {
        return FAILED;
    }

    memset(cmd, 0, sizeof(*cmd));
    cmd->ch_rx   = norm_ch(raw->ch_r_x);
    cmd->ch_ry   = norm_ch(raw->ch_r_y);
    cmd->ch_lx   = norm_ch(raw->ch_l_x);
    cmd->ch_ly   = norm_ch(raw->ch_l_y);
    cmd->wheel   = norm_ch(raw->res);
    cmd->sw_l    = (dr16_sw_e)raw->sw_l;
    cmd->sw_r    = (dr16_sw_e)raw->sw_r;
    cmd->mouse_x = raw->x;
    cmd->mouse_y = raw->y;
    cmd->mouse_z = raw->z;
    cmd->press_l = raw->press_l;
    cmd->press_r = raw->press_r;
    cmd->key     = raw->key;

    return OK;
}

static void dr16_set_offline(DR16_t *self)
{
    uint32_t primask = dr16_lock();
    self->online = false;
    memset(&self->cmd, 0, sizeof(self->cmd));
    dr16_unlock(primask);

    if (self->uart_id < BSP_UART_COUNT)
    {
        bsp_uart_try_recover_rx(self->uart_id);
    }
}

/* ==================== ISR 接收入口 ==================== */

static void DR16_RxCallback(uint8_t *data, size_t size, void *ctx)
{
    DR16_t *self = (DR16_t *)ctx;

    if (self == NULL)
    {
        return;
    }
    if (data == NULL)
    {
        return;
    }
    if (size != DR16_FRAME_SIZE)
    {
        return;
    }

    uint32_t primask = dr16_lock();
    memcpy(s_rx_buf, data, DR16_FRAME_SIZE);
    s_frame_ready = true;
    dr16_unlock(primask);

    if (self->thread_alert != NULL)
    {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(self->thread_alert, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* ==================== 对外接口 ==================== */

err_t DR16_Init(DR16_t *self, bsp_uart_id_t uart_id)
{
    if (self == NULL)
    {
        return PTR_NULL;
    }
    if (uart_id >= BSP_UART_COUNT)
    {
        return OUT_OF_RANGE;
    }

    memset(self, 0, sizeof(*self));
    self->uart_id    = uart_id;
    self->online     = false;
    self->init_error = OK;
    return OK;
}

err_t DR16_Start(DR16_t *self)
{
    if (self == NULL)
    {
        return PTR_NULL;
    }
    if (self->init_error != OK)
    {
        return self->init_error;
    }

    self->init_error = bsp_uart_subscribe_rx_callback(self->uart_id,
                                                      DR16_RxCallback,
                                                      self);
    return self->init_error;
}

void DR16_Update(DR16_t *self, uint32_t timeout_ms)
{
    if (self == NULL)
    {
        return;
    }

    uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms));
    uint32_t now      = HAL_GetTick();

    if (notified == 0U)
    {
        dr16_set_offline(self);
        return;
    }

    uint8_t frame[DR16_FRAME_SIZE];
    bool has_frame = false;

    uint32_t primask = dr16_lock();
    if (s_frame_ready)
    {
        memcpy(frame, s_rx_buf, DR16_FRAME_SIZE);
        s_frame_ready = false;
        has_frame     = true;
    }
    dr16_unlock(primask);

    if (!has_frame)
    {
        return;
    }

    /* 保留原始帧快照到对象里，Live Watch 随时能查原始 364..1684 */
    memcpy(&self->raw_data, frame, DR16_FRAME_SIZE);

    dr16_cmd_t parsed;
    if (DR16_ParseRc(&self->raw_data, &parsed) == OK)
    {
        primask = dr16_lock();
        self->cmd          = parsed;
        self->last_rx_tick = now;
        self->online       = true;
        dr16_unlock(primask);
        return;
    }

    /* 收到损坏/干扰帧：若距上次合法帧已超时则判离线并拉起串口重连 */
    if (!self->online)
    {
        dr16_set_offline(self);
        return;
    }
    if ((uint32_t)(now - self->last_rx_tick) > timeout_ms)
    {
        dr16_set_offline(self);
    }
}

bool DR16_GetCmd(const DR16_t *self, dr16_cmd_t *out_cmd)
{
    if (self == NULL)
    {
        return false;
    }
    if (out_cmd == NULL)
    {
        return false;
    }

    uint32_t primask = dr16_lock();
    bool online = self->online;
    *out_cmd    = self->cmd;
    dr16_unlock(primask);

    return online;
}