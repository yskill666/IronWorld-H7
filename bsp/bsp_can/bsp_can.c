#include "bsp_can.h"

#include <string.h>
#include "fdcan.h"

/* ==================== 1. 临界区与内部私有变量 ==================== */

static uint32_t can_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void can_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* 对照表：逻辑编号找对应的 FDCAN 句柄 */
static FDCAN_HandleTypeDef *const s_can_handles[BSP_CAN_COUNT] = {
#ifdef FDCAN1
    [BSP_CAN1] = &hfdcan1,
#endif
#ifdef FDCAN2
    [BSP_CAN2] = &hfdcan2,
#endif
#ifdef FDCAN3
    [BSP_CAN3] = &hfdcan3,
#endif
};

/* 接收 FIFO 分配：FDCAN1 用 FIFO1，FDCAN2/FDCAN3 用 FIFO0 */
static const uint32_t s_can_rx_fifo[BSP_CAN_COUNT] = {
#ifdef FDCAN1
    [BSP_CAN1] = FDCAN_RX_FIFO1,
#endif
#ifdef FDCAN2
    [BSP_CAN2] = FDCAN_RX_FIFO0,
#endif
#ifdef FDCAN3
    [BSP_CAN3] = FDCAN_RX_FIFO0,
#endif
};

/* 订阅登记表 */
typedef struct {
    bsp_can_rx_cb_t cb;
    void *ctx;
} can_sub_t;

static can_sub_t s_subs[BSP_CAN_COUNT][BSP_CAN_RX_SUB_MAX];
static uint8_t   s_sub_count[BSP_CAN_COUNT] = {0};

static bool           s_initialized = false;
static bool           s_started     = false;
static volatile err_t s_last_error  = OK;

/* ==================== 2. 滤波与启动辅助函数 ==================== */

/* 配置滤波器：标准帧 0x000~0x7FF 全通，FDCAN1 进 FIFO1，FDCAN2/3 进 FIFO0 */
static err_t config_can_filter(bsp_can_id_t id)
{
    FDCAN_HandleTypeDef *hcan = s_can_handles[id];
    FDCAN_FilterTypeDef filter = {0};

    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_RANGE;
    filter.FilterConfig = (s_can_rx_fifo[id] == FDCAN_RX_FIFO1)
                              ? FDCAN_FILTER_TO_RXFIFO1
                              : FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000U;
    filter.FilterID2    = 0x7FFU;

    if (HAL_FDCAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return INIT_ERR;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(hcan,
                                     FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        return INIT_ERR;
    }
    return OK;
}

/* 启动单路 FDCAN：开机 -> 开对应 FIFO 的新消息中断 */
static err_t start_one_can(bsp_can_id_t id)
{
    FDCAN_HandleTypeDef *hcan = s_can_handles[id];
    uint32_t rx_it = (s_can_rx_fifo[id] == FDCAN_RX_FIFO1)
                         ? FDCAN_IT_RX_FIFO1_NEW_MESSAGE
                         : FDCAN_IT_RX_FIFO0_NEW_MESSAGE;

    if (HAL_FDCAN_Start(hcan) != HAL_OK)
    {
        return INIT_ERR;
    }
    if (HAL_FDCAN_ActivateNotification(hcan, rx_it, 0U) != HAL_OK)
    {
        return INIT_ERR;
    }
    return OK;
}

/* ==================== 3. 内部反查函数 ==================== */

static bsp_can_id_t find_can_id(const FDCAN_HandleTypeDef *hcan)
{
    for (uint8_t i = 0; i < BSP_CAN_COUNT; i++)
    {
        if (s_can_handles[i] == hcan)
        {
            return (bsp_can_id_t)i;
        }
    }
    return BSP_CAN_COUNT;
}

/* ==================== 4. 公开函数 ==================== */

/* 只绑定句柄并配标准 ID 滤波器与清空状态，不启动总线 */
err_t bsp_can_init(void)
{
    if (s_initialized)
    {
        return OK;
    }

    memset(s_subs, 0, sizeof(s_subs));
    memset(s_sub_count, 0, sizeof(s_sub_count));

    for (uint8_t i = 0; i < BSP_CAN_COUNT; i++)
    {
        err_t err = config_can_filter((bsp_can_id_t)i);
        if (err != OK)
        {
            s_last_error = err;
            return err;
        }
    }

    s_started     = false;
    s_initialized = true;
    s_last_error  = OK;
    return OK;
}

/* 所有设备完成 subscribe 后统一启动，并锁定订阅表 */
err_t bsp_can_start(void)
{
    if (!s_initialized)
    {
        s_last_error = INIT_ERR;
        return INIT_ERR;
    }
    if (s_started)
    {
        return OK;
    }

    for (uint8_t i = 0; i < BSP_CAN_COUNT; i++)
    {
        err_t err = start_one_can((bsp_can_id_t)i);
        if (err != OK)
        {
            s_last_error = err;
            return err;
        }
    }

    s_started    = true;
    s_last_error = OK;
    return OK;
}

err_t bsp_can_subscribe(bsp_can_id_t id, bsp_can_rx_cb_t cb, void *ctx)
{
    if ((unsigned)id >= BSP_CAN_COUNT)
    {
        s_last_error = ARG_ERR;
        return ARG_ERR;
    }
    if (cb == NULL)
    {
        s_last_error = PTR_NULL;
        return PTR_NULL;
    }

    uint32_t primask = can_lock();

    /* 防重复注册 */
    for (uint8_t i = 0; i < s_sub_count[id]; i++)
    {
        if (s_subs[id][i].cb == cb)
        {
            if (s_subs[id][i].ctx == ctx)
            {
                s_last_error = OK;
                can_unlock(primask);
                return OK;
            }
        }
    }

    /* 总线启动后禁止再新增订阅者 */
    if (s_started)
    {
        s_last_error = STATE_ERR;
        can_unlock(primask);
        return STATE_ERR;
    }

    if (s_sub_count[id] >= BSP_CAN_RX_SUB_MAX)
    {
        s_last_error = FULL;
        can_unlock(primask);
        return FULL;
    }

    s_subs[id][s_sub_count[id]].cb  = cb;
    s_subs[id][s_sub_count[id]].ctx = ctx;
    s_sub_count[id]++;

    s_last_error = OK;
    can_unlock(primask);
    return OK;
}

err_t bsp_can_send(bsp_can_id_t can_id, const bsp_can_frame_t *frame)
{
    if ((unsigned)can_id >= BSP_CAN_COUNT)
    {
        s_last_error = ARG_ERR;
        return ARG_ERR;
    }
    if (frame == NULL)
    {
        s_last_error = PTR_NULL;
        return PTR_NULL;
    }
    if (frame->is_ext)
    {
        s_last_error = NOT_SUPPORT;
        return NOT_SUPPORT;
    }
    if (frame->id > 0x7FFU)
    {
        s_last_error = ARG_ERR;
        return ARG_ERR;
    }
    if (frame->len > BSP_CAN_DATA_SIZE)
    {
        s_last_error = ARG_ERR;
        return ARG_ERR;
    }
    if (!s_started)
    {
        s_last_error = INIT_ERR;
        return INIT_ERR;
    }

    FDCAN_TxHeaderTypeDef tx_hdr = {0};
    tx_hdr.Identifier          = frame->id;
    tx_hdr.IdType              = FDCAN_STANDARD_ID;
    tx_hdr.TxFrameType         = FDCAN_DATA_FRAME;
    tx_hdr.DataLength          = (uint32_t)frame->len;
    tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_hdr.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_hdr.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_hdr.MessageMarker       = 0U;

    FDCAN_HandleTypeDef *hcan = s_can_handles[can_id];
    err_t ret = OK;

    uint32_t primask = can_lock();
    if (HAL_FDCAN_GetTxFifoFreeLevel(hcan) == 0U)
    {
        ret = BUSY;
    }
    else
    {
        if (HAL_FDCAN_AddMessageToTxFifoQ(hcan, &tx_hdr, frame->data) != HAL_OK)
        {
            ret = BUSY;
        }
    }
    s_last_error = ret;
    can_unlock(primask);

    return ret;
}

err_t bsp_can_get_last_error(void)
{
    return s_last_error;
}

/* ==================== 5. HAL 接收中断回调 ==================== */

static void handle_can_rx_fifo(FDCAN_HandleTypeDef *hcan, uint32_t fifo)
{
    bsp_can_id_t can_id = find_can_id(hcan);
    if (can_id >= BSP_CAN_COUNT)
    {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(hcan, fifo) > 0U)
    {
        FDCAN_RxHeaderTypeDef rx_hdr = {0};
        bsp_can_frame_t frame = {0};
        /* HAL 按 DLC 最多拷贝 64 字节，先在临时缓冲接收再筛掉非 Classic 帧 */
        uint8_t rx_data[64] = {0};

        if (HAL_FDCAN_GetRxMessage(hcan, fifo, &rx_hdr, rx_data) != HAL_OK)
        {
            break;
        }

        /* 仅分发 Classic CAN 数据帧；远程帧与 FD 帧读出后直接丢弃 */
        if (rx_hdr.FDFormat != FDCAN_CLASSIC_CAN)
        {
            continue;
        }
        if (rx_hdr.RxFrameType != FDCAN_DATA_FRAME)
        {
            continue;
        }
        if (rx_hdr.DataLength > BSP_CAN_DATA_SIZE)
        {
            continue;
        }

        frame.is_ext = (rx_hdr.IdType == FDCAN_EXTENDED_ID);
        frame.id     = rx_hdr.Identifier;
        frame.len    = (uint8_t)rx_hdr.DataLength;
        memcpy(frame.data, rx_data, frame.len);

        for (uint8_t i = 0; i < s_sub_count[can_id]; i++)
        {
            if (s_subs[can_id][i].cb != NULL)
            {
                s_subs[can_id][i].cb(can_id, &frame, s_subs[can_id][i].ctx);
            }
        }
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hcan, uint32_t RxFifo0ITs)
{
    (void)RxFifo0ITs;
    handle_can_rx_fifo(hcan, FDCAN_RX_FIFO0);
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hcan, uint32_t RxFifo1ITs)
{
    (void)RxFifo1ITs;
    handle_can_rx_fifo(hcan, FDCAN_RX_FIFO1);
}
