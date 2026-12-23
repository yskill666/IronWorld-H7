#include "bsp_uart.h"
#include <stdbool.h>
#include <string.h>

#ifndef BSP_UART_TX_BUF_SIZE
#define BSP_UART_TX_BUF_SIZE 256U
#endif

/* 1. 硬件句柄映射表 */
static UART_HandleTypeDef *const s_uart_handles[BSP_UART_COUNT] = {
    [BSP_UART5] = &huart5,
};

/* 2. 每路串口的控制块：循环 RX + 软件双缓冲 TX */
typedef struct {
    /* RX：硬件循环 DMA + 软件读指针 */
    uint8_t rx_buf[BSP_UART_RX_BUF_SIZE];
    size_t last_rx_pos;
    bsp_uart_rx_callback_t rx_cb;
    void *rx_ctx;
    volatile bool rx_restart_pending; /* 错误中断里重挂失败时置 true，由任务兜底拉起 */

    /* TX：双缓冲（1 块正在发 + 1 块可排队） */
    uint8_t tx_buf[2][BSP_UART_TX_BUF_SIZE];
    volatile uint8_t tx_active;      /* 当前 DMA 正在发的缓冲编号 (0 或 1) */
    volatile size_t tx_pending_len;  /* 另一块缓冲里排队待发的字节数 */
    volatile bool tx_busy;           /* DMA 是否正在发送 */
} bsp_uart_ctx_t;

static bsp_uart_ctx_t s_uarts[BSP_UART_COUNT];

/* ==================== 临界区与内部工具 ==================== */

/* 保存中断状态并关中断（兼容任务、中断和嵌套调用） */
static uint32_t uart_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void uart_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* 中断反查：通过 huart 指针找到对应的逻辑编号 */
static bsp_uart_id_t find_uart_id(const UART_HandleTypeDef *huart)
{
    if (huart == NULL) return BSP_UART_COUNT;

    for (uint8_t i = 0; i < BSP_UART_COUNT; i++) {
        if (s_uart_handles[i] == huart) {
            return (bsp_uart_id_t)i;
        }
    }
    return BSP_UART_COUNT;
}

/* 启动（或错误恢复时重挂）循环 DMA 接收 */
static err_t start_rx_circular_dma(bsp_uart_id_t id)
{
    UART_HandleTypeDef *huart = s_uart_handles[id];
    if (huart == NULL) return INIT_ERR;
    if (huart->hdmarx == NULL) return INIT_ERR;

    /* 先标记需要重挂；若本次失败，任务侧兜底函数会自动再试 */
    s_uarts[id].rx_restart_pending = true;

    /* 把 CubeMX 默认的 DMA_NORMAL 改成循环模式，这样 DMA 永不停机 */
    huart->hdmarx->Init.Mode = DMA_CIRCULAR;
    if (HAL_DMA_Init(huart->hdmarx) != HAL_OK) {
        return INIT_ERR;
    }

    s_uarts[id].last_rx_pos = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, s_uarts[id].rx_buf, BSP_UART_RX_BUF_SIZE) != HAL_OK) {
        return INIT_ERR;
    }

    s_uarts[id].rx_restart_pending = false;
    return OK;
}

/* ==================== 对外接口 ==================== */

err_t bsp_uart_init(void)
{
    memset(s_uarts, 0, sizeof(s_uarts));
    return OK;
}

err_t bsp_uart_subscribe_rx_callback(bsp_uart_id_t uart_id,
                                     bsp_uart_rx_callback_t callback,
                                     void *ctx)
{
    if (uart_id >= BSP_UART_COUNT) return OUT_OF_RANGE;
    if (callback == NULL) return PTR_NULL;
    if (s_uart_handles[uart_id] == NULL) return INIT_ERR;

    s_uarts[uart_id].rx_cb  = callback;
    s_uarts[uart_id].rx_ctx = ctx;

    return start_rx_circular_dma(uart_id);
}

/* 任务侧兜底恢复：中断里重挂失败时，由任务调用把停掉的 RX DMA 重新拉起 */
void bsp_uart_try_recover_rx(bsp_uart_id_t uart_id)
{
    if (uart_id >= BSP_UART_COUNT) return;
    if (!s_uarts[uart_id].rx_restart_pending) return;
    if (s_uarts[uart_id].rx_cb == NULL) return;

    (void)start_rx_circular_dma(uart_id);
}

err_t bsp_uart_send_dma(bsp_uart_id_t uart_id, const uint8_t *data, size_t len)
{
    if (uart_id >= BSP_UART_COUNT) return OUT_OF_RANGE;
    if (data == NULL) return PTR_NULL;
    if (len == 0U) return SIZE_ERR;
    if (len > BSP_UART_TX_BUF_SIZE) return SIZE_ERR;

    UART_HandleTypeDef *huart = s_uart_handles[uart_id];
    if (huart == NULL) return INIT_ERR;
    if (huart->hdmatx == NULL) return INIT_ERR;

    bsp_uart_ctx_t *u = &s_uarts[uart_id];
    err_t ret = OK;

    uint32_t primask = uart_lock();

    if (u->tx_pending_len != 0U) {
        /* 正在发一帧，且另一块缓冲也已经排满一帧了，返回 BUSY */
        ret = BUSY;
    } else if (u->tx_busy) {
        /* 正在发当前帧，把新帧拷进“另一块空闲缓冲”排队，等发完自动续发 */
        uint8_t next_buf = (uint8_t)(1U - u->tx_active);
        memcpy(u->tx_buf[next_buf], data, len);
        u->tx_pending_len = len;
    } else {
        /* 完全空闲：拷进当前缓冲并立刻启动 DMA 发送 */
        memcpy(u->tx_buf[u->tx_active], data, len);
        u->tx_busy = true;
        if (HAL_UART_Transmit_DMA(huart, u->tx_buf[u->tx_active], (uint16_t)len) != HAL_OK) {
            u->tx_busy = false;
            ret = FAILED;
        }
    }

    uart_unlock(primask);
    return ret;
}

/* ==================== HAL 库中断回调 ==================== */

/* RX 空闲/半满/满事件：按 DMA 计数器切出增量数据，绕回时分两段回调 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    (void)Size;
    bsp_uart_id_t id = find_uart_id(huart);
    if (id >= BSP_UART_COUNT) return;
    if (huart->hdmarx == NULL) return;

    bsp_uart_ctx_t *u = &s_uarts[id];
    size_t remaining = (size_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
    if (remaining > BSP_UART_RX_BUF_SIZE) return;

    size_t curr_pos = BSP_UART_RX_BUF_SIZE - remaining;
    size_t last_pos = u->last_rx_pos;

    if (curr_pos != last_pos) {
        if (u->rx_cb != NULL) {
            if (curr_pos > last_pos) {
                /* 没回绕：直接切 [last_pos, curr_pos) */
                u->rx_cb(&u->rx_buf[last_pos], curr_pos - last_pos, u->rx_ctx);
            } else {
                /* 绕回开头了：先切尾部，再切头部 */
                u->rx_cb(&u->rx_buf[last_pos], BSP_UART_RX_BUF_SIZE - last_pos, u->rx_ctx);
                if (curr_pos > 0U) {
                    u->rx_cb(&u->rx_buf[0], curr_pos, u->rx_ctx);
                }
            }
        }
        u->last_rx_pos = curr_pos;
    }
}

/* TX 发送完成：切到另一块缓冲，如果里面有排队数据就立刻续发 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    bsp_uart_id_t id = find_uart_id(huart);
    if (id >= BSP_UART_COUNT) return;

    bsp_uart_ctx_t *u = &s_uarts[id];
    uint32_t primask = uart_lock();

    u->tx_active = (uint8_t)(1U - u->tx_active);
    if (u->tx_pending_len > 0U) {
        size_t len = u->tx_pending_len;
        u->tx_pending_len = 0U;
        if (HAL_UART_Transmit_DMA(huart, u->tx_buf[u->tx_active], (uint16_t)len) != HAL_OK) {
            u->tx_busy = false;
        }
    } else {
        u->tx_busy = false;
    }

    uart_unlock(primask);
}

/* 错误回调：RX 断了就重挂循环接收，TX 异常停了就释放 busy 标志 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    bsp_uart_id_t id = find_uart_id(huart);
    if (id >= BSP_UART_COUNT) return;

    bsp_uart_ctx_t *u = &s_uarts[id];

    /* 恢复 RX */
    if (u->rx_cb != NULL) {
        bool dma_running = (huart->hdmarx != NULL) &&
                           ((((DMA_Stream_TypeDef *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != 0U);
        if (huart->RxState != HAL_UART_STATE_BUSY_RX || !dma_running) {
            (void)start_rx_circular_dma(id);
        }
    }

    /* 恢复 TX */
    if (u->tx_busy && huart->hdmatx != NULL) {
        if (((((DMA_Stream_TypeDef *)huart->hdmatx->Instance)->CR & DMA_SxCR_EN) == 0U) &&
            ((huart->Instance->CR1 & USART_CR1_TCIE) == 0U)) {
            u->tx_busy = false;
        }
    }
}
