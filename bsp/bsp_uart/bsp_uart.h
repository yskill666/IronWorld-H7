#ifndef __BSP_UART_H
#define __BSP_UART_H

#include "usart.h"
#include "comp_cmd.h"

#include <stdint.h>
#include <stddef.h>

#define BSP_UART_TX_BUF_SIZE 256U
#define BSP_UART_RX_BUF_SIZE  256U



typedef enum
{
    BSP_UART1 = 0,
    BSP_UART2,
    BSP_UART3,
    BSP_UART4,
    BSP_UART5,
    BSP_UART6,
    BSP_UART7,
    BSP_UART8,
    BSP_UART_COUNT
}bsp_uart_id_t;

/*
*@brief 串口收包回调函数类型
*@param data 指向本次的数据的首地址
*@param len 本次数据的字节数
*@param ctx 用户的上下文指针
*/
typedef void (*bsp_uart_rx_callback_t)(uint8_t *data, size_t len, void *ctx);


/**@brief 初始化串口(绑定hal句柄，清空状态)*/

err_t bsp_uart_init(void);

/*订阅某路串口的收包回调，并启动该串口的dma+空闲中断接收*/
err_t bsp_uart_subscribe_rx_callback(bsp_uart_id_t uart_id, bsp_uart_rx_callback_t callback, void *ctx);

/*非堵塞发送数据（DMA方式）*/
err_t bsp_uart_send_dma(bsp_uart_id_t uart_id, const uint8_t *data, size_t len);

void bsp_uart_try_recover_rx(bsp_uart_id_t uart_id);

#endif /* __BSP_UART_H */