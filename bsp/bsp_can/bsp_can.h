#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"
#include "fdcan.h"

#ifdef __cplusplus
extern "C" 
{
#endif

#define BSP_CAN_DATA_SIZE   8U  /* 经典 CAN 单帧最多 8 字节 */
#define BSP_CAN_RX_SUB_MAX  8U  /* 每路 CAN 最多挂 8 个接收订阅者 */

/* 1. 逻辑 CAN 编号 */
typedef enum 
{
#ifdef FDCAN1
    BSP_CAN1 = 0,
#endif
#ifdef FDCAN2
    BSP_CAN2 = 1,
#endif
#ifdef FDCAN3
    BSP_CAN3 = 2,
#endif
    BSP_CAN_COUNT
} bsp_can_id_t;

/* 2. 一帧 CAN 数据（收和发都用这个结构体） */
typedef struct 
{
    uint32_t id;                      /* 帧 ID，比如 0x200、0x201 */
    bool     is_ext;                  /* false=标准帧(11位), true=扩展帧(29位) */
    uint8_t  len;                     /* 有效字节数 0~8 */
    uint8_t  data[BSP_CAN_DATA_SIZE]; /* 8 字节数据 */
} bsp_can_frame_t;

/* 3. 接收回调函数类型：中断里收到帧后，会自动调这个函数通知上层 */
typedef void (*bsp_can_rx_cb_t)(bsp_can_id_t can_id,
                                const bsp_can_frame_t *frame,
                                void *ctx);

/* 4. 公开函数 */
err_t bsp_can_init(void);
err_t bsp_can_subscribe(bsp_can_id_t can_id, bsp_can_rx_cb_t cb, void *ctx);
err_t bsp_can_send(bsp_can_id_t can_id, const bsp_can_frame_t *frame);
err_t bsp_can_get_last_error(void);
/**
 * @brief 启动全部 CAN 外设并开启接收中断（须在所有设备完成 subscribe 后调用）
 * @note  启动后禁止再调用 bsp_can_subscribe()
 */
err_t bsp_can_start(void);
#ifdef __cplusplus
}
#endif

#endif /* BSP_CAN_H */
