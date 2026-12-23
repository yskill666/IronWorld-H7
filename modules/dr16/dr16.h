#ifndef DR16_H
#define DR16_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "bsp_uart.h"
#include "comp_cmd.h"
#include "task.h"

/* ==================== DR16 协议常量 ==================== */
#define DR16_FRAME_SIZE         (18U)
#define DR16_OFFLINE_TIMEOUT_MS (60U)

#define DR16_CH_VALUE_MIN       (364U)
#define DR16_CH_VALUE_MID       (1024U)
#define DR16_CH_VALUE_MAX       (1684U)

typedef enum {
    DR16_SW_ERR  = 0,
    DR16_SW_UP   = 1,
    DR16_SW_DOWN = 2,
    DR16_SW_MID  = 3,
} dr16_sw_e;

/** 18 字节原始协议位域（Live Watch 可直接核对原始 364..1684 与拨杆值） */
typedef struct __attribute__((packed)) {
    uint16_t ch_r_x : 11;
    uint16_t ch_r_y : 11;
    uint16_t ch_l_x : 11;
    uint16_t ch_l_y : 11;
    uint8_t  sw_r   : 2;
    uint8_t  sw_l   : 2;
    int16_t  x;
    int16_t  y;
    int16_t  z;
    uint8_t  press_l;
    uint8_t  press_r;
    uint16_t key;
    uint16_t res;
} dr16_raw_t;

/** 解析后的归一化遥控器命令 */
typedef struct {
    float     ch_rx;
    float     ch_ry;
    float     ch_lx;
    float     ch_ly;
    float     wheel;
    dr16_sw_e sw_l;
    dr16_sw_e sw_r;
    int16_t   mouse_x;
    int16_t   mouse_y;
    int16_t   mouse_z;
    uint8_t   press_l;
    uint8_t   press_r;
    uint16_t  key;
} dr16_cmd_t;

/** DR16 遥控器完整对象（展开 dr16 指针即可看到全部调试信息） */
typedef struct {
    TaskHandle_t  thread_alert; /* 接收新帧通知的 FreeRTOS 任务句柄 */
    bsp_uart_id_t uart_id;      /* 绑定的串口编号 */
    err_t         init_error;   /* 初始化错误码 */
    bool          online;       /* 当前在线状态 */
    uint32_t      last_rx_tick; /* 最近一次合法帧时间戳 (ms) */
    dr16_raw_t    raw_data;     /* 最近一次原始 18 字节帧快照 */
    dr16_cmd_t    cmd;          /* 解析后的归一化命令 */
} DR16_t;

/** 初始化 DR16 对象（绑定串口编号，不启动接收） */
err_t DR16_Init(DR16_t *self, bsp_uart_id_t uart_id);

/** 启动 DR16 UART DMA 接收 */
err_t DR16_Start(DR16_t *self);

/** 任务周期入口：等待完整帧通知并解析，超时置离线并尝试恢复串口 */
void DR16_Update(DR16_t *self, uint32_t timeout_ms);

/** 可选：线程安全拷贝当前命令与在线状态 */
bool DR16_GetCmd(const DR16_t *self, dr16_cmd_t *out_cmd);

#endif /* DR16_H */