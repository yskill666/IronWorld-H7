/**
 * @file board_comm.h
 * @brief 主板侧 FDCAN3 主从通信接口（0x300 发送 / 0x301 接收）
 */
#ifndef APP_BOARD_COMM_H
#define APP_BOARD_COMM_H

#include <stdbool.h>
#include <stdint.h>
#include "board_comm_def.h"
#include "comp_cmd.h"

/* 供 Live Watch 观测的扁平调试结构 */
typedef struct
{
    uint8_t tx_flags;
    uint8_t tx_seq;
    int16_t tx_gantry_x;
    int16_t tx_gantry_z;
    uint8_t rx_status;
    uint8_t rx_seq;
    int16_t rx_rpm_l;
    int16_t rx_rpm_r;
    uint8_t online;
} board_comm_dbg_t;

extern board_comm_dbg_t g_board_dbg;

/**
 * @brief 订阅 FDCAN3 的 0x301 反馈帧（须在 bsp_can_start 之前调用）
 */
err_t board_comm_init(void);

/**
 * @brief 周期入口（可在 2 ms 任务中调用，内部自动按 10 ms 发送 0x300）
 */
void  board_comm_step(void);

/**
 * @brief 判断从板是否在线（100 ms 超时判定）
 */
bool  board_comm_is_online(uint32_t now_tick);

/**
 * @brief 供拨弹模块互锁：从板在线且双摩擦轮就绪时返回 true
 */
bool  board_comm_friction_ready(uint32_t now_tick);

/**
 * @brief 线程安全读取最新一帧从板反馈
 */
bool  board_comm_get_fb(board_fb_t *out_fb);

#endif /* APP_BOARD_COMM_H */
