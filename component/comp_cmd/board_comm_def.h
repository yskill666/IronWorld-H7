/**
 * @file board_comm_def.h
 * @brief 主从板 FDCAN3 通信协议定义（Classic CAN，8 字节，小端序）
 */
#ifndef COMP_CMD_BOARD_COMM_DEF_H
#define COMP_CMD_BOARD_COMM_DEF_H

#include <stdbool.h>
#include <stdint.h>

/* 标准帧 ID */
#define BOARD_CAN_ID_CMD            (0x300U) /* 主板 -> 从板（10 ms） */
#define BOARD_CAN_ID_FB             (0x301U) /* 从板 -> 主板（20 ms） */

/* 周期与离线超时（ms） */
#define BOARD_CMD_PERIOD_MS         (10U)
#define BOARD_FB_PERIOD_MS          (20U)
#define BOARD_COMM_TIMEOUT_MS       (100U)

/* 0x300 Byte0: flags 位定义 */
#define BOARD_FLAG_ENABLE_ALL       (1U << 0) /* 全局使能（非急停且遥控在线） */
#define BOARD_FLAG_FRICTION_EN      (1U << 1) /* 摩擦轮使能 */
#define BOARD_FLAG_GANTRY_EN        (1U << 2) /* 龙门架使能 */

/* 0x301 Byte0: status 位定义 */
#define BOARD_STAT_FRICTION_READY   (1U << 0) /* 双摩擦轮达到目标转速 */
#define BOARD_STAT_GANTRY_ONLINE    (1U << 1) /* 龙门架四电机全部在线 */
#define BOARD_STAT_FAULT            (1U << 2) /* 从板存在离线或故障 */

/* 龙门架归一化指令范围 */
#define BOARD_GANTRY_CMD_LIMIT      (1000)

/* 主板 -> 从板命令（0x300） */
typedef struct
{
    uint8_t flags;
    uint8_t seq;
int16_t gantry_x; /* X 轴（从板 ID1/2）指令：-1000..1000，主板绑定左摇杆上下 ch_ly */
int16_t gantry_z; /* Z 轴（从板 ID3/4）指令：-1000..1000，主板绑定右摇杆上下 ch_ry */
} board_cmd_t;

/* 从板 -> 主板反馈（0x301） */
typedef struct
{
    uint8_t status;
    uint8_t seq;
    int16_t friction_rpm_l;
    int16_t friction_rpm_r;
} board_fb_t;

static inline void board_pack_cmd(const board_cmd_t *cmd, uint8_t data[8])
{
    uint16_t gx = (uint16_t)cmd->gantry_x;
    uint16_t gz = (uint16_t)cmd->gantry_z;

    data[0] = cmd->flags;
    data[1] = cmd->seq;
    data[2] = (uint8_t)(gx & 0xFFU);
    data[3] = (uint8_t)(gx >> 8);
    data[4] = (uint8_t)(gz & 0xFFU);
    data[5] = (uint8_t)(gz >> 8);
    data[6] = 0U;
    data[7] = 0U;
}

static inline void board_unpack_cmd(const uint8_t data[8], board_cmd_t *cmd)
{
    uint16_t gx = (uint16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
    uint16_t gz = (uint16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));

    cmd->flags    = data[0];
    cmd->seq      = data[1];
    cmd->gantry_x = (int16_t)gx;
    cmd->gantry_z = (int16_t)gz;
}

static inline void board_pack_fb(const board_fb_t *fb, uint8_t data[8])
{
    uint16_t rl = (uint16_t)fb->friction_rpm_l;
    uint16_t rr = (uint16_t)fb->friction_rpm_r;

    data[0] = fb->status;
    data[1] = fb->seq;
    data[2] = (uint8_t)(rl & 0xFFU);
    data[3] = (uint8_t)(rl >> 8);
    data[4] = (uint8_t)(rr & 0xFFU);
    data[5] = (uint8_t)(rr >> 8);
    data[6] = 0U;
    data[7] = 0U;
}

static inline void board_unpack_fb(const uint8_t data[8], board_fb_t *fb)
{
    uint16_t rl = (uint16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
    uint16_t rr = (uint16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));

    fb->status         = data[0];
    fb->seq            = data[1];
    fb->friction_rpm_l = (int16_t)rl;
    fb->friction_rpm_r = (int16_t)rr;
}

#endif /* COMP_CMD_BOARD_COMM_DEF_H */
