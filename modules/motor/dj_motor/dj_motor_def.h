#ifndef DJ_MOTOR_DEF_H
#define DJ_MOTOR_DEF_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_can.h"

/* ==================== 1. 容量与协议常量 ==================== */

#define DJ_MOTOR_BUS_CAPACITY           (8U)      /* 单条 CAN 总线最多挂 8 颗大疆电机 */
#define DJ_MOTOR_GROUP_SLOT_COUNT       (4U)      /* 每帧控制帧装 4 颗电机（每颗 2 字节大端 int16） */
#define DJ_MOTOR_GROUP_COUNT            (3U)      /* 控制组数量：0x200 / 0x1FF / 0x2FF */
#define DJ_MOTOR_ENCODER_RESOLUTION     (8192U)   /* 编码器一圈原始刻度 0..8191 */

/* 指令绝对值限幅（协议原始值） */
#define DJ_MOTOR_M3508_LIMIT            (16384)   /* M3508 / C620 电流限幅 */
#define DJ_MOTOR_M2006_LIMIT            (10000)   /* M2006 / C610 电流限幅 */
#define DJ_MOTOR_GM6020_LIMIT           (30000)   /* GM6020 电压指令限幅 */

/* 减速比（转子转速 -> 输出轴转速） */
#define DJ_MOTOR_M3508_REDUCTION_RATIO  (19.0f)   /* 3508 约 19:1 */
#define DJ_MOTOR_M2006_REDUCTION_RATIO  (36.0f)   /* 2006 36:1 */
#define DJ_MOTOR_GM6020_REDUCTION_RATIO (1.0f)    /* 6020 直驱 1:1 */

/* ==================== 2. 枚举与路由描述 ==================== */

/* 支持的大疆电机型号 */
typedef enum 
{
    DJ_MOTOR_M3508 = 0, /* 3508 + C620 电调（设备 ID 1..8） */
    DJ_MOTOR_M2006,     /* 2006 + C610 电调（设备 ID 1..8） */
    DJ_MOTOR_GM6020     /* 6020 云台电机（设备 ID 1..7，无 ID8） */
} dj_motor_type_e;

/* 控制帧标准 ID（数值就是实际发的 CAN StdId） */
typedef enum 
{
    DJ_MOTOR_GROUP_200 = 0x200, /* M3508/M2006 ID 1..4 */
    DJ_MOTOR_GROUP_1FF = 0x1FF, /* M3508/M2006 ID 5..8，或 GM6020 ID 1..4 */
    DJ_MOTOR_GROUP_2FF = 0x2FF  /* GM6020 ID 5..7 */
} dj_motor_group_e;

/* 由“型号 + 设备 ID”自动推导出的 CAN 路由 */
typedef struct 
{
    uint16_t feedback_id;   /* 电机回传帧 ID（如 0x201..0x20B） */
    dj_motor_group_e group; /* 所属控制组 ID（0x200 / 0x1FF / 0x2FF） */
    uint8_t slot;           /* 控制帧内的槽位号 0..3 */
} dj_motor_route_t;

/* ==================== 3. 反馈数据结构 ==================== */

/* 中断（ISR）里写入的原始整数：绝不在中断里做浮点换算 */
typedef struct 
{
    uint16_t encoder;    /* 编码器原始值 0..8191 */
    int16_t  speed_rpm;  /* 转子转速 RPM */
    int16_t  current;    /* 实际转矩电流原始值 */
    uint8_t  temperature;/* 电机温度 ℃ */
} dj_motor_raw_feedback_t;

/* 任务侧读取的完整反馈快照（带物理量换算与方向处理） */
typedef struct 
{
    uint16_t encoder_raw;        /* 原始编码器值（不随 reversed 取反） */
    int16_t  speed_rpm;          /* 逻辑方向转子 RPM */
    int16_t  current;            /* 逻辑方向电流原始值 */
    uint8_t  temperature;        /* 温度 ℃ */
    float    position_rad;       /* 逻辑方向角度（rad） */
    float    speed_rad_s;        /* 逻辑方向输出轴角速度（rad/s，已除减速比） */
    uint32_t last_feedback_tick; /* 最近一次收到反馈的 HAL_GetTick() */
    bool     valid;              /* 是否至少收过一帧有效反馈 */
} dj_motor_feedback_t;

/* ==================== 4. 总线、控制组与电机实例 ==================== */

typedef struct dj_motor dj_motor_t;

/* 单个控制组的拼包状态（用于实现“写齐再发”） */
typedef struct 
{
    dj_motor_group_e id;                            /* 0x200 / 0x1FF / 0x2FF */
    dj_motor_t *members[DJ_MOTOR_GROUP_SLOT_COUNT]; /* 槽位 0..3 挂载的电机指针 */
    uint8_t group_mask;                             /* 哪些槽位注册了电机（bit0..3） */
    uint8_t pending_mask;                           /* 本周期哪些槽位已经写过命令 */
    int16_t tx_buff[DJ_MOTOR_GROUP_SLOT_COUNT];     /* 物理方向命令缓存，空槽恒为 0 */
} dj_motor_group_state_t;

/* 单条 CAN 总线的大疆电机管理对象（只占用 bsp_can 的 1 个订阅槽） */
typedef struct 
{
    bsp_can_id_t can_id;                            /* 绑定 BSP_CAN1 或 BSP_CAN2 */
    dj_motor_t *motors[DJ_MOTOR_BUS_CAPACITY];      /* 已注册电机指针表 */
    dj_motor_group_state_t groups[DJ_MOTOR_GROUP_COUNT]; /* [0]:0x200 [1]:0x1FF [2]:0x2FF */
    uint8_t motor_count;                            /* 当前已注册电机数量 */
    bool initialized;                               /* 总线是否已初始化 */
} dj_motor_bus_t;

/* 单颗大疆电机实例 */
struct dj_motor 
{
    dj_motor_bus_t *bus;                  /* 所属总线 */
    dj_motor_type_e type;                 /* 型号 */
    uint8_t device_id;                    /* 设备 ID（拨码/调参设定的 ID） */
    bool reversed;                        /* true：安装方向相反，指令和反馈自动取反 */
    bool initialized;                     /* 是否已完成注册 */
    dj_motor_route_t route;               /* 自动算好的反馈 ID、组 ID、槽位 */
    int16_t command;                      /* 最近一次逻辑方向目标指令 */
    dj_motor_raw_feedback_t raw_feedback; /* 中断写入的原始整数反馈 */
    uint32_t last_feedback_tick;          /* 最近反馈时间戳 */
    bool feedback_valid;                  /* 是否收到过反馈 */
};

#endif /* DJ_MOTOR_DEF_H */