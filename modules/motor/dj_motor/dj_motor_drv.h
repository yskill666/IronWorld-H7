#ifndef DJ_MOTOR_DRV_H
#define DJ_MOTOR_DRV_H

#include "dj_motor_def.h"

/* 检查控制组 ID 是否合法（0x200 / 0x1FF / 0x2FF） */
bool dj_motor_drv_group_is_valid(dj_motor_group_e group);

/* 控制组 ID -> bus->groups[] 数组下标（0 / 1 / 2，非法返回 0xFF） */
uint8_t dj_motor_drv_group_index(dj_motor_group_e group);

/* 根据“型号 + 设备 ID”推导反馈 ID、控制组 ID 和槽位号（0..3） */
err_t dj_motor_drv_derive_route(dj_motor_type_e type, uint8_t device_id,
                                dj_motor_route_t *route);

/* 查询型号对应的指令限幅绝对值（3508:16384 / 2006:10000 / 6020:30000） */
int16_t dj_motor_drv_command_limit(dj_motor_type_e type);

/* 将指令限幅到 [-limit, +limit] */
int16_t dj_motor_drv_clamp_command(dj_motor_type_e type, int16_t command);

/* 把 4 个槽位的 int16 指令打包成 8 字节大端数据 */
void dj_motor_drv_pack_commands(const int16_t commands[4], uint8_t payload[8]);

/* 解析电机回传的 8 字节大端数据到原始整数结构体 */
err_t dj_motor_drv_decode_feedback(const uint8_t data[8],
                                   dj_motor_raw_feedback_t *feedback);

/* 编码器原始值（0..8191）-> 弧度 [0, 2π) */
float dj_motor_drv_encoder_to_rad(uint16_t encoder);

/* 转子 RPM -> 输出轴角速度 rad/s（自动除以对应型号减速比） */
float dj_motor_drv_rpm_to_rad_s(dj_motor_type_e type, int16_t rpm);

/* 打包 4 槽指令并通过 bsp_can_send 发送标准数据帧 */
err_t dj_motor_drv_send_group(bsp_can_id_t can_id, dj_motor_group_e group,
                              const int16_t commands[4]);

#endif /* DJ_MOTOR_DRV_H */