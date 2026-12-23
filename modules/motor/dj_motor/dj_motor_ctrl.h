#ifndef DJ_MOTOR_CTRL_H
#define DJ_MOTOR_CTRL_H

#include "dj_motor_def.h"
#include "dj_motor_drv.h"

/* 1. 初始化某条 CAN 总线的大疆电机管理对象，并向 bsp_can 订阅接收回调 */
err_t dj_motor_bus_init(dj_motor_bus_t *bus, bsp_can_id_t can_id);

/* 2. 将一颗电机注册到总线上（自动推导路由 + 检查 ID/槽位冲突） */
err_t dj_motor_init(dj_motor_t *motor, dj_motor_bus_t *bus,
                    dj_motor_type_e type, uint8_t device_id, bool reversed);

/* 3. 写入单颗电机的逻辑指令；同组电机全部写齐时自动打包发 1 帧 CAN */
err_t dj_motor_set_command(dj_motor_t *motor, int16_t command);

/* 4. 不等写齐，立刻按当前缓存发送该控制组的 CAN 帧 */
err_t dj_motor_force_flush_group(dj_motor_bus_t *bus, dj_motor_group_e group_id);

/* 5. 安全急停：清零整组指令并立刻发全零帧 */
err_t dj_motor_zero_and_flush(dj_motor_bus_t *bus, dj_motor_group_e group_id);

/* 6. 读取电机反馈快照（任务侧换算 rad / rad/s，自动处理 reversed） */
err_t dj_motor_get_feedback(const dj_motor_t *motor, dj_motor_feedback_t *feedback);

/* 7. 判断电机是否在线（now_tick 通常传 HAL_GetTick()，timeout_ticks 如 20ms） */
bool dj_motor_is_online(const dj_motor_t *motor, uint32_t now_tick,
                        uint32_t timeout_ticks);

#endif /* DJ_MOTOR_CTRL_H */