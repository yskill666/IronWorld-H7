#ifndef CAN_DEVICE_H
#define CAN_DEVICE_H

#include "comp_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 完成 CAN 滤波器配置、所有设备注册与总线启动
 * @note  须在 FreeRTOS 调度器启动前调用一次；任一步失败即进入 Error_Handler()
 */
void can_device_init(void);

/**
 * @brief 注册全部 CAN 设备及其 RX 回调
 * @note  须在 bsp_can_init() 之后、can_device_start_all() 之前调用
 * @return OK 成功；其他为错误码
 */
err_t can_device_register_all(void);

/**
 * @brief 启动全部 CAN 总线（启动后禁止新增 RX 订阅者）
 * @return OK 成功；其他为错误码
 */
err_t can_device_start_all(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_DEVICE_H */