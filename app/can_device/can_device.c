#include "can_device.h"

#include "bsp_can.h"
#include "chassis_control_dr16.h"
#include "dj_motor_ctrl.h"
#include "main.h"
#include "shoot_control_dr16.h"

/* FDCAN1 共享大疆电机总线（拨盘 M2006 + 后续云台 Yaw GM6020 共用） */
static dj_motor_bus_t s_can1_dj_bus;

static void can_device_check(err_t status)
{
    if (status != OK)
    {
        Error_Handler();
    }
}

void can_device_init(void)
{
    can_device_check(bsp_can_init());
    can_device_check(can_device_register_all());
    can_device_check(can_device_start_all());
}

err_t can_device_register_all(void)
{
    err_t status;

    /* 底盘 4 个 M3508（FDCAN2） */
    status = chassis_control_init();
    if (status != OK)
    {
        return status;
    }

    /* FDCAN1 大疆电机共享总线 + 拨盘 M2006（ID 1） */
    status = dj_motor_bus_init(&s_can1_dj_bus, BSP_CAN1);
    if (status != OK)
    {
        return status;
    }

    status = shoot_control_init(&s_can1_dj_bus);
    if (status != OK)
    {
        return status;
    }

    /* 后续云台 Pitch DM4310P、Yaw GM6020 统一往这里追加 */
    return OK;
}

err_t can_device_start_all(void)
{
    return bsp_can_start();
}