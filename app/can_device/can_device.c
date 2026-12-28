#include "can_device.h"

#include "board_comm.h"
#include "bsp_can.h"
#include "chassis_control_dr16.h"
#include "dj_motor_ctrl.h"
#include "gimbal_control_dr16.h"
#include "main.h"
#include "pitch_control_dr16.h"
#include "shoot_control_dr16.h"
#include "vtx_control_dr16.h"

/* FDCAN1 共享大疆电机总线（拨盘 M2006 + 云台 Yaw GM6020 共用） */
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

    status = gimbal_control_init(&s_can1_dj_bus);
    if (status != OK)
    {
        return status;
    }

    /* DM4310P 直接订阅 BSP_CAN1，与大疆电机共用物理总线但使用独立回调槽 */
    status = pitch_control_init();
    if (status != OK)
    {
        return status;
    }

    /* 图传抬升：FDCAN1 组 0x1FF 上的两颗 M2006（ID 5/6） */
    status = vtx_control_init(&s_can1_dj_bus);
    if (status != OK)
    {
        return status;
    }

    status = board_comm_init();
    if (status != OK)
    {
        return status;
    }

    return OK;
}

err_t can_device_start_all(void)
{
    return bsp_can_start();
}
