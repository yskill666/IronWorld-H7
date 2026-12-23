#include "can_device.h"

#include "bsp_can.h"
#include "chassis_control_dr16.h"
#include "main.h"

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

    /* 底盘 4 个 M3508 */
    status =chassis_control_init();
    if (status != OK)
    {
        return status;
    }

    /* 后续云台 GM6020、Pitch DM4310P 等设备统一往这里追加注册 */

    return OK;
}

err_t can_device_start_all(void)
{
    return bsp_can_start();
}