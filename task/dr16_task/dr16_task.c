#include "dr16_task.h"

#include "FreeRTOS.h"
#include "robot_mode.h"
#include "task.h"

/* 按实车接 DR16 的串口号修改 */
#define DR16_UART_ID BSP_UART5

DR16_t g_dr16;

void dr16_task(void *argument)
{
    (void)argument;

    err_t status = DR16_Init(&g_dr16, DR16_UART_ID);
    if (status != OK)
    {
        vTaskDelete(NULL);
        return;
    }

    g_dr16.thread_alert = xTaskGetCurrentTaskHandle();

    status = DR16_Start(&g_dr16);
    if (status != OK)
    {
        vTaskDelete(NULL);
        return;
    }

    for (;;)
    {
        DR16_Update(&g_dr16, DR16_OFFLINE_TIMEOUT_MS);
        dr16_cmd_t rc;
        if (DR16_GetCmd(&g_dr16, &rc))
        {
            robot_mode_update(&rc);
        }
        else
        {
            robot_mode_update(NULL);
        }
    }
}