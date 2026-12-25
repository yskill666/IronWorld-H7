#include "shoot_task.h"

#include "FreeRTOS.h"
#include "shoot_control_dr16.h"
#include "task.h"

void shoot_task(void *argument)
{
    (void)argument;

    shoot_pid_init();

    while (1)
    {
        Shoot_Mode();
        vTaskDelay(pdMS_TO_TICKS(2U));
    }
}