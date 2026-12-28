#include "gimbal_task.h"

#include "FreeRTOS.h"
#include "board_comm.h"
#include "gimbal_control_dr16.h"
#include "pitch_control_dr16.h"
#include "task.h"
#include "vtx_control_dr16.h"

void gimbal_task(void *argument)
{
    (void)argument;

    gimbal_pid_init();
    vtx_pid_init();

    while (1)
    {
        Gimbal_Mode();
        Pitch_Mode();
        Vtx_Mode();
        board_comm_step();
        vTaskDelay(pdMS_TO_TICKS(2U));
    }
}
