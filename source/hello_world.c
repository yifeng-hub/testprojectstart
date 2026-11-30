#include "app.h"
#include "fsl_debug_console.h"
#include "FreeRTOS.h"
#include "task.h"
#include "panel_task.h"

int main(void)
{
    BOARD_InitHardware();
    if (!Panel_TaskCreate())
    {
        PRINTF("Panel task creation failed!\r\n");
        for (;;)
        {
        }
    }

    vTaskStartScheduler();
    for (;;)
    {
    }
}
