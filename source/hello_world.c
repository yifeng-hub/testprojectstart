#include "app.h"
#include "fsl_debug_console.h"
#include "FreeRTOS.h"
#include "task.h"
#include "panel_task.h"
#include "imu_task.h"

int main(void)
{
    BOARD_InitHardware();

    /* 面板任务：按键 / 显示 / 电量计 */
    if (!Panel_TaskCreate())
    {
        PRINTF("Panel task creation failed!\r\n");
        for (;;)
        {
        }
    }

    /* IMU 任务：ICM-42688-P 初始化与 100Hz 数据采集，结果写入 g_imu */
    if (!IMU_TaskCreate())
    {
        PRINTF("IMU task creation failed!\r\n");
        for (;;)
        {
        }
    }

    vTaskStartScheduler();
    for (;;)
    {
    }
}
