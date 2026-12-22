/*============================================================================
 * File: Application/Src/main.c
 * Description: This file is the application entry point and startup initialization routine.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include <stdint.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"
#include "app.h"
#include "board.h"
#include "led_task.h"
#include "canfd_rx_task.h"
#include "mode_control_task.h"
#include "panel_task.h"
#include "panel_io.h"
#include "imu_task.h"
#include "bluetooth_task.h"
#include "tuya_task.h"
#include "ota_storage.h"
#include "bsp_voice.h"

/* Initialize board services and tasks, then start the FreeRTOS scheduler.
 * 初始化板级服务和任务，然后启动 FreeRTOS 调度器。
 */
int32_t main(void)
{
    bool tasks_created; /* Cumulative result of creating the startup tasks / 启动任务创建的累计结果 */

    /* 主控 App 从 0x10000 运行，向量表必须与链接地址一致。 */
    SCB->VTOR = OTA_APP_BASE;
    __DSB();
    __ISB();
    BOARD_InitMotorPower();
    (void)bsp_voice_init();
    PanelIo_WaitForPowerOn();
    BOARD_InitHardware();
    BOARD_InitImuPins();
    BOARD_MotorPowerOn();

    //(void)bsp_voice_power(true);
    
    /* 设置6级音量，内部发送命令0xE6。 */
    (void)bsp_voice_set_volume(1U);
    
    /* 播放地址0x01的语音，内部发送命令0x01。 */
    //(void)bsp_voice_play(0x01U);

    tasks_created = LED_TaskCreate();
    if (tasks_created)
    {
        tasks_created = ModeControl_TaskCreate();
    }
    if (tasks_created)
    {
        tasks_created = CANFD_RxTaskCreate();
    }
    if (tasks_created)
    {
        tasks_created = Panel_TaskCreate();
    }
    if (tasks_created)
    {
        tasks_created = Imu_TaskCreate();
    }
    if (tasks_created)
    {
        tasks_created = Bluetooth_TaskCreate();
    }
//    if (tasks_created)
//    {
//        tasks_created = Tuya_TaskCreate();
//    }
    configASSERT(tasks_created);
    if (tasks_created)
    {
        vTaskStartScheduler();
    }

    for (;;)
    {
        /* 任务创建或调度器启动失败，禁止继续执行通信业务。 */
    }
}

/* FreeRTOS tick hook; no periodic application work is required here.
 * FreeRTOS Tick 钩子；当前无需在此执行周期性应用工作。
 */
void vApplicationTickHook(void)
{
}

/* Stop the system if a FreeRTOS allocation fails.
 * FreeRTOS 内存分配失败时停止系统运行。
 */
void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/* Stop the system when FreeRTOS detects a task stack overflow.
 * FreeRTOS 检测到任务栈溢出时停止系统运行。
 */
void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    (void)task_name;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/* FreeRTOS idle hook; intentionally performs no work.
 * FreeRTOS 空闲钩子；当前有意不执行任何操作。
 */
void vApplicationIdleHook(void)
{
}
