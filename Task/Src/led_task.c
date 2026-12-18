/*============================================================================
 * File: Task/Src/led_task.c
 * Description: This file controls LED indicators and user-facing status signaling for the board.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "led_task.h"
#include "board.h"
#include "FreeRTOS.h"
#include "task.h"

#define LED_TASK_PRIORITY (tskIDLE_PRIORITY + 1U)
#define LED_TASK_STACK configMINIMAL_STACK_SIZE
#define LED_TOGGLE_INTERVAL_MS 1000U

/* Turn on the status LED and toggle it at a fixed interval.
 * 点亮状态 LED，并按固定间隔切换其状态。
 */
static void led_task(void *parameters)
{
    TickType_t wake_tick; /* Absolute tick deadline used to prevent timing drift / 用于避免周期漂移的绝对 Tick 时刻 */

    (void)parameters;
    LED_RED_ON();
    wake_tick = xTaskGetTickCount();
    for (;;)
    {
        vTaskDelayUntil(&wake_tick, pdMS_TO_TICKS(LED_TOGGLE_INTERVAL_MS));
        LED_RED_TOGGLE();
    }
}

/* Create the periodic LED indicator task.
 * 创建周期运行的 LED 指示任务。
 */
bool LED_TaskCreate(void)
{
    return xTaskCreate(led_task, "Led", LED_TASK_STACK, NULL,
                       LED_TASK_PRIORITY, NULL) == pdPASS;
}
