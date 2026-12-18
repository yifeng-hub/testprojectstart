/*============================================================================
 * File: Task/Src/canfd_tx_task.c
 * Description: This file implements the CAN FD receive/transmit task logic and signal/event handling.
 * Description (Chinese): 该文件实现 CAN FD 接收或发送任务逻辑和事件处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "canfd_tx_task.h"
#include "canfd_app.h"
#include "FreeRTOS.h"
#include "task.h"

#define CANFD_TX_TASK_PRIORITY (configMAX_PRIORITIES - 2U)
#define CANFD_TX_TASK_STACK (configMINIMAL_STACK_SIZE + 512U)
#define CANFD_TX_INITIAL_ACTION_DISABLE 0U

static TaskHandle_t volatile s_tx_task;

_Static_assert(CANFD_TX_TASK_PERIOD_MS * configTICK_RATE_HZ >= 1000U &&
               (CANFD_TX_TASK_PERIOD_MS * configTICK_RATE_HZ) % 1000U == 0U,
               "CAN transmit period must be an exact, nonzero number of RTOS ticks");

/* Build and queue an initial disable command for one motor node. */
static bool submit_initial_disable(uint8_t node)
{
    bsp_canfd_frame_t frame; /* Command frame being built / 正在构造的命令帧 */

    if (!CANFD_MasterBuildAction(node, CANFD_TX_INITIAL_ACTION_DISABLE, 0U, &frame))
    {
        return false;
    }
    return CANFD_AppSubmit(&frame, false, 0U);
}

/* Submit initial motor commands and periodically service CAN protocol transmissions.
 * 提交电机初始命令，并周期性处理 CAN 协议发送。
 */
static void canfd_tx_task(void *parameters)
{
    TickType_t wake_tick; /* Absolute tick deadline for periodic wakeups / 周期唤醒的绝对 Tick 时刻 */
    bool submitted;       /* Result of the most recent initial-command submission / 最近一次初始命令提交结果 */

    (void)parameters;
    submitted = submit_initial_disable(CANFD_TX_MOTOR_NODE_LEFT);
    if (submitted)
    {
        submitted = submit_initial_disable(CANFD_TX_MOTOR_NODE_RIGHT);
    }
    configASSERT(submitted);
    if (!submitted)
    {
        vTaskSuspend(NULL);
        return;
    }

    const TickType_t period = pdMS_TO_TICKS(CANFD_TX_TASK_PERIOD_MS);
    wake_tick = xTaskGetTickCount() - period;
    for (;;)
    {
        const TickType_t now = xTaskGetTickCount();
        const TickType_t elapsed = now - wake_tick;
        if (elapsed >= period)
        {
            /* Keep the control cadence and skip any missed slots. */
            wake_tick = now - (elapsed % period);
            CANFD_AppProcessTx();
        }
        else if (ulTaskNotifyTake(pdTRUE, period - elapsed) != 0U)
        {
            CANFD_AppProcessOTATx();
        }
    }
}

void CANFD_TxTaskNotify(void)
{
    const TaskHandle_t task = s_tx_task;
    if (task != NULL)
    {
        (void)xTaskNotifyGive(task);
    }
}

void CANFD_TxTaskNotifyFromISR(void)
{
    const TaskHandle_t task = s_tx_task;
    BaseType_t higher_priority_task_woken = pdFALSE;
    if (task != NULL)
    {
        vTaskNotifyGiveFromISR(task, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}

/* Create the CAN transmit service task.
 * 创建 CAN 发送服务任务。
 */
bool CANFD_TxTaskCreate(void)
{
    TaskHandle_t task = NULL;
    const bool created = xTaskCreate(canfd_tx_task, "CanTx", CANFD_TX_TASK_STACK, NULL,
                                     CANFD_TX_TASK_PRIORITY, &task) == pdPASS;
    s_tx_task = task;
    return created;
}
