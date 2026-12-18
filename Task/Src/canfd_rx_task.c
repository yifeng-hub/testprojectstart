/*============================================================================
 * File: Task/Src/canfd_rx_task.c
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
#include "canfd_rx_task.h"
#include "canfd_tx_task.h"
#include "canfd_app.h"
#include "bsp_canfd_cfg.h"
#include "FreeRTOS.h"
#include "task.h"

#define CANFD_RX_TASK_PRIORITY (configMAX_PRIORITIES - 2U)
#define CANFD_RX_TASK_STACK (configMINIMAL_STACK_SIZE + 512U)

/* Initialize CAN from task context, create TX service, then parse received frames.
 * 在任务上下文初始化 CAN、创建发送服务，并持续解析收到的帧。
 */
static void canfd_rx_task(void *parameters)
{
    int32_t init_result; /* CAN application initialization result / CAN 应用初始化结果 */
    bool tx_created;     /* Whether the TX task was created / 发送任务是否创建成功 */

    (void)parameters;
    /* Enable CAN interrupts only after the scheduler is running. */
    NVIC_SetPriority(BSP_CANFD_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 1U);
    init_result = CANFD_AppInit();
    if (init_result != BSP_CANFD_OK)
    {
        vTaskSuspend(NULL);
        return;
    }
    tx_created = CANFD_TxTaskCreate();
    configASSERT(tx_created);
    if (!tx_created)
    {
        (void)bsp_canfd_deinit(BSP_CANFD_INSTANCE_ID);
        vTaskSuspend(NULL);
        return;
    }

    for (;;)
    {
        CANFD_AppWaitReceive();
    }
}

/* Create the CAN receive task before the scheduler starts.
 * 在调度器启动前创建 CAN 接收任务。
 */
bool CANFD_RxTaskCreate(void)
{
    return xTaskCreate(canfd_rx_task, "CanRx", CANFD_RX_TASK_STACK, NULL,
                       CANFD_RX_TASK_PRIORITY, NULL) == pdPASS;
}
