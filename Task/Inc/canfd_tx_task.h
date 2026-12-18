/*============================================================================
 * File: Task/Inc/canfd_tx_task.h
 * Description: This file implements the CAN FD receive/transmit task logic and signal/event handling.
 * Description (Chinese): 该文件实现 CAN FD 接收或发送任务逻辑和事件处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef CANFD_TX_TASK_H
#define CANFD_TX_TASK_H

#include <stdint.h>
#include <stdbool.h>

#define CANFD_TX_TASK_PERIOD_MS 5U
#define CANFD_TX_MOTOR_TIMEOUT_MS 100U
#define CANFD_TX_MOTOR_NODE_LEFT 1U
#define CANFD_TX_MOTOR_NODE_RIGHT 2U

/* Created after CANFD_AppInit succeeds. Disables both nodes once at startup
 * and services CAN protocol transmissions at CANFD_TX_TASK_PERIOD_MS. */
bool CANFD_TxTaskCreate(void);
void CANFD_TxTaskNotify(void);
void CANFD_TxTaskNotifyFromISR(void);

#endif
