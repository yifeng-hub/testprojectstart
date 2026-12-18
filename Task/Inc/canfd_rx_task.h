/*============================================================================
 * File: Task/Inc/canfd_rx_task.h
 * Description: This file implements the CAN FD receive/transmit task logic and signal/event handling.
 * Description (Chinese): 该文件实现 CAN FD 接收或发送任务逻辑和事件处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef CANFD_RX_TASK_H
#define CANFD_RX_TASK_H

#include <stdint.h>
#include <stdbool.h>

/* Call once before starting the scheduler. Initializes CAN in task context,
 * starts the TX task, and parses motor feedback, ACK/NACK and OTA responses.
 * 在调度器启动前调用一次：在任务上下文初始化 CAN、启动发送任务，并解析电机反馈、ACK/NACK 和 OTA 响应。
 */
bool CANFD_RxTaskCreate(void);

#endif
