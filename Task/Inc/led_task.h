/*============================================================================
 * File: Task/Inc/led_task.h
 * Description: This file controls LED indicators and user-facing status signaling for the board.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef LED_TASK_H
#define LED_TASK_H

#include <stdint.h>
#include <stdbool.h>

/* Create the periodic LED indicator task; call once before starting the scheduler.
 * 创建周期 LED 指示任务；在调度器启动前调用一次。
 */
bool LED_TaskCreate(void);

#endif
