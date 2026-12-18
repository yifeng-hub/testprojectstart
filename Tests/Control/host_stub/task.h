#ifndef CONTROL_TEST_TASK_H
#define CONTROL_TEST_TASK_H
#include "FreeRTOS.h"
TickType_t xTaskGetTickCount(void);
TickType_t xTaskGetTickCountFromISR(void);
#endif
