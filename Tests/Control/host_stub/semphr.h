#ifndef CONTROL_TEST_SEMAPHORE_H
#define CONTROL_TEST_SEMAPHORE_H
#include "FreeRTOS.h"
typedef uint8_t *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutex(void);
BaseType_t xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t timeout);
BaseType_t xSemaphoreGive(SemaphoreHandle_t semaphore);
void vSemaphoreDelete(SemaphoreHandle_t semaphore);
#endif
