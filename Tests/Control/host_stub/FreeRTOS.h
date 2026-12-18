#ifndef CONTROL_TEST_FREERTOS_H
#define CONTROL_TEST_FREERTOS_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef int32_t BaseType_t;
typedef uint32_t UBaseType_t;
typedef uint32_t TickType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define portMAX_DELAY UINT32_MAX
#define configTICK_RATE_HZ 200U
#define portYIELD_FROM_ISR(value) ((void)(value))
extern uint32_t SystemCoreClock;
#endif
