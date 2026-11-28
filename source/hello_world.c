/*
 * Copyright (c) 2013 - 2015, Freescale Semiconductor, Inc.
 * Copyright 2016-2017, 2024 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "app.h"
#include "FreeRTOS.h"
#include "task.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/

/*******************************************************************************
 * Prototypes
 ******************************************************************************/

/*******************************************************************************
 * Variables
 ******************************************************************************/

/*******************************************************************************
 * Code
 ******************************************************************************/
/*!
 * @brief Main function
 */
 
static void led_print_task(void *pvParameters)
{
    uint32_t cnt = 0;
    while (1)
    {
        PRINTF("MCXA175 FreeRTOS Running: %lu\r\n", cnt++);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
int main(void)
{
    char ch;

    /* Init board hardware. */
    BOARD_InitHardware();
		if (xTaskCreate(led_print_task, "PrintTask", 256, NULL, 2, NULL) != pdPASS)
    {
        PRINTF("Task creation failed!\r\n");
        while (1);
    }

    /* 3. ????? */
    vTaskStartScheduler();

    /* ???????????? */
    for (;;);

//    PRINTF("MCUX SDK version: %s\r\n", MCUXSDK_VERSION_FULL_STR);

//    PRINTF("hello world.\r\n");

//    while (1)
//    {
//        ch = GETCHAR();
//        PUTCHAR(ch);
//    }
}
