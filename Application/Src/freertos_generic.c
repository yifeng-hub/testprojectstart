/*============================================================================
 * File: Application/Src/freertos_generic.c
 * Description: This file provides FreeRTOS integration helpers, task hooks, and project-specific platform abstractions.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

/*
 * FreeRTOS Kernel V10.4.3
 * Copyright (C) 2020 Amazon.com, Inc. or its affiliates.  All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * https://www.FreeRTOS.org
 * https://github.com/FreeRTOS
 *
 */

/* Kernel includes. */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "timers.h"
#include "semphr.h"

/* TODO Add any manufacture supplied header files necessary for CMSIS functions
to be available here. */
/* Freescale includes. */
#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "app.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/
/* Priorities at which the tasks are created.  The event semaphore task is
given the maximum priority of ( configMAX_PRIORITIES - 1 ) to ensure it runs as
soon as the semaphore is given. */
#define mainQUEUE_RECEIVE_TASK_PRIORITY   (tskIDLE_PRIORITY + 2)  //接收任务优先级 = 空闲 + 2
#define mainQUEUE_SEND_TASK_PRIORITY      (tskIDLE_PRIORITY + 1)  //发送任务优先级 = 空闲 + 1
#define mainEVENT_SEMAPHORE_TASK_PRIORITY (configMAX_PRIORITIES - 1)  //信号量任务优先级 = 最高，确保信号量一给出就运行

/* The rate at which data is sent to the queue, specified in milliseconds, and
converted to ticks using the portTICK_PERIOD_MS constant. */
#define mainQUEUE_SEND_PERIOD_MS (200 / portTICK_PERIOD_MS)  //发送周期200ms

/* The period of the example software timer, specified in milliseconds, and
converted to ticks using the portTICK_PERIOD_MS constant. */
#define mainSOFTWARE_TIMER_PERIOD_MS (1000 / portTICK_PERIOD_MS)  //软定时器周期1000ms

/* The number of items the queue can hold.  This is 1 as the receive task
will remove items as they are added, meaning the send task should always find
the queue empty. */
#define mainQUEUE_LENGTH (1)

/*******************************************************************************
 * Prototypes
 ******************************************************************************/
/*
 * The queue send and receive tasks as described in the comments at the top of
 * this file.
 */
static void prvQueueReceiveTask(void *pvParameters);
static void prvQueueSendTask(void *pvParameters);

/*
 * The callback function assigned to the example software timer as described at
 * the top of this file.
 */
static void vExampleTimerCallback(TimerHandle_t xTimer);

/*
 * The event semaphore task as described at the top of this file.
 */
static void prvEventSemaphoreTask(void *pvParameters);

/*******************************************************************************
 * Globals
 ******************************************************************************/
/* The queue used by the queue send and queue receive tasks. */
static QueueHandle_t xQueue = NULL;   //队列句柄，用于发送任何和接收任务之间传递数据

/* The semaphore (in this case binary) that is used by the FreeRTOS tick hook
 * function and the event semaphore task.
 */
static SemaphoreHandle_t xEventSemaphore = NULL;  //二值信号量，用于Tick HOOK和信号量之间同步

/* The counters used by the various examples.  The usage is described in the
 * comments at the top of this file.
 */
static volatile uint32_t ulCountOfTimerCallbackExecutions = 0;  //软定时器回调执行次数
static volatile uint32_t ulCountOfItemsReceivedOnQueue    = 0;  //从队列接收到的消息数
static volatile uint32_t ulCountOfReceivedSemaphores      = 0;  //从信号量接收到的次数

/*******************************************************************************
 * Code
 ******************************************************************************/
/*!
 * @brief Main function
 */
//int main(void)
//{
//    TimerHandle_t xExampleSoftwareTimer = NULL;

//    /* Init board hardware. */
//    BOARD_InitHardware();  //初始化芯片硬件

//    /* Create the queue used by the queue send and queue receive tasks. */
//    xQueue = xQueueCreate(/* The number of items the queue can hold. */
//                          mainQUEUE_LENGTH,
//                          /* The size of each item the queue holds. */
//                          sizeof(uint32_t)); //创建队列，长度1，每个元素都是uint32_t

//    /* Enable queue view in MCUX IDE FreeRTOS TAD plugin. */
//    if (xQueue != NULL)
//    {
//        vQueueAddToRegistry(xQueue, "xQueue"); //给队列起名
//    }

//    /* Create the semaphore used by the FreeRTOS tick hook function and the
//    event semaphore task. */
//    vSemaphoreCreateBinary(xEventSemaphore);  //创建二值信号量

//    /* Create the queue receive task as described in the comments at the top
//    of this    file. */
//    if (xTaskCreate(/* The function that implements the task. */
//                    prvQueueReceiveTask,
//                    /* Text name for the task, just to help debugging. */
//                    "Rx",
//                    /* The size (in words) of the stack that should be created
//                    for the task. */
//                    configMINIMAL_STACK_SIZE + 166,
//                    /* A parameter that can be passed into the task.  Not used
//                    in this simple demo. */
//                    NULL,
//                    /* The priority to assign to the task.  tskIDLE_PRIORITY
//                    (which is 0) is the lowest priority.  configMAX_PRIORITIES - 1
//                    is the highest priority. */
//                    mainQUEUE_RECEIVE_TASK_PRIORITY,
//                    /* Used to obtain a handle to the created task.  Not used in
//                    this simple demo, so set to NULL. */
//                    NULL) != pdPASS)  //创建接收任务
//    {
//        PRINTF("Task creation failed!.\r\n");
//        while (1)
//            ;
//    }

//    /* Create the queue send task in exactly the same way.  Again, this is
//    described in the comments at the top of the file. */
//    if (xTaskCreate(prvQueueSendTask, "TX", configMINIMAL_STACK_SIZE + 166, NULL, mainQUEUE_SEND_TASK_PRIORITY, NULL) !=
//        pdPASS)  //创建发送任务
//    {
//        PRINTF("Task creation failed!.\r\n");
//        while (1)
//            ;
//    }

//    /* Create the task that is synchronised with an interrupt using the
//    xEventSemaphore semaphore. */
//    if (xTaskCreate(prvEventSemaphoreTask, "Sem", configMINIMAL_STACK_SIZE + 166, NULL,
//                    mainEVENT_SEMAPHORE_TASK_PRIORITY, NULL) != pdPASS)  //创建信号量任务
//    {
//        PRINTF("Task creation failed!.\r\n");
//        while (1)
//            ;
//    }

//    /* Create the software timer as described in the comments at the top of
//    this file. */
//    xExampleSoftwareTimer = xTimerCreate(/* A text name, purely to help
//                                       debugging. */
//                                         "LEDTimer",
//                                         /* The timer period, in this case
//                                         1000ms (1s). */
//                                         mainSOFTWARE_TIMER_PERIOD_MS,
//                                         /* This is a periodic timer, so
//                                         xAutoReload is set to pdTRUE. */
//                                         pdTRUE,
//                                         /* The ID is not used, so can be set
//                                         to anything. */
//                                         (void *)0,
//                                         /* The callback function that switches
//                                         the LED off. */
//                                         vExampleTimerCallback); //创建软定时器

//    /* Start the created timer.  A block time of zero is used as the timer
//    command queue cannot possibly be full here (this is the first timer to
//    be created, and it is not yet running). */
//    xTimerStart(xExampleSoftwareTimer, 0);  //启动软定时器

//    /* Start the tasks and timer running. */
//    vTaskStartScheduler();  //启动FreeRTOS调度器，开始任务调度

//    /* If all is well, the scheduler will now be running, and the following line
//    will never be reached.  If the following line does execute, then there was
//    insufficient FreeRTOS heap memory available for the idle and/or timer tasks
//    to be created.  See the memory management section on the FreeRTOS web site
//    for more details.  */
//    for (;;)
//        ;
//}

/*!
 * @brief Timer callback.
软定时器回调
 */
/* Count periodic expirations of the example software timer / 统计示例软件定时器的周期触发次数 */
static void vExampleTimerCallback(TimerHandle_t xTimer)
{
    /* The timer has expired.  Count the number of times this happens.  The
    timer that calls this function is an auto re-load timer, so it will
    execute periodically. */
		//每1000ms调用一次
    (ulCountOfTimerCallbackExecutions < UINT32_MAX) ? ulCountOfTimerCallbackExecutions++ : (ulCountOfTimerCallbackExecutions = UINT32_MAX);
}

/*!
 * @brief Task prvQueueSendTask periodically sending message.
队列发送任务
 */
/* Send a fixed sample value to the example queue at a fixed interval / 按固定周期向示例队列发送固定样本值 */
static void prvQueueSendTask(void *pvParameters)
{
    TickType_t xNextWakeTime; /* Absolute tick deadline for the next queue send / 下一次队列发送的绝对 Tick 时刻 */
    const uint32_t ulValueToSend = 100UL; /* Sample value sent to the receive task / 发送给接收任务的样本值 */

    /* Initialise xNextWakeTime - this only needs to be done once. */
    xNextWakeTime = xTaskGetTickCount();

    for (;;)
    {
        /* Place this task in the blocked state until it is time to run again.
        The block time is specified in ticks, the constant used converts ticks
        to ms.  While in the Blocked state this task will not consume any CPU
        time. */
        vTaskDelayUntil(&xNextWakeTime, mainQUEUE_SEND_PERIOD_MS); //精确周期延时，保证每次唤醒的时间间隔恒定

        /* Send to the queue - causing the queue receive task to unblock and
        increment its counter.  0 is used as the block time so the sending
        operation will not block - it shouldn't need to block as the queue
        should always be empty at this point in the code. */
        xQueueSend(xQueue, &ulValueToSend, 0);//把100发送到队列，0表示不阻塞
    }
}

/*!
 * @brief Task prvQueueReceiveTask waiting for message.
队列接收任务
 */
/* Wait for queue values and count valid sample messages / 等待队列数据并统计有效样本消息 */
static void prvQueueReceiveTask(void *pvParameters)
{
    uint32_t ulReceivedValue = 0L; /* Latest value received from the example queue / 最近从示例队列接收的数值 */

    for (;;)
    {
        /* Wait until something arrives in the queue - this task will block
        indefinitely provided INCLUDE_vTaskSuspend is set to 1 in
        FreeRTOSConfig.h. */
        xQueueReceive(xQueue, &ulReceivedValue, portMAX_DELAY); //阻塞等待队列数据，直到收到为止

        /*  To get here something must have been received from the queue, but
        is it the expected value?  If it is, increment the counter. */
        if (ulReceivedValue == 100UL)
        {
            /* Count the number of items that have been received correctly. */
            (ulCountOfItemsReceivedOnQueue < UINT32_MAX) ? ulCountOfItemsReceivedOnQueue++ : (ulCountOfItemsReceivedOnQueue = UINT32_MAX);
            PRINTF("Receive message counter: %d.\r\n", ulCountOfItemsReceivedOnQueue);
        }
    }
}

/*!
 * @brief task prvEventSemaphoreTask is waiting for semaphore.
信号量任务
 */
/* Wait for tick-hook semaphore signals and count each signal / 等待 Tick 钩子发出的信号量并统计接收次数 */
static void prvEventSemaphoreTask(void *pvParameters)
{
    for (;;)
    {
        /* Block until the semaphore is 'given'. */
        if (xSemaphoreTake(xEventSemaphore, portMAX_DELAY) != pdTRUE) //阻塞等待信号量，信号量来源：由vApplicationTickHook（）每500个tick给出一次
        {
            PRINTF("Failed to take semaphore.\r\n");
        }

        /* Count the number of times the semaphore is received. */
        (ulCountOfReceivedSemaphores < UINT32_MAX) ? ulCountOfReceivedSemaphores++ : (ulCountOfReceivedSemaphores = UINT32_MAX);

        PRINTF("Event task is running.\r\n");
    }
}

/*!
 * @brief tick hook is executed every tick.
Tick钩子函数
每个FreeRTOS tick中断（默认1ms）都会调用
作用：每500个tick（500ms）给出一次信号量
该函数只能调用FromISR()后缀的函数
 */
/* Give the example semaphore every 500 FreeRTOS ticks / 每经过 500 个 FreeRTOS Tick 发出一次示例信号量 */
void vApplicationTickHook(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE; /* ISR API flag indicating a newly unblocked task / 指示 ISR API 是否唤醒了任务的标志 */
    static uint32_t ulCount             = 0; /* Tick count accumulated toward the next semaphore signal / 累计到下一次信号量触发的 Tick 数 */

    /* The RTOS tick hook function is enabled by setting configUSE_TICK_HOOK to
    1 in FreeRTOSConfig.h.

    "Give" the semaphore on every 500th tick interrupt. */
    ulCount++;
    if (ulCount >= 500UL)
    {
        /* This function is called from an interrupt context (the RTOS tick
        interrupt),    so only ISR safe API functions can be used (those that end
        in "FromISR()".

        xHigherPriorityTaskWoken was initialised to pdFALSE, and will be set to
        pdTRUE by xSemaphoreGiveFromISR() if giving the semaphore unblocked a
        task that has equal or higher priority than the interrupted task. */
        xSemaphoreGiveFromISR(xEventSemaphore, &xHigherPriorityTaskWoken);//用于在中断中给出信号量，若给出的信号量唤醒了更高优先级任务，xHigherPriorityTaskWoken会被置为TRUE
        ulCount = 0UL;
    }

    /* If xHigherPriorityTaskWoken is pdTRUE then a context switch should
    normally be performed before leaving the interrupt (because during the
    execution of the interrupt a task of equal or higher priority than the
    running task was unblocked).  The syntax required to context switch from
    an interrupt is port dependent, so check the documentation of the port you
    are using.

    In this case, the function is running in the context of the tick interrupt,
    which will automatically check for the higher priority task to run anyway,
    so no further action is required. */
}

/*!
 * @brief Malloc failed hook.
内存分配失败函数
 */
/* Halt execution when the FreeRTOS heap cannot satisfy an allocation / FreeRTOS 堆无法满足分配请求时停止执行 */
void vApplicationMallocFailedHook(void)
{
    /* The malloc failed hook is enabled by setting
    configUSE_MALLOC_FAILED_HOOK to 1 in FreeRTOSConfig.h.

    Called if a call to pvPortMalloc() fails because there is insufficient
    free memory available in the FreeRTOS heap.  pvPortMalloc() is called
    internally by FreeRTOS API functions that create tasks, queues, software
    timers, and semaphores.  The size of the FreeRTOS heap is set by the
    configTOTAL_HEAP_SIZE configuration constant in FreeRTOSConfig.h. */
    for (;;)
        ;
}

/*!
 * @brief Stack overflow hook.
栈溢出
 */
/* Halt execution after FreeRTOS reports a task stack overflow / FreeRTOS 报告任务栈溢出后停止执行 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)pcTaskName;
    (void)xTask;

    /* Run time stack overflow checking is performed if
    configconfigCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2.  This hook
    function is called if a stack overflow is detected.  pxCurrentTCB can be
    inspected in the debugger if the task name passed into this function is
    corrupt. */
    for (;;)
        ;
}

/*!
 * @brief Idle hook.
空闲任务函数
 */
/* Read the remaining heap when the idle task runs / 空闲任务运行时读取剩余堆空间 */
void vApplicationIdleHook(void)
{
    volatile size_t xFreeStackSpace; /* FreeRTOS heap bytes still available / FreeRTOS 堆中仍可用的字节数 */

    /* The idle task hook is enabled by setting configUSE_IDLE_HOOK to 1 in
    FreeRTOSConfig.h.

    This function is called on each cycle of the idle task.  In this case it
    does nothing useful, other than report the amount of FreeRTOS heap that
    remains unallocated. */
    xFreeStackSpace = xPortGetFreeHeapSize();

    if (xFreeStackSpace > 100)
    {
        /* By now, the kernel has allocated everything it is going to, so
        if there is a lot of heap remaining unallocated then
        the value of configTOTAL_HEAP_SIZE in FreeRTOSConfig.h can be
        reduced accordingly. */
    }
}
