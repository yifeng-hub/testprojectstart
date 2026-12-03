#include "canfd_task.h"
#include "bsp_canfd.h"

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

/* CANFD 发送任务参数 */
#define CANFD_TASK_STACK         512U
#define CANFD_TASK_PRIORITY      (tskIDLE_PRIORITY + 2U)
#define CANFD_TX_PERIOD_MS       100U   /* 发送周期：100ms (10Hz) */
#define CANFD_TX_TIMEOUT_MS      50U    /* 单帧发送等待超时 */

/* 测试报文参数：标准帧 ID 0x123，数据长度 48 字节 (DLC = 0x0E)，开启 BRS (1M/5M) */
#define CANFD_TEST_TX_ID         0x123U
#define CANFD_TEST_PAYLOAD_LEN   48U
#define CANFD_TEST_ENABLE_BRS    true

static void canfd_task(void *argument)
{
    (void)argument;

    BSP_CanFd_Init();

    uint8_t payload[CANFD_TEST_PAYLOAD_LEN];
    for (uint8_t i = 0U; i < CANFD_TEST_PAYLOAD_LEN; i++)
    {
        payload[i] = i;
    }

    uint32_t seq = 0U;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        /* 前 4 字节填充递增帧序号，方便在 CAN 分析仪上观察连续发送状态 */
        payload[0] = (uint8_t)((seq >> 24U) & 0xFFU);
        payload[1] = (uint8_t)((seq >> 16U) & 0xFFU);
        payload[2] = (uint8_t)((seq >> 8U)  & 0xFFU);
        payload[3] = (uint8_t)(seq & 0xFFU);

        (void)BSP_CanFd_Send(CANFD_TEST_TX_ID,
                             false,
                             payload,
                             CANFD_TEST_PAYLOAD_LEN,
                             CANFD_TEST_ENABLE_BRS,
                             CANFD_TX_TIMEOUT_MS);

        seq++;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CANFD_TX_PERIOD_MS));
    }
}

bool CANFD_TaskCreate(void)
{
    return xTaskCreate(canfd_task, "CanFd", CANFD_TASK_STACK, NULL, CANFD_TASK_PRIORITY, NULL) == pdPASS;
}
