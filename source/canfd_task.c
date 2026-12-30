#include "canfd_task.h"
#include "bsp_canfd.h"

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

/* CANFD 接收回发任务参数 */
#define CANFD_TASK_STACK         512U
#define CANFD_TASK_PRIORITY      (tskIDLE_PRIORITY + 2U)
#define CANFD_TX_TIMEOUT_MS      50U    /* 单帧回发等待超时 */
#define CANFD_ECHO_ENABLE_BRS    true   /* 回发帧启用 BRS (1M/5M) */

/* 全局调试缓存：Debug Watch 中添加 g_canfd_echo 即可查看收发数据 */
volatile canfd_echo_debug_t g_canfd_echo;

static void canfd_task(void *argument)
{
    (void)argument;

    BSP_CanFd_Init();

    uint32_t rx_id  = 0U;
    bool     is_ext = false;
    uint8_t  rx_len = 0U;
    uint8_t  rx_buf[CANFD_MAX_PAYLOAD_LEN];

    for (;;)
    {
        /* 始终等待接收 MB0 报文 */
        if (BSP_CanFd_Receive(&rx_id, &is_ext, rx_buf, &rx_len))
        {
            /* 重新组装：11 位标准帧 ID = rx_id + 1，数据与长度原样回发 */
            uint32_t tx_id = (rx_id + 1U) & 0x7FFU;

            g_canfd_echo.rx_id = rx_id;
            g_canfd_echo.tx_id = tx_id;
            g_canfd_echo.len   = rx_len;
            for (uint8_t i = 0U; i < CANFD_MAX_PAYLOAD_LEN; i++)
            {
                g_canfd_echo.data[i] = (i < rx_len) ? rx_buf[i] : 0U;
            }
            g_canfd_echo.rx_count++;

            if (BSP_CanFd_Send(tx_id,
                               false,
                               rx_buf,
                               rx_len,
                               CANFD_ECHO_ENABLE_BRS,
                               CANFD_TX_TIMEOUT_MS) == kStatus_Success)
            {
                g_canfd_echo.tx_ok_count++;
            }
        }
        else
        {
            /* 无新报文时短暂让出 CPU，保证其他任务正常运行 */
            vTaskDelay(1U);
        }
    }
}

bool CANFD_TaskCreate(void)
{
    return xTaskCreate(canfd_task, "CanFd", CANFD_TASK_STACK, NULL, CANFD_TASK_PRIORITY, NULL) == pdPASS;
}
