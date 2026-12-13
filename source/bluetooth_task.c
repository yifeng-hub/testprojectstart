#include "bluetooth_task.h"

#include <stdint.h>
#include <string.h>

#include "fsl_clock.h"
#include "fsl_debug_console.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"
#include "fsl_reset.h"

#include "FreeRTOS.h"
#include "task.h"

/* 蓝牙硬件引脚定义（对应原理图 MCXA175VLH -> MX-01P） */
#define BT_UART_BASE            LPUART4
#define BT_UART_INSTANCE        4U
#define BT_UART_PORT            PORT3
#define BT_UART_TX_PIN          27U     /* P3_27 (Pin 34): MCU_UART4_TX */
#define BT_UART_RX_PIN          28U     /* P3_28 (Pin 33): MCU_UART4_RX */
#define BT_UART_BAUD            115200U /* MX-01P 出厂默认波特率 115200bps */

#define BT_RING_BUF_SIZE        256U
#define BT_RX_LINE_MAX          64U

/* 蓝牙任务参数 */
#define BLUETOOTH_TASK_STACK      512U
#define BLUETOOTH_TASK_PRIORITY   (tskIDLE_PRIORITY + 1U)
#define BLUETOOTH_TASK_PERIOD_MS  1000U

char g_bt_name[32];

static lpuart_handle_t s_uart;
static uint8_t s_ring[BT_RING_BUF_SIZE];
static char s_bt_rx_raw[BT_RX_LINE_MAX]; /* 保存最近一次原始回包，便于调试观察 */

static void uart_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)
{
    (void)base;
    (void)handle;
    (void)status;
    (void)userData;
}

static size_t bt_ring_read(uint8_t *dst, size_t max_len)
{
    size_t avail = LPUART_TransferGetRxRingBufferLength(BT_UART_BASE, &s_uart);
    if ((avail == 0U) || (max_len == 0U))
    {
        return 0U;
    }

    if (avail > max_len)
    {
        avail = max_len;
    }

    lpuart_transfer_t xfer = {
        .data     = dst,
        .dataSize = avail,
    };
    size_t received = 0U;
    (void)LPUART_TransferReceiveNonBlocking(BT_UART_BASE, &s_uart, &xfer, &received);
    return received;
}

static void bt_ring_flush(void)
{
    uint8_t dump[32];
    while (bt_ring_read(dump, sizeof(dump)) > 0U)
    {
    }
}

bool BluetoothInit(void)
{
    const port_pin_config_t uartPins = {
        .pullSelect  = kPORT_PullUp,
        .mux         = kPORT_MuxAlt3,
        .inputBuffer = kPORT_InputBufferEnable,
    };
    lpuart_config_t config;

    /* 1. 配置 LPUART4 引脚 (P3_27 TX / P3_28 RX, Alt3) */
    PORT_SetPinConfig(BT_UART_PORT, BT_UART_TX_PIN, &uartPins);
    PORT_SetPinConfig(BT_UART_PORT, BT_UART_RX_PIN, &uartPins);

    /* 2. 配置 LPUART4 时钟与串口参数 */
    RESET_ReleasePeripheralReset(kLPUART4_RST_SHIFT_RSTn);
    CLOCK_AttachClk(kFRO_HF_DIV_to_LPUART4);
    CLOCK_SetClockDiv(kCLOCK_DivLPUART4, 1U);

    LPUART_GetDefaultConfig(&config);
    config.baudRate_Bps = BT_UART_BAUD;
    config.enableTx     = true;
    config.enableRx     = true;

    if (LPUART_Init(BT_UART_BASE, &config, CLOCK_GetLpuartClkFreq(BT_UART_INSTANCE)) != kStatus_Success)
    {
        return false;
    }

    /* 3. 创建异步传输句柄并启动环形接收缓冲区 */
    LPUART_TransferCreateHandle(BT_UART_BASE, &s_uart, uart_callback, NULL);
    LPUART_TransferStartRingBuffer(BT_UART_BASE, &s_uart, s_ring, sizeof(s_ring));

    return true;
}

bool Bluetooth_QueryName(char *name_buf, size_t buf_size, uint32_t timeout_ms)
{
    static const uint8_t kCmdQueryName[] = "AT+NAME?\r\n";

    if ((name_buf == NULL) || (buf_size < 2U))
    {
        return false;
    }

    /* 清空历史残留字节（例如上电时的 +READY\r\n） */
    bt_ring_flush();
    (void)memset(s_bt_rx_raw, 0, sizeof(s_bt_rx_raw));

    /* 发送查询设备名称指令：AT+NAME?\r\n */
    if (LPUART_WriteBlocking(BT_UART_BASE, kCmdQueryName, sizeof(kCmdQueryName) - 1U) != kStatus_Success)
    {
        return false;
    }

    /* 轮询环形缓冲区直到收到 "\r\n" 或超时 */
    size_t rx_len = 0U;
    uint32_t elapsed_ms = 0U;

    while (elapsed_ms < timeout_ms)
    {
        if (rx_len < (sizeof(s_bt_rx_raw) - 1U))
        {
            size_t got = bt_ring_read((uint8_t *)&s_bt_rx_raw[rx_len],
                                      sizeof(s_bt_rx_raw) - 1U - rx_len);
            rx_len += got;
            s_bt_rx_raw[rx_len] = '\0';

            if (strstr(s_bt_rx_raw, "\r\n") != NULL)
            {
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10U));
        elapsed_ms += 10U;
    }

    /* 解析响应：手册格式为 "+NAME: string\r\n"（兼容无空格的 "+NAME:string\r\n"） */
    const char *tag = strstr(s_bt_rx_raw, "+NAME:");
    if (tag == NULL)
    {
        return false;
    }

    const char *start = tag + 6U;
    while (*start == ' ')
    {
        start++;
    }

    const char *end = strstr(start, "\r\n");
    size_t name_len = (end != NULL) ? (size_t)(end - start) : strlen(start);
    if (name_len >= buf_size)
    {
        name_len = buf_size - 1U;
    }

    (void)memcpy(name_buf, start, name_len);
    name_buf[name_len] = '\0';
    return (name_len > 0U);
}

static void Bluetooth_Task(void *argument)
{
    (void)argument;

    if (!BluetoothInit())
    {
        PRINTF("[BT] LPUART4 init failed!\r\n");
        vTaskDelete(NULL);
    }

    /* 等待 MX-01P 上电启动完成（手册要求收到 +READY\r\n 后再发 AT 指令） */
    vTaskDelay(pdMS_TO_TICKS(500U));

    bool name_ok = false;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        if (!name_ok)
        {
            if (Bluetooth_QueryName(g_bt_name, sizeof(g_bt_name), 500U))
            {
                name_ok = true;
                PRINTF("[BT] Default Name: %s\r\n", g_bt_name);
            }
            else
            {
                PRINTF("[BT] Query name timeout/failed, raw=\"%s\"\r\n", s_bt_rx_raw);
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BLUETOOTH_TASK_PERIOD_MS));
    }
}

bool Bluetooth_TaskCreate(void)
{
    return xTaskCreate(Bluetooth_Task, "Bluetooth_Task", BLUETOOTH_TASK_STACK, NULL, BLUETOOTH_TASK_PRIORITY, NULL) == pdPASS;
}
