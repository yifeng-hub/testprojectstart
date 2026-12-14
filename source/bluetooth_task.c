#include "bluetooth_task.h"

#include <stdint.h>
#include <string.h>

#include "fsl_clock.h"
#include "fsl_edma.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"
#include "fsl_reset.h"

#include "FreeRTOS.h"
#include "task.h"

/* 蓝牙硬件引脚与串口定义（对应原理图 MCXA175VLH -> MX-01P） */
#define BT_UART_BASE              LPUART4
#define BT_UART_INSTANCE          4U
#define BT_UART_PORT              PORT3
#define BT_UART_TX_PIN            27U     /* P3_27 (Pin 34): MCU_UART4_TX */
#define BT_UART_RX_PIN            28U     /* P3_28 (Pin 33): MCU_UART4_RX */
#define BT_UART_BAUD              115200U /* MX-01P 出厂默认波特率 115200bps */

/* 蓝牙 RX DMA0 通道配置（DMA0_CH0 已被电量计 ADC1 使用，这里使用 DMA0_CH1） */
#define BT_RX_DMA_BASE            DMA0
#define BT_RX_DMA_CHANNEL         1U
#define BT_RX_DMA_REQUEST         kDma0RequestLPUART4Rx
#define BT_RX_DMA_RING_SIZE       256U

/* 非阻塞接收空闲判帧时间 (ms)：距最后一个字节超过此时间则认为一包收完整 */
#define BT_RX_IDLE_MS             10U

/* 蓝牙任务参数（1ms 周期轮询，收发全程微秒级非阻塞） */
#define BLUETOOTH_TASK_STACK      512U
#define BLUETOOTH_TASK_PRIORITY   (tskIDLE_PRIORITY + 1U)
#define BLUETOOTH_TASK_PERIOD_MS  1U
#define BLUETOOTH_TEST_TX_MS      1000U

uint8_t g_bt_tx_buf[BT_TX_BUF_SIZE + 1U];
size_t  g_bt_tx_len = 0U;
uint8_t g_bt_rx_buf[BT_RX_BUF_SIZE + 1U];
size_t  g_bt_rx_len = 0U;

static lpuart_handle_t s_uart;
static volatile bool s_tx_busy = false;
static bool s_uart_ready       = false;
static bluetooth_packet_handler_t s_packet_handler = NULL;

/* DMA0_CH1 循环接收环形缓冲区及软件读指针 */
static uint8_t s_rx_dma_ring[BT_RX_DMA_RING_SIZE];
static size_t s_rx_dma_read_idx = 0U;

/* 非阻塞拼包暂存区 */
static uint8_t s_rx_acc[BT_RX_BUF_SIZE];
static size_t s_rx_acc_len       = 0U;
static TickType_t s_rx_last_tick = 0U;

static void uart_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)
{
    (void)base;
    (void)handle;
    (void)userData;

    if (status == kStatus_LPUART_TxIdle)
    {
        s_tx_busy = false;
    }
}

static void bt_rx_dma_init(void)
{
    edma_transfer_config_t transferConfig;

    s_rx_dma_read_idx = 0U;
    s_rx_acc_len      = 0U;
    (void)memset(s_rx_dma_ring, 0, sizeof(s_rx_dma_ring));

    /* DMA0 已由 BOARD_InitPeripherals() 完成全局初始化，此处仅配置 CH1 循环接收 */
    EDMA_DisableChannelRequest(BT_RX_DMA_BASE, BT_RX_DMA_CHANNEL);
    EDMA_ResetChannel(BT_RX_DMA_BASE, BT_RX_DMA_CHANNEL);
    EDMA_SetChannelMux(BT_RX_DMA_BASE, BT_RX_DMA_CHANNEL, BT_RX_DMA_REQUEST);

    EDMA_PrepareTransfer(&transferConfig,
                         (void *)(uintptr_t)LPUART_GetDataRegisterAddress(BT_UART_BASE),
                         sizeof(uint8_t),
                         (void *)(uintptr_t)s_rx_dma_ring,
                         sizeof(uint8_t),
                         sizeof(uint8_t),
                         sizeof(s_rx_dma_ring),
                         kEDMA_PeripheralToMemory);
    EDMA_SetTransferConfig(BT_RX_DMA_BASE, BT_RX_DMA_CHANNEL, &transferConfig, NULL);
    EDMA_SetMajorOffsetConfig(BT_RX_DMA_BASE,
                              BT_RX_DMA_CHANNEL,
                              0,
                              -(int32_t)sizeof(s_rx_dma_ring));
    EDMA_EnableAutoStopRequest(BT_RX_DMA_BASE, BT_RX_DMA_CHANNEL, false);
    EDMA_EnableChannelRequest(BT_RX_DMA_BASE, BT_RX_DMA_CHANNEL);

    LPUART_EnableRxDMA(BT_UART_BASE, true);
}

static size_t bt_dma_ring_read(uint8_t *dst, size_t max_len)
{
    if ((dst == NULL) || (max_len == 0U))
    {
        return 0U;
    }

    /* 若硬件出现接收溢出，及时清除标志避免后续 RX DMA 请求停滞 */
    if ((LPUART_GetStatusFlags(BT_UART_BASE) & (uint32_t)kLPUART_RxOverrunFlag) != 0U)
    {
        (void)LPUART_ClearStatusFlags(BT_UART_BASE, (uint32_t)kLPUART_RxOverrunFlag);
    }

    uint32_t remaining = EDMA_GetRemainingMajorLoopCount(BT_RX_DMA_BASE, BT_RX_DMA_CHANNEL);
    size_t write_idx   = (sizeof(s_rx_dma_ring) - remaining) % sizeof(s_rx_dma_ring);
    size_t count       = 0U;

    while ((s_rx_dma_read_idx != write_idx) && (count < max_len))
    {
        dst[count++]      = s_rx_dma_ring[s_rx_dma_read_idx];
        s_rx_dma_read_idx = (s_rx_dma_read_idx + 1U) % sizeof(s_rx_dma_ring);
    }

    return count;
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

    /* 3. 创建异步发送句柄（仅 TX 使用中断），并启动 DMA0_CH1 循环接收 */
    s_tx_busy = false;
    LPUART_TransferCreateHandle(BT_UART_BASE, &s_uart, uart_callback, NULL);
    bt_rx_dma_init();

    s_uart_ready = true;
    return true;
}

void Bluetooth_SetPacketHandler(bluetooth_packet_handler_t handler)
{
    s_packet_handler = handler;
}

bool Bluetooth_IsTxBusy(void)
{
    return s_tx_busy;
}

bool Bluetooth_Send(const void *data, size_t len)
{
    if (!s_uart_ready || (data == NULL) || (len == 0U) || (len > BT_TX_BUF_SIZE))
    {
        return false;
    }

    taskENTER_CRITICAL();
    if (s_tx_busy)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    s_tx_busy = true;
    taskEXIT_CRITICAL();

    /* 拷贝到静态发送缓冲区（支持调用方传栈变量或 g_bt_tx_buf），异步发完前保持有效 */
    (void)memmove(g_bt_tx_buf, data, len);
    g_bt_tx_buf[len] = '\0';
    g_bt_tx_len      = len;

    lpuart_transfer_t xfer = {
        .data     = g_bt_tx_buf,
        .dataSize = len,
    };

    if (LPUART_TransferSendNonBlocking(BT_UART_BASE, &s_uart, &xfer) != kStatus_Success)
    {
        s_tx_busy = false;
        return false;
    }

    return true;
}

size_t Bluetooth_Receive(void *buf, size_t max_len)
{
    if (!s_uart_ready)
    {
        return 0U;
    }

    /* 1. 非阻塞快取：将 DMA 环形缓冲区的新字节追加到暂存区 */
    if (s_rx_acc_len < BT_RX_BUF_SIZE)
    {
        size_t got = bt_dma_ring_read(&s_rx_acc[s_rx_acc_len], BT_RX_BUF_SIZE - s_rx_acc_len);
        if (got > 0U)
        {
            s_rx_acc_len  += got;
            s_rx_last_tick = xTaskGetTickCount();
        }
    }

    /* 2. 未收到数据或未满且空闲未超 BT_RX_IDLE_MS：说明包未收完，直接返回 0 不阻塞 */
    if (s_rx_acc_len == 0U)
    {
        return 0U;
    }

    TickType_t idle_ticks = xTaskGetTickCount() - s_rx_last_tick;
    if ((s_rx_acc_len < BT_RX_BUF_SIZE) && (idle_ticks < pdMS_TO_TICKS(BT_RX_IDLE_MS)))
    {
        return 0U;
    }

    /* 3. 一包收完整：同步到全局 g_bt_rx_buf 并返回完整长度 */
    size_t total_len = s_rx_acc_len;
    (void)memcpy(g_bt_rx_buf, s_rx_acc, total_len);
    g_bt_rx_buf[total_len] = '\0';
    g_bt_rx_len            = total_len;
    s_rx_acc_len           = 0U;

    if ((buf != NULL) && (max_len > 0U))
    {
        size_t out_len = (total_len > max_len) ? max_len : total_len;
        if ((uint8_t *)buf != g_bt_rx_buf)
        {
            (void)memcpy(buf, g_bt_rx_buf, out_len);
            if (out_len < max_len)
            {
                ((uint8_t *)buf)[out_len] = '\0';
            }
        }
        return out_len;
    }

    return total_len;
}

/**
 * @brief 蓝牙任务主体：1ms 周期非阻塞收发
 */
static void Bluetooth_Task(void *argument)
{
    (void)argument;

    if (!BluetoothInit())
    {
        vTaskDelete(NULL);
    }

    vTaskDelay(pdMS_TO_TICKS(500U));

    TickType_t last_tx_tick = xTaskGetTickCount();
    TickType_t wake         = last_tx_tick;

    for (;;)
    {
        /* 示例：每 1000ms 非阻塞发送一次查询命令 */
        if ((xTaskGetTickCount() - last_tx_tick) >= pdMS_TO_TICKS(BLUETOOTH_TEST_TX_MS))
        {
            static const char kTestCmd[] = "AT+NAME=TAIXITEST\r\n";
            if (Bluetooth_Send(kTestCmd, sizeof(kTestCmd) - 1U))
            {
                last_tx_tick = xTaskGetTickCount();
            }
        }

        /* 每 1ms 非阻塞拉取 DMA 接收缓冲：未收完整返回 0，完整时返回整包字节数 */
        size_t rx_len = Bluetooth_Receive(g_bt_rx_buf, BT_RX_BUF_SIZE);
        if ((rx_len > 0U) && (s_packet_handler != NULL))
        {
            s_packet_handler(g_bt_rx_buf, rx_len);
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(BLUETOOTH_TASK_PERIOD_MS));
    }
}

bool Bluetooth_TaskCreate(void)
{
    return xTaskCreate(Bluetooth_Task, "Bluetooth_Task", BLUETOOTH_TASK_STACK, NULL, BLUETOOTH_TASK_PRIORITY, NULL) == pdPASS;
}
