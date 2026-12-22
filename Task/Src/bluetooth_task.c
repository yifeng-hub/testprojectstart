/*============================================================================
 * File   : Task/Src/bluetooth_task.c
 * 说明   : 蓝牙模块 MX-01P 的非阻塞串口收发与 TransitX App v2.8.2 调度任务。
 * 架构   :
 *   1. 连接检测：通过 LinkPin == 1U 判断连接状态；
 *   2. TX：LPUART4 + SDK 中断发送，Bluetooth_Send() 启动后立即返回（896B 缓冲，单包全量 JSON）；
 *   3. RX：DMA0_CH1 循环写入 512 字节环形缓冲，任务 10ms 周期快取；
 *   4. 拼包与调度：支持 App 心跳驱动（set_heart 1/2 立即回包）、set_mode 立即确认、
 *      面板按键变更即时推送，以及未收到心跳前的 1s 定时状态上报兜底。
 *============================================================================*/

#include "bluetooth_task.h"
#include "bluetooth.h"

#include <stdint.h>
#include <string.h>

#include "fsl_clock.h"
#include "fsl_edma.h"
#include "fsl_gpio.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"
#include "fsl_reset.h"

#include "FreeRTOS.h"
#include "task.h"

/* 蓝牙硬件引脚与串口定义（对应原理图 MCXA175VLH -> MX-01P） */
#define BT_UART_BASE               LPUART4
#define BT_UART_INSTANCE           4U
#define BT_UART_PORT               PORT3
#define BT_UART_TX_PIN             27U     /* P3_27 (Pin 34): MCU_UART4_TX */
#define BT_UART_RX_PIN             28U     /* P3_28 (Pin 33): MCU_UART4_RX */
#define BT_UART_BAUD               115200U /* MX-01P 出厂默认波特率 115200bps */
#define BT_LINK_PORT               PORT3
#define BT_LINK_GPIO               GPIO3
#define BT_LINK_PIN                13U     /* P3_13 (Pin 37): BLE_LINK，高电平已连接，低电平未连接 */

/* 蓝牙 RX DMA0 通道配置（DMA0_CH0 预留给 ADC，这里使用 DMA0_CH1） */
#define BT_RX_DMA_BASE             DMA0
#define BT_RX_DMA_CHANNEL          1U
#define BT_RX_DMA_REQUEST          kDma0RequestLPUART4Rx
#define BT_RX_DMA_RING_SIZE        512U

/* 非阻塞接收空闲判帧时间 (ms)：距最后一个字节超过此时间则认为一包收完整 */
#define BT_RX_IDLE_MS              10U

/* 蓝牙任务参数（10ms 周期轮询，收发全程微秒级非阻塞） */
#define BLUETOOTH_TASK_STACK       512U
#define BLUETOOTH_TASK_PRIORITY    (tskIDLE_PRIORITY + 1U)
#define BLUETOOTH_TASK_PERIOD_MS   10U
#define BLUETOOTH_STATUS_REPORT_MS 1000U

/*============================================================================
 * 全局收发缓冲区与连接状态变量
 * 额外多 1 字节用于写入字符串结束符 '\0'，便于在 Watch 窗口按字符串查看。
 * LinkPin = 1 表示已连接，0 表示未连接（当前默认置 1）。
 *============================================================================*/
uint8_t g_bt_tx_buf[BT_TX_BUF_SIZE + 1U];
size_t  g_bt_tx_len = 0U;
uint8_t g_bt_rx_buf[BT_RX_BUF_SIZE + 1U];
size_t  g_bt_rx_len = 0U;
uint8_t LinkPin     = 1U;

/* LPUART4 传输句柄；s_tx_busy 标记异步发送是否进行中；s_uart_ready 标记初始化完成 */
static lpuart_handle_t s_uart;
static volatile bool s_tx_busy = false;
static bool s_uart_ready       = false;

/* DMA 循环接收状态 */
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
    const port_pin_config_t linkPinCfg = {
        .pullSelect  = kPORT_PullDown,
        .mux         = kPORT_MuxAlt0,
        .inputBuffer = kPORT_InputBufferEnable,
    };
    const gpio_pin_config_t linkGpioCfg = {
        .pinDirection = kGPIO_DigitalInput,
        .outputLogic  = 0U,
    };
    lpuart_config_t config;

    CLOCK_EnableClock(kCLOCK_GatePORT3);
    CLOCK_EnableClock(kCLOCK_GateGPIO3);
    RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);

    PORT_SetPinConfig(BT_UART_PORT, BT_UART_TX_PIN, &uartPins);
    PORT_SetPinConfig(BT_UART_PORT, BT_UART_RX_PIN, &uartPins);
    PORT_SetPinConfig(BT_LINK_PORT, BT_LINK_PIN, &linkPinCfg);
    GPIO_PinInit(BT_LINK_GPIO, BT_LINK_PIN, &linkGpioCfg);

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

    s_tx_busy = false;
    LPUART_TransferCreateHandle(BT_UART_BASE, &s_uart, uart_callback, NULL);
    bt_rx_dma_init();

    s_uart_ready = true;
    return true;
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

    if (s_rx_acc_len < BT_RX_BUF_SIZE)
    {
        size_t got = bt_dma_ring_read(&s_rx_acc[s_rx_acc_len], BT_RX_BUF_SIZE - s_rx_acc_len);
        if (got > 0U)
        {
            s_rx_acc_len  += got;
            s_rx_last_tick = xTaskGetTickCount();
        }
    }

    if (s_rx_acc_len == 0U)
    {
        return 0U;
    }

    TickType_t idle_ticks = xTaskGetTickCount() - s_rx_last_tick;
    if ((s_rx_acc_len < BT_RX_BUF_SIZE) && (idle_ticks < pdMS_TO_TICKS(BT_RX_IDLE_MS)))
    {
        return 0U;
    }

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

static void Bluetooth_Task(void *argument)
{
    (void)argument;

    if (!BluetoothInit())
    {
        vTaskDelete(NULL);
    }

    /* 等待 MX-01P 模组上电稳定 */
    vTaskDelay(pdMS_TO_TICKS(500U));

    bool was_connected        = false;
    bool app_heartbeat_active = false;
    bool pending_status       = false;
    bool pending_warning      = false;
    bt_rx_result_t pending_mgmt = BT_RX_IGNORED;
    TickType_t last_tx_tick   = xTaskGetTickCount();
    TickType_t wake           = last_tx_tick;

    for (;;)
    {
        /* 1. 判断蓝牙连接状态（P3_13 高电平已连接，低电平未连接） */
        bool connected = (GPIO_PinRead(BT_LINK_GPIO, BT_LINK_PIN) != 0U);
        if (connected && !was_connected)
        {
            app_heartbeat_active = false;
            pending_status       = true;
            pending_warning      = false;
            pending_mgmt         = BT_RX_IGNORED;
        }
        else if (!connected && was_connected)
        {
            app_heartbeat_active = false;
            pending_status       = false;
            pending_warning      = false;
            pending_mgmt         = BT_RX_IGNORED;
        }
        was_connected = connected;

        /* 2. 非阻塞接收与协议分发 */
        size_t rx_len = Bluetooth_Receive(g_bt_rx_buf, BT_RX_BUF_SIZE);
        if (connected && (rx_len > 0U))
        {
            bt_rx_result_t rx_res = Bluetooth_HandleRxPacket(g_bt_rx_buf, rx_len, NULL);
            switch (rx_res)
            {
                case BT_RX_HEART:
                    app_heartbeat_active = true;
                    pending_status       = true;
                    break;
                case BT_RX_CMD_OK:
                    pending_status       = true;
                    break;
                case BT_RX_REPLY_SN:
                case BT_RX_REPLY_TORQUE:
                case BT_RX_REPLY_CALIBRATE:
                case BT_RX_REPLY_SHUTDOWN:
                    pending_mgmt = rx_res;
                    break;
                case BT_RX_INVALID_DATA:
                    pending_warning = true;
                    break;
                default:
                    break;
            }
        }

        /* 3. 本地面板按键改变模式/挡位时，立即主动推送一包全量状态给 App */
        if (connected && Bluetooth_PollPanelChanged())
        {
            pending_status = true;
        }

        /* 4. 兜底周期上报：未收到 App 心跳前（如调试助手测试）每 1s 上报一次 */
        if (connected && !app_heartbeat_active &&
            ((xTaskGetTickCount() - last_tx_tick) >= pdMS_TO_TICKS(BLUETOOTH_STATUS_REPORT_MS)))
        {
            pending_status = true;
        }

        /* 5. 非阻塞发送调度：按优先级每次仅发一包，避免覆盖异步发送缓冲 */
        if (connected && !Bluetooth_IsTxBusy())
        {
            if (pending_mgmt != BT_RX_IGNORED)
            {
                bool sent = false;
                if (pending_mgmt == BT_RX_REPLY_SN)
                {
                    sent = Bluetooth_SendSnReply();
                }
                else if (pending_mgmt == BT_RX_REPLY_TORQUE)
                {
                    sent = Bluetooth_SendTorqueReply();
                }
                else if (pending_mgmt == BT_RX_REPLY_CALIBRATE)
                {
                    sent = Bluetooth_SendCalibrateReply(Bluetooth_GetLastActionResult());
                }
                else if (pending_mgmt == BT_RX_REPLY_SHUTDOWN)
                {
                    sent = Bluetooth_SendShutdownReply(Bluetooth_GetLastActionResult());
                }
                if (sent)
                {
                    pending_mgmt = BT_RX_IGNORED;
                }
            }
            else if (pending_warning)
            {
                if (Bluetooth_SendWarning("invalid_data"))
                {
                    pending_warning = false;
                }
            }
            else if (pending_status)
            {
                if (Bluetooth_SendCurrentStatus())
                {
                    pending_status = false;
                    last_tx_tick   = xTaskGetTickCount();
                }
            }
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(BLUETOOTH_TASK_PERIOD_MS));
    }
}

bool Bluetooth_TaskCreate(void)
{
    return xTaskCreate(Bluetooth_Task, "BluetoothTask", BLUETOOTH_TASK_STACK,
                       NULL, BLUETOOTH_TASK_PRIORITY, NULL) == pdPASS;
}
