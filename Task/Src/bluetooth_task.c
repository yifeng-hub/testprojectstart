/*============================================================================
 * File   : Task/Src/bluetooth_task.c
 * 说明   : 蓝牙模块 MX-01P 的非阻塞串口收发与连接状态管理任务。
 * 架构   :
 *   1. 连接检测：通过 Bluetooth_IsConnected() 读取连接状态（后续改板切换至 MX-01P Pin7 LINK 引脚）；
 *   2. TX：LPUART4 + SDK 中断发送，Bluetooth_Send() 启动后立即返回；
 *   3. RX：DMA0_CH1 循环写入 512 字节环形缓冲，任务 10ms 周期快取；
 *   4. 拼包：用 10ms 空闲超时判断一包结束，再交给协议层 Bluetooth_HandleRxPacket() 处理。
 *============================================================================*/

#include "bluetooth_task.h"
#include "bluetooth.h"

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

/* 蓝牙 RX DMA0 通道配置（DMA0_CH0 预留给 ADC，这里使用 DMA0_CH1） */
#define BT_RX_DMA_BASE            DMA0
#define BT_RX_DMA_CHANNEL         1U
#define BT_RX_DMA_REQUEST         kDma0RequestLPUART4Rx
#define BT_RX_DMA_RING_SIZE       512U

/* 非阻塞接收空闲判帧时间 (ms)：距最后一个字节超过此时间则认为一包收完整 */
#define BT_RX_IDLE_MS             10U

/* 蓝牙任务参数（10ms 周期轮询，收发全程微秒级非阻塞） */
#define BLUETOOTH_TASK_STACK      384U
#define BLUETOOTH_TASK_PRIORITY   (tskIDLE_PRIORITY + 1U)
#define BLUETOOTH_TASK_PERIOD_MS  10U
#define BLUETOOTH_STATUS_REPORT_MS 1000U

/*============================================================================
 * 全局收发缓冲区与连接状态变量
 * 额外多 1 字节用于写入字符串结束符 '\0'，便于在 Watch 窗口按字符串查看。
 * g_bt_tx_len / g_bt_rx_len 分别记录最近一次实际收发的字节数。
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

/*============================================================================
 * DMA 循环接收状态
 * s_rx_dma_ring: DMA 硬件循环写入的环形缓冲区
 * s_rx_dma_read_idx: 软件读指针，读取后自动环形前进
 *============================================================================*/
static uint8_t s_rx_dma_ring[BT_RX_DMA_RING_SIZE];
static size_t s_rx_dma_read_idx = 0U;

/*============================================================================
 * 非阻塞拼包暂存区
 * s_rx_acc: 从 DMA 环形缓冲取出的字节先在这里累积
 * s_rx_acc_len: 当前暂存字节数
 * s_rx_last_tick: 最近一次收到新字节的 tick，用于 10ms 空闲判帧
 *============================================================================*/
static uint8_t s_rx_acc[BT_RX_BUF_SIZE];
static size_t s_rx_acc_len       = 0U;
static TickType_t s_rx_last_tick = 0U;

/**
 * @brief LPUART4 异步发送完成回调
 * @note  接收走 DMA，不依赖此回调；这里只处理 TX 完成事件，
 *        清掉 s_tx_busy 以便 Bluetooth_Send() 能启动下一包发送。
 */
static void uart_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)
{
    (void)base;
    (void)handle;
    (void)userData;

    /* 一包数据发送完成后释放忙标记 */
    if (status == kStatus_LPUART_TxIdle)
    {
        s_tx_busy = false;
    }
}

/**
 * @brief 配置 DMA0_CH1 循环接收 LPUART4 RX 数据
 * @note  DMA0 全局初始化已由 BOARD_InitHardware() 完成，这里只配置通道 1；
 *        major loop 使用 back-to-back 循环偏移，硬件持续把串口字节写入 s_rx_dma_ring。
 */
static void bt_rx_dma_init(void)
{
    edma_transfer_config_t transferConfig;

    s_rx_dma_read_idx = 0U;
    s_rx_acc_len      = 0U;
    (void)memset(s_rx_dma_ring, 0, sizeof(s_rx_dma_ring));

    /* DMA0 已由 BOARD_InitHardware() 完成全局初始化，此处仅配置 CH1 循环接收 */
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

/**
 * @brief 从 DMA 环形缓冲区读取已经收到的字节
 * @param dst     输出缓冲区
 * @param max_len 最多读取字节数
 * @return 实际读取字节数
 * @note  write_idx 由 DMA 剩余 major loop 计数反推；读写指针相同表示无新数据。
 */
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

    /* 根据剩余传输次数反推 DMA 当前写指针 */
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

/**
 * @brief 初始化 LPUART4：引脚、时钟、115200-8N1、中断发送句柄与 DMA 循环接收
 * @return true: 初始化成功；false: LPUART 初始化失败
 */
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

/**
 * @brief 查询蓝牙连接状态
 */
bool Bluetooth_IsConnected(void)
{
    return (LinkPin == 1U);
}

/**
 * @brief 查询异步发送是否忙
 * @return true: 上一包还在发送；false: 可以发起新的发送
 */
bool Bluetooth_IsTxBusy(void)
{
    return s_tx_busy;
}

/**
 * @brief 非阻塞发送一包数据
 * @param data 待发送数据（字符串或二进制均可）
 * @param len  字节数，范围 1 ~ BT_TX_BUF_SIZE
 * @return true: 已交给 LPUART 后台发送；false: 参数错误/未初始化/上一包未发完
 * @note  数据会先拷贝到静态 g_bt_tx_buf，发送完成前调用方可释放自己的缓冲区。
 */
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

/**
 * @brief 非阻塞接收一包完整数据
 * @param buf     输出缓冲区；NULL 表示只写入全局 g_bt_rx_buf
 * @param max_len buf 的容量
 * @return 0: 暂无完整包；>0: 本次完整包的字节数
 * @note  空闲超过 BT_RX_IDLE_MS（10ms）或暂存区满即认为一包结束。
 */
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
 * @brief 蓝牙任务主体：10ms 周期判断连接状态并执行非阻塞收发
 * @note  初始化失败时任务自行删除；启动后等待 500ms 让蓝牙模块上电稳定。
 */
static void Bluetooth_Task(void *argument)
{
    (void)argument;

    /* 初始化 LPUART4 与 DMA 循环接收；失败则任务退出 */
    if (!BluetoothInit())
    {
        vTaskDelete(NULL);
    }

    /* 等待 MX-01P 模组上电稳定 */
    vTaskDelay(pdMS_TO_TICKS(500U));

    bool was_connected       = false;
    bool pending_status      = false;   //待发送状态上报标记
    bool pending_warning     = false;
    TickType_t last_tx_tick  = xTaskGetTickCount();
    TickType_t wake          = last_tx_tick;

    for (;;)
    {
        /* 1. 判断蓝牙连接状态（LinkPin == 1 表示已连接，刚连接时立即触发一次初始状态上报） */
        bool connected = (LinkPin == 1U);
        if (connected && !was_connected)
        {
            pending_status  = true;
            pending_warning = false;
        }
        else if (!connected && was_connected)
        {
            pending_status  = false;
            pending_warning = false;
        }
        was_connected = connected;

        /* 2. 非阻塞接收：始终排空 DMA 环形缓冲，已连接时交给协议层解析 */
        size_t rx_len = Bluetooth_Receive(g_bt_rx_buf, BT_RX_BUF_SIZE);
        if (connected && (rx_len > 0U))
        {
            bt_rx_result_t rx_res = Bluetooth_HandleRxPacket(g_bt_rx_buf, rx_len, NULL);
            if (rx_res == BT_RX_INVALID_DATA)
            {
                pending_warning = true;
            }
            else if (rx_res == BT_RX_CMD_OK)
            {
                pending_status = true;
            }
        }

        /* 3. 已连接状态下，按周期触发状态上报 */
        if (connected && ((xTaskGetTickCount() - last_tx_tick) >= pdMS_TO_TICKS(BLUETOOTH_STATUS_REPORT_MS)))
        {
            pending_status = true;
        }

        /* 4. 非阻塞发送调度：仅在已连接且发送通道空闲时发送一包，避免冲突丢包 */
        if (connected && !Bluetooth_IsTxBusy())
        {
            if (pending_warning)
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

/**
 * @brief 创建蓝牙任务
 * @return true: 创建成功；false: 创建失败
 */
bool Bluetooth_TaskCreate(void)
{
    return xTaskCreate(Bluetooth_Task, "BluetoothTask", BLUETOOTH_TASK_STACK,
                       NULL, BLUETOOTH_TASK_PRIORITY, NULL) == pdPASS;
}
