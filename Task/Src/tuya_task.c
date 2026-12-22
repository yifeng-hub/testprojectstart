#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "canfd_app.h"
#include "canfd_tx_task.h"
#include "fsl_clock.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"
#include "fsl_reset.h"
#include "local_mode_config.h"
#include "tuya_task.h"
#include "tuya_motor_ota.h"

enum
{
    TUYA_UART_INSTANCE = 4U,
    TUYA_TX_PIN = 27U,
    TUYA_RX_PIN = 28U,
    TUYA_BAUD = 9600U,
    TUYA_TASK_STACK = 384U,
    TUYA_HEADER_A = 0x55U,
    TUYA_HEADER_B = 0xAAU,
    TUYA_MCU_VERSION = 0x03U,
    TUYA_MODULE_VERSION = 0U,
    TUYA_HEADER_BYTES = 6U,
    TUYA_FRAME_OVERHEAD = 7U,
    TUYA_CMD_HEARTBEAT = 0U,
    TUYA_CMD_PRODUCT = 1U,
    TUYA_CMD_WORK_MODE = 2U,
    TUYA_CMD_NETWORK = 3U,
    TUYA_CMD_RESET_PAIRING = 4U,
    TUYA_CMD_DP_WRITE = 6U,
    TUYA_CMD_DP_REPORT = 7U,
    TUYA_CMD_DP_QUERY = 8U,
    TUYA_DP_STATUS = 0x65U,
    TUYA_DP_SETTINGS_QUERY = 0x67U,
    TUYA_DP_HEADER_BYTES = 4U,
    TUYA_STATUS_BYTES = 102U,
    TUYA_SETTINGS_BYTES = 102U,
    TUYA_RX_MAX = TUYA_FRAME_OVERHEAD + TUYA_MOTOR_OTA_OFFSET_BYTES + TUYA_MOTOR_OTA_CHUNK,
    TUYA_RING_BYTES = 512U,
    TUYA_RX_BUDGET = 64U,
    TUYA_GAP_MS = 100U,
    TUYA_PAIRING_ACK_TIMEOUT_MS = 1500U,
    TUYA_NOTIFY_RESET_PAIRING = (1U << 0U),
    TUYA_MOTOR_VERSION_WAIT_MS = 45000U,
    TUYA_MS_PER_SECOND = 1000U
};

typedef struct
{
    volatile uint32_t init_ok;
    volatile uint32_t rx_bytes;
    volatile uint32_t valid_frames;
    volatile uint32_t bad_frames;
    volatile uint32_t uart_errors;
    volatile uint32_t tx_frames;
    volatile uint32_t heartbeats;
    volatile uint32_t product_queries;
    volatile uint32_t work_mode_queries;
    volatile uint32_t network_reports;
    volatile uint32_t dp_queries;
    volatile uint32_t last_network;
    volatile uint32_t pairing_reset_sent;
    volatile uint32_t pairing_reset_ack;
    volatile uint32_t pairing_reset_rejected;
} tuya_diagnostics_t;

static tuya_diagnostics_t s_tuya_diag;
static lpuart_handle_t s_uart;
static uint8_t s_ring[TUYA_RING_BYTES];
static uint8_t s_rx[TUYA_RX_MAX];
static uint8_t s_tx[TUYA_FRAME_OVERHEAD + TUYA_DP_HEADER_BYTES + TUYA_STATUS_BYTES];
static uint16_t s_used;
static uint16_t s_expected;
static bool s_heartbeat_seen;
static volatile bool s_transmitting;
static volatile uint32_t s_rx_errors;
static TaskHandle_t s_tuya_task;
static bool s_pairing_initialized;
static bool s_pairing_reset_in_flight;
static uint32_t s_pairing_reset_ms;
static bool s_product_pending;
static uint32_t s_product_requested_ms;
static volatile bool s_dp_report_req;

static uint32_t tuya_now_ms(TickType_t tick)
{
    return (uint32_t)((uint64_t)tick * TUYA_MS_PER_SECOND / configTICK_RATE_HZ);
}

static void uart_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *context)
{
    (void)base;
    (void)handle;
    (void)context;
    if (status == kStatus_LPUART_TxIdle)
    {
        s_transmitting = false;
    }
    else if (status != kStatus_LPUART_RxIdle)
    {
        ++s_rx_errors;
    }
}

static bool init_uart(void)
{
    const port_pin_config_t pins = {
        .pullSelect = kPORT_PullUp,
        .mux = kPORT_MuxAlt3,
        .inputBuffer = kPORT_InputBufferEnable,
    };
    lpuart_config_t config;

    PORT_SetPinConfig(PORT3, TUYA_TX_PIN, &pins);
    PORT_SetPinConfig(PORT3, TUYA_RX_PIN, &pins);
    RESET_ReleasePeripheralReset(kLPUART4_RST_SHIFT_RSTn);
    CLOCK_AttachClk(kFRO_HF_DIV_to_LPUART4);
    CLOCK_SetClockDiv(kCLOCK_DivLPUART4, 1U);
    LPUART_GetDefaultConfig(&config);
    config.baudRate_Bps = TUYA_BAUD;
    config.enableTx = true;
    config.enableRx = true;
    if (LPUART_Init(LPUART4, &config, CLOCK_GetLpuartClkFreq(TUYA_UART_INSTANCE)) != kStatus_Success)
    {
        return false;
    }
    LPUART_TransferCreateHandle(LPUART4, &s_uart, uart_callback, NULL);
    LPUART_TransferStartRingBuffer(LPUART4, &s_uart, s_ring, sizeof(s_ring));
    return true;
}

static uint8_t checksum(const uint8_t *data, uint16_t size)
{
    uint8_t sum = 0U;
    for (uint16_t i = 0U; i < size; ++i)
    {
        sum = (uint8_t)(sum + data[i]);
    }
    return sum;
}

static bool send_reply(uint8_t command, uint16_t payload)
{
    const uint16_t total = (uint16_t)(payload + TUYA_FRAME_OVERHEAD);
    lpuart_transfer_t transfer = {.data = s_tx, .dataSize = total};

    s_tx[0] = TUYA_HEADER_A;
    s_tx[1] = TUYA_HEADER_B;
    s_tx[2] = TUYA_MCU_VERSION;
    s_tx[3] = command;
    s_tx[4] = (uint8_t)(payload >> 8U);
    s_tx[5] = (uint8_t)payload;
    s_tx[total - 1U] = checksum(s_tx, (uint16_t)(total - 1U));
    s_transmitting = true;
    if (LPUART_TransferSendNonBlocking(LPUART4, &s_uart, &transfer) == kStatus_Success)
    {
        ++s_tuya_diag.tx_frames;
        return true;
    }
    s_transmitting = false;
    ++s_tuya_diag.uart_errors;
    return false;
}

static uint32_t motor_version(uint8_t node)
{
    canfd_master_node_status_t status;
    return (CANFD_AppGetNode(node, &status) && status.slow_valid) ? status.firmware_version : 0U;
}

static void send_product(void)
{
    const size_t capacity = sizeof(s_tx) - TUYA_FRAME_OVERHEAD;
    const uint32_t left = motor_version(CANFD_TX_MOTOR_NODE_LEFT);
    const uint32_t right = motor_version(CANFD_TX_MOTOR_NODE_RIGHT);
    const int32_t length = snprintf((char *)&s_tx[TUYA_HEADER_BYTES], capacity + 1U,
        "{\"p\":\"fn9e8dqwznpposoy\",\"v\":\"1.0.1\",\"m\":0,\"ma\":["
        "{\"t\":%" PRIu32 ",\"v\":\"%" PRIu32 ".%" PRIu32 ".%" PRIu32 "\"},"
        "{\"t\":%" PRIu32 ",\"v\":\"%" PRIu32 ".%" PRIu32 ".%" PRIu32 "\"}]}",
        (uint32_t)TUYA_MOTOR_OTA_LEFT_CHANNEL, (left >> 16U) & 0xFFU, (left >> 8U) & 0xFFU, left & 0xFFU,
        (uint32_t)TUYA_MOTOR_OTA_RIGHT_CHANNEL, (right >> 16U) & 0xFFU, (right >> 8U) & 0xFFU, right & 0xFFU);
    if ((length > 0) && ((size_t)length <= capacity))
    {
        (void)send_reply(TUYA_CMD_PRODUCT, (uint16_t)length);
    }
}

static void reply_product(uint32_t now_ms)
{
    if (!TuyaMotorOta_IsForwarding())
    {
        s_product_pending = false;
        send_product();
    }
    else if (!s_product_pending)
    {
        s_product_pending = true;
        s_product_requested_ms = now_ms;
    }
}

static void reply_ota(uint8_t command, uint16_t length, uint32_t now_ms)
{
    if ((s_rx[2] != 0U) || !TuyaMotorOta_Handle(command, &s_rx[TUYA_HEADER_BYTES], length, now_ms))
    {
        return;
    }
    if (command == TUYA_MOTOR_OTA_START)
    {
        s_tx[TUYA_HEADER_BYTES] = 0U; /* The module sends up to 256 firmware bytes per packet. */
        (void)send_reply(command, 1U);
    }
    else
    {
        (void)send_reply(command, 0U);
    }
}

static void send_dp(uint8_t id)
{
    uint8_t *const dp = &s_tx[TUYA_HEADER_BYTES];
    uint8_t *const data = &dp[TUYA_DP_HEADER_BYTES];
    uint8_t size = TUYA_SETTINGS_BYTES;

    (void)memset(data, 0, TUYA_STATUS_BYTES);
    if (id == TUYA_DP_STATUS)
    {
        canfd_panel_state_t state = {0};
        size = TUYA_STATUS_BYTES;
        data[0] = (uint8_t)MODE_EMPTY;
        data[4] = S2_LOCAL_GEAR;
        if (CANFD_AppGetPanelState(&state))
        {
            data[0] = state.mode_selected && state.mode <= MODE_DEMO ?
                      (uint8_t)state.mode : (uint8_t)MODE_EMPTY;
            data[4] = state.gear > 0U ? state.gear : S2_LOCAL_GEAR;
            data[7] = state.motor_fault ? 1U : 0U;
            data[3] = state.battery_valid ? state.battery_percent : 0U;
        }
        data[16] = (uint8_t)MODE_STRONG;
        data[17] = (uint8_t)MODE_AI;
    }
    else
    {
        data[0] = (uint8_t)S2_ASSIST_MAX_TORQUE_NM;
    }
    dp[0] = id;
    dp[1] = 0U; /* RAW data point. */
    dp[2] = 0U;
    dp[3] = size;
    (void)send_reply(TUYA_CMD_DP_REPORT, (uint16_t)(TUYA_DP_HEADER_BYTES + size));
}

static void handle_request(uint8_t command, uint16_t length, uint32_t now_ms)
{
    uint8_t *const payload = &s_tx[TUYA_HEADER_BYTES];

    switch (command)
    {
        case TUYA_CMD_HEARTBEAT:
            if (length == 0U)
            {
                ++s_tuya_diag.heartbeats;
                payload[0] = s_heartbeat_seen ? 1U : 0U;
                s_heartbeat_seen = true;
                (void)send_reply(command, 1U);
            }
            break;
        case TUYA_CMD_PRODUCT:
            if (length == 0U)
            {
                ++s_tuya_diag.product_queries;
                reply_product(now_ms);
            }
            break;
        case TUYA_MOTOR_OTA_START:
        case TUYA_MOTOR_OTA_DATA:
            reply_ota(command, length, now_ms);
            break;
        case TUYA_CMD_WORK_MODE:
            if (length == 0U)
            {
                ++s_tuya_diag.work_mode_queries;
                if (send_reply(command, 0U))
                {
                    s_pairing_initialized = true;
                }
            }
            break;
        case TUYA_CMD_NETWORK:
            if (length == 1U)
            {
                ++s_tuya_diag.network_reports;
                s_tuya_diag.last_network = s_rx[TUYA_HEADER_BYTES];
                s_pairing_initialized = true;
                (void)send_reply(command, 0U);
            }
            break;
        case TUYA_CMD_RESET_PAIRING:
            if ((length == 0U) && (s_rx[2] == TUYA_MODULE_VERSION) && s_pairing_reset_in_flight)
            {
                ++s_tuya_diag.pairing_reset_ack;
                s_pairing_reset_in_flight = false;
                s_pairing_initialized = false;
            }
            break;
        case TUYA_CMD_DP_QUERY:
        case TUYA_CMD_DP_REPORT:
            if (length == 0U)
            {
                ++s_tuya_diag.dp_queries;
                send_dp(TUYA_DP_STATUS);
            }
            break;
        case TUYA_CMD_DP_WRITE:
            if (length >= TUYA_DP_HEADER_BYTES && s_rx[6] == TUYA_DP_SETTINGS_QUERY &&
                s_rx[7] == 0U && (((uint16_t)s_rx[8] << 8U) | s_rx[9]) == (length - TUYA_DP_HEADER_BYTES))
            {
                ++s_tuya_diag.dp_queries;
                send_dp(TUYA_DP_SETTINGS_QUERY);
            }
            break;
        default:
            break;
    }
}

static void receive_byte(uint8_t byte, uint32_t now_ms)
{
    if (s_used < 2U)
    {
        if (s_used == 1U && byte == TUYA_HEADER_B)
        {
            s_rx[s_used++] = byte;
        }
        else
        {
            s_used = 0U;
            if (byte == TUYA_HEADER_A)
            {
                s_rx[s_used++] = byte;
            }
        }
        return;
    }
    s_rx[s_used++] = byte;
    if (s_used == TUYA_HEADER_BYTES)
    {
        const uint16_t payload = (uint16_t)(((uint16_t)s_rx[4] << 8U) | s_rx[5]);
        if (payload > TUYA_RX_MAX - TUYA_FRAME_OVERHEAD)
        {
            ++s_tuya_diag.bad_frames;
            s_used = 0U;
            return;
        }
        s_expected = (uint16_t)(payload + TUYA_FRAME_OVERHEAD);
    }
    if (s_used >= TUYA_FRAME_OVERHEAD && s_used == s_expected)
    {
        if (byte == checksum(s_rx, (uint16_t)(s_expected - 1U)))
        {
            ++s_tuya_diag.valid_frames;
            handle_request(s_rx[3], (uint16_t)(s_expected - TUYA_FRAME_OVERHEAD), now_ms);
        }
        else
        {
            ++s_tuya_diag.bad_frames;
        }
        s_used = 0U;
    }
}

static void service_pairing_reset(uint32_t now_ms)
{
    if (s_pairing_reset_in_flight && ((now_ms - s_pairing_reset_ms) >= TUYA_PAIRING_ACK_TIMEOUT_MS))
    {
        s_pairing_reset_in_flight = false;
    }
    if (s_transmitting || (s_used != 0U) ||
        (LPUART_TransferGetRxRingBufferLength(LPUART4, &s_uart) != 0U) ||
        (xTaskNotifyWait(0U, TUYA_NOTIFY_RESET_PAIRING, NULL, 0U) != pdTRUE))
    {
        return;
    }
    if (!s_pairing_initialized || s_pairing_reset_in_flight || TuyaMotorOta_IsBusy() ||
        !send_reply(TUYA_CMD_RESET_PAIRING, 0U))
    {
        ++s_tuya_diag.pairing_reset_rejected;
        return;
    }
    ++s_tuya_diag.pairing_reset_sent;
    s_pairing_reset_in_flight = true;
    s_pairing_reset_ms = now_ms;
}

static void tuya_task(void *argument)
{
    TickType_t last_byte = 0U;
    uint32_t previous_errors = 0U;
    uint32_t last_dp_report_ms = 0U;
    bool boot_reset_pending = true;
    (void)argument;
    if (!init_uart())
    {
        ++s_tuya_diag.uart_errors;
        vTaskDelete(NULL);
        return;
    }
    s_tuya_diag.init_ok = 1U;

    for (;;)
    {
        const TickType_t now = xTaskGetTickCount();
        const uint32_t now_ms = tuya_now_ms(now);
        const uint32_t errors = s_rx_errors;
        if (errors != previous_errors || (s_used != 0U && now - last_byte >= pdMS_TO_TICKS(TUYA_GAP_MS)))
        {
            s_used = 0U;
            s_tuya_diag.uart_errors += errors - previous_errors;
            previous_errors = errors;
        }
        for (uint8_t i = 0U; !s_transmitting && i < TUYA_RX_BUDGET &&
             LPUART_TransferGetRxRingBufferLength(LPUART4, &s_uart) > 0U; ++i)
        {
            uint8_t byte;
            size_t received = 0U;
            lpuart_transfer_t transfer = {.data = &byte, .dataSize = 1U};
            if (LPUART_TransferReceiveNonBlocking(LPUART4, &s_uart, &transfer, &received) == kStatus_Success &&
                received == 1U)
            {
                ++s_tuya_diag.rx_bytes;
                last_byte = now;
                receive_byte(byte, now_ms);
            }
        }
        //调试使用，调用上电重置模组
        if (boot_reset_pending && s_pairing_initialized && Tuya_TaskRequestPairingReset())
        {
            boot_reset_pending = false;
        }
        TuyaMotorOta_Service(now_ms);
        service_pairing_reset(now_ms);
        if (!s_transmitting && s_product_pending && (!TuyaMotorOta_IsForwarding() ||
            ((now_ms - s_product_requested_ms) >= TUYA_MOTOR_VERSION_WAIT_MS)))
        {
            s_product_pending = false;
            send_product();
        }
        if (s_pairing_initialized && (s_tuya_diag.last_network == 4U) &&
            ((now_ms - last_dp_report_ms) >= 10000U))
        {
            (void)Tuya_TaskRequestDpReport();
        }
        if (s_dp_report_req && !s_transmitting && (s_used == 0U) &&
            (LPUART_TransferGetRxRingBufferLength(LPUART4, &s_uart) == 0U) && !TuyaMotorOta_IsBusy())
        {
            s_dp_report_req = false;
            last_dp_report_ms = now_ms;
            send_dp(TUYA_DP_STATUS);
        }
        vTaskDelay(1U);
    }
}

bool Tuya_TaskCreate(void)
{
    return xTaskCreate(tuya_task, "tuya", TUYA_TASK_STACK, NULL, tskIDLE_PRIORITY + 1U, &s_tuya_task) == pdPASS;
}

bool Tuya_TaskRequestPairingReset(void)
{
    return (s_tuya_task != NULL) && (s_tuya_diag.init_ok != 0U) &&
           (xTaskNotify(s_tuya_task, TUYA_NOTIFY_RESET_PAIRING, eSetValueWithoutOverwrite) == pdPASS);
}

bool Tuya_TaskRequestDpReport(void)
{
    if ((s_tuya_task == NULL) || (s_tuya_diag.init_ok == 0U))
    {
        return false;
    }
    s_dp_report_req = true;
    return true;
}
