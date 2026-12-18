#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "battery_gauge.h"
#include "fsl_clock.h"
#include "fsl_lpi2c.h"
#include "fsl_port.h"
#include "fsl_reset.h"

enum
{
    GAUGE_I2C_INSTANCE = 1U,
    GAUGE_SDA_PIN = 12U,
    GAUGE_SCL_PIN = 13U,
    GAUGE_CLOCK_DIVIDER = 1U,
    GAUGE_BAUD_HZ = 100000U,
    GAUGE_PIN_LOW_TIMEOUT_NS = 10000000U,
    GAUGE_ADDRESS = 0x0BU,
    GAUGE_CURRENT_COMMAND = 0x0AU,
    GAUGE_SOC_COMMAND = 0x0DU,
    GAUGE_WORD_BYTES = 2U,
    GAUGE_BYTE_BITS = 8U,
    GAUGE_MAX_PERCENT = 100U,
    GAUGE_WORD_MODULUS = INT32_C(65536),
    GAUGE_SAMPLE_MS = 1000U,
    GAUGE_TIMEOUT_MS = 20U,
    GAUGE_RESULT_PENDING = -1,
    GAUGE_RESULT_INVALID = -2
};

typedef enum
{
    GAUGE_IDLE = 0U,
    GAUGE_WAIT_SOC,
    GAUGE_WAIT_CURRENT
} gauge_phase_t;

static lpi2c_master_handle_t s_handle;
static lpi2c_master_config_t s_config;
/* The SDK fills this buffer and invokes the callback in the same IRQ. */
static uint8_t s_reply[GAUGE_WORD_BYTES];
static volatile int32_t s_result;
static uint32_t s_sample_ms;
static uint32_t s_transfer_ms;
static gauge_phase_t s_phase;
static battery_gauge_reading_t s_reading;

static void transfer_complete(LPI2C_Type *base, lpi2c_master_handle_t *handle,
                              status_t status, void *user_data)
{
    (void)base;
    (void)handle;
    (void)user_data;
    if (status != kStatus_Success)
    {
        s_result = GAUGE_RESULT_INVALID;
        return;
    }

    s_result = (int32_t)((uint32_t)s_reply[0] | ((uint32_t)s_reply[1] << GAUGE_BYTE_BITS));
}

void BatteryGauge_Init(uint32_t now_ms)
{
    const port_pin_config_t pin = {
        .pullSelect = kPORT_PullDisable,
        .openDrainEnable = kPORT_OpenDrainEnable,
        .mux = kPORT_MuxAlt2,
        .inputBuffer = kPORT_InputBufferEnable,
    };

    CLOCK_EnableClock(kCLOCK_GatePORT1);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);
    PORT_SetPinConfig(PORT1, GAUGE_SDA_PIN, &pin);
    PORT_SetPinConfig(PORT1, GAUGE_SCL_PIN, &pin);
    CLOCK_SetClockDiv(kCLOCK_DivLPI2C1, GAUGE_CLOCK_DIVIDER);
    CLOCK_AttachClk(kFRO_HF_DIV_to_LPI2C1);
    RESET_ReleasePeripheralReset(kLPI2C1_RST_SHIFT_RSTn);

    LPI2C_MasterGetDefaultConfig(&s_config);
    s_config.pinConfig = kLPI2C_2PinOpenDrain;
    s_config.baudRate_Hz = GAUGE_BAUD_HZ;
    s_config.pinLowTimeout_ns = GAUGE_PIN_LOW_TIMEOUT_NS;
    LPI2C_MasterInit(LPI2C1, &s_config, CLOCK_GetLpi2cClkFreq(GAUGE_I2C_INSTANCE));
    s_phase = GAUGE_IDLE;
    s_sample_ms = now_ms - GAUGE_SAMPLE_MS;
    LPI2C_MasterTransferCreateHandle(LPI2C1, &s_handle, transfer_complete, NULL);
}

static int32_t finish_transfer(uint32_t now_ms)
{
    int32_t result = s_result;
    if ((result != GAUGE_RESULT_PENDING) || ((now_ms - s_transfer_ms) < GAUGE_TIMEOUT_MS))
    {
        return result;
    }

    (void)DisableIRQ(LPI2C1_IRQn);
    result = s_result;
    if (result == GAUGE_RESULT_PENDING)
    {
        LPI2C_MasterTransferAbort(LPI2C1, &s_handle);
        LPI2C_MasterInit(LPI2C1, &s_config, CLOCK_GetLpi2cClkFreq(GAUGE_I2C_INSTANCE));
        NVIC_ClearPendingIRQ(LPI2C1_IRQn);
        result = GAUGE_RESULT_INVALID;
    }
    (void)EnableIRQ(LPI2C1_IRQn);
    return result;
}

static void start_transfer(uint8_t command, uint32_t now_ms)
{
    /* SMBus Read Word, low byte first, through the SDK's repeated-start read. */
    lpi2c_master_transfer_t transfer = {
        .flags = kLPI2C_TransferDefaultFlag,
        .slaveAddress = GAUGE_ADDRESS,
        .direction = kLPI2C_Read,
        .subaddress = command,
        .subaddressSize = 1U,
        .data = s_reply,
        .dataSize = sizeof(s_reply),
    };
    s_transfer_ms = now_ms;
    s_result = GAUGE_RESULT_PENDING;
    if (LPI2C_MasterTransferNonBlocking(LPI2C1, &s_handle, &transfer) != kStatus_Success)
    {
        s_result = GAUGE_RESULT_INVALID;
    }
}

bool BatteryGauge_Poll(uint32_t now_ms, battery_gauge_reading_t *reading)
{
    if (s_phase == GAUGE_IDLE)
    {
        if ((now_ms - s_sample_ms) >= GAUGE_SAMPLE_MS)
        {
            s_sample_ms = now_ms;
            s_phase = GAUGE_WAIT_SOC;
            start_transfer(GAUGE_SOC_COMMAND, now_ms);
        }
        return false;
    }

    const int32_t result = finish_transfer(now_ms);
    if (result == GAUGE_RESULT_PENDING)
    {
        return false;
    }
    if (s_phase == GAUGE_WAIT_SOC)
    {
        s_reading.soc_valid = (result >= 0) && (result <= GAUGE_MAX_PERCENT);
        s_reading.soc_percent = s_reading.soc_valid ? (uint8_t)result : 0U;
        s_phase = GAUGE_WAIT_CURRENT;
        start_transfer(GAUGE_CURRENT_COMMAND, now_ms);
        return false;
    }

    s_reading.current_valid = result >= 0;
    s_reading.current_ma = 0;
    if (s_reading.current_valid)
    {
        const int32_t current = (result > INT16_MAX) ? (result - GAUGE_WORD_MODULUS) : result;
        s_reading.current_ma = (int16_t)current;
    }
    *reading = s_reading;
    s_phase = GAUGE_IDLE;
    return true;
}
