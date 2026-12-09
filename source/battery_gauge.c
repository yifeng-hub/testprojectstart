#include "battery_gauge.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "peripherals.h"

#define BQ4050_SOC_COMMAND 0x0DU
#define GAUGE_TIMEOUT_MS   5U
#define GAUGE_ERRORS       (LPI2C_MSR_NDF_MASK | LPI2C_MSR_ALF_MASK | \
                            LPI2C_MSR_FEF_MASK | LPI2C_MSR_PLTF_MASK)
#define GAUGE_START        LPI2C_MTDR_CMD(4U)
#define GAUGE_RECEIVE      LPI2C_MTDR_CMD(1U)
#define GAUGE_STOP         LPI2C_MTDR_CMD(2U)

#define ADC_FILTER_NUM     10U
#define BATTERY_EMPTY_MV   12472U
#define BATTERY_FULL_MV    16400U

battery_gauge_state_t g_battery;

static volatile uint32_t s_adc_dma_raw;
static float s_volt_buf[ADC_FILTER_NUM];
static float s_volt_sum;
static uint8_t s_volt_idx;
static uint8_t s_volt_count;

void BatteryGauge_AdcDmaInit(void)
{
    edma_transfer_config_t transferConfig;
    lpadc_conv_trigger_config_t triggerConfig = ADC1_triggersConfig[0];

    s_adc_dma_raw = 0U;

    EDMA_DisableChannelRequest(DMA0_DMA_BASEADDR, DMA0_CH0_DMA_CHANNEL);
    EDMA_ResetChannel(DMA0_DMA_BASEADDR, DMA0_CH0_DMA_CHANNEL);
    EDMA_SetChannelMux(DMA0_DMA_BASEADDR, DMA0_CH0_DMA_CHANNEL, DMA0_CH0_DMA_REQUEST);

    LPADC_EnableFIFOWatermarkDMA(ADC1_PERIPHERAL, false);
    triggerConfig.enableHardwareTrigger = false;
    LPADC_SetConvTriggerConfig(ADC1_PERIPHERAL, 0U, &triggerConfig);
    LPADC_DoResetFIFO(ADC1_PERIPHERAL);

    EDMA_PrepareTransfer(&transferConfig,
                         (void *)(uintptr_t)&ADC1_PERIPHERAL->RESFIFO,
                         sizeof(uint32_t),
                         (void *)(uintptr_t)&s_adc_dma_raw,
                         sizeof(uint32_t),
                         sizeof(uint32_t),
                         sizeof(s_adc_dma_raw),
                         kEDMA_PeripheralToMemory);
    EDMA_SetTransferConfig(DMA0_DMA_BASEADDR, DMA0_CH0_DMA_CHANNEL, &transferConfig, NULL);
    EDMA_SetMajorOffsetConfig(DMA0_DMA_BASEADDR,
                              DMA0_CH0_DMA_CHANNEL,
                              0,
                              -(int32_t)sizeof(s_adc_dma_raw));
    EDMA_EnableAutoStopRequest(DMA0_DMA_BASEADDR, DMA0_CH0_DMA_CHANNEL, false);
    EDMA_EnableChannelRequest(DMA0_DMA_BASEADDR, DMA0_CH0_DMA_CHANNEL);

    LPADC_EnableFIFOWatermarkDMA(ADC1_PERIPHERAL, true);
    LPADC_DoSoftwareTrigger(ADC1_PERIPHERAL, 1U);
}

static bool sample_adc(uint8_t *out_percent)
{
    const uint32_t entry = s_adc_dma_raw;
    if ((entry & ADC_RESFIFO_VALID_MASK) == 0U)
    {
        return false;
    }

    const uint16_t raw = (uint16_t)((entry & ADC_RESFIFO_D_MASK) >> 3U);
    float voltage = ((float)raw * (3.3f / 4096.0f) * 11.0f) - 0.3f;
    if (voltage < 0.0f)
    {
        voltage = 0.0f;
    }

    s_volt_sum -= s_volt_buf[s_volt_idx];
    s_volt_buf[s_volt_idx] = voltage;
    s_volt_sum += voltage;
    s_volt_idx = (uint8_t)((s_volt_idx + 1U) % ADC_FILTER_NUM);
    if (s_volt_count < ADC_FILTER_NUM)
    {
        s_volt_count++;
    }

    const float filtered_v = s_volt_sum / (float)s_volt_count;
    const uint32_t mv = (uint32_t)(filtered_v * 1000.0f);

    g_battery.adc_raw = raw;
    g_battery.voltage = filtered_v;

    if (mv >= BATTERY_FULL_MV)
    {
        *out_percent = 100U;
    }
    else if (mv <= BATTERY_EMPTY_MV)
    {
        *out_percent = 0U;
    }
    else
    {
        *out_percent = (uint8_t)(((mv - BATTERY_EMPTY_MV) * 100U) / (BATTERY_FULL_MV - BATTERY_EMPTY_MV));
    }

    return true;
}

static bool wait_status(uint32_t mask, TickType_t started)
{
    for (;;)
    {
        const uint32_t status = LPI2C1->MSR;
        g_battery.last_status = status;
        if ((status & GAUGE_ERRORS) != 0U)
        {
            return false;
        }
        if ((status & mask) != 0U)
        {
            return true;
        }
        if ((TickType_t)(xTaskGetTickCount() - started) >= pdMS_TO_TICKS(GAUGE_TIMEOUT_MS))
        {
            return false;
        }
    }
}

static bool send_command(uint32_t command, TickType_t started)
{
    if (!wait_status(LPI2C_MSR_TDF_MASK, started))
    {
        return false;
    }
    LPI2C1->MTDR = command;
    return true;
}

static bool sample_bq4050(uint8_t *out_percent)
{
    const TickType_t started = xTaskGetTickCount();
    uint8_t data[2];
    uint16_t percent;
    uint8_t index;

    LPI2C1->MSR = GAUGE_ERRORS | LPI2C_MSR_SDF_MASK;
    /* SMBus Read Word: START+W, command, repeated START+R, low, high, STOP.
     * The controller NACKs the final received byte. No PEC, as in X1's HAL read. */
    if (!send_command(GAUGE_START | (BATTERY_GAUGE_ADDRESS << 1U), started) ||
        !send_command(BQ4050_SOC_COMMAND, started) ||
        !send_command(GAUGE_START | (BATTERY_GAUGE_ADDRESS << 1U) | 1U, started) ||
        !send_command(GAUGE_RECEIVE | 1U, started))
    {
        goto failed;
    }
    for (index = 0U; index < sizeof(data); index++)
    {
        if (!wait_status(LPI2C_MSR_RDF_MASK, started))
        {
            goto failed;
        }
        data[index] = (uint8_t)LPI2C1->MRDR;
    }
    if (!send_command(GAUGE_STOP, started) || !wait_status(LPI2C_MSR_SDF_MASK, started))
    {
        goto failed;
    }
    percent = (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
    if (percent > 100U)
    {
        goto failed;
    }
    *out_percent = (uint8_t)percent;
    return true;

failed:
    /* Bound failures so a missing gauge cannot stop key scans/display refresh. */
    g_battery.error_count++;
    /* Finish an interrupted transaction before resetting, unless arbitration
     * was lost (then another controller owns the bus). */
    if (((LPI2C1->MSR & LPI2C_MSR_MBF_MASK) != 0U) &&
        ((g_battery.last_status & LPI2C_MSR_ALF_MASK) == 0U))
    {
        const TickType_t stopping = xTaskGetTickCount();
        LPI2C1->MCR |= LPI2C_MCR_RTF_MASK | LPI2C_MCR_RRF_MASK;
        LPI2C1->MSR = GAUGE_ERRORS | LPI2C_MSR_SDF_MASK;
        LPI2C1->MTDR = GAUGE_STOP;
        while (((LPI2C1->MSR & LPI2C_MSR_MBF_MASK) != 0U) &&
               ((TickType_t)(xTaskGetTickCount() - stopping) < pdMS_TO_TICKS(1U)))
        {
        }
    }
    LPI2C_MasterInit(LPI2C1_PERIPHERAL, &LPI2C1_masterConfig, LPI2C1_CLOCK_FREQ);
    return false;
}

void BatteryGauge_Init(void)
{
    g_battery = (battery_gauge_state_t){0};
    memset(s_volt_buf, 0, sizeof(s_volt_buf));
    s_volt_sum   = 0.0f;
    s_volt_idx   = 0U;
    s_volt_count = 0U;
    BatteryGauge_AdcDmaInit();
}

bool BatteryGauge_Sample(void)
{
    uint8_t percent = 0U;

    if (sample_bq4050(&percent))
    {
        g_battery.percent = percent;
        g_battery.valid   = true;
        g_battery.source  = BATTERY_SOURCE_BQ4050;
        return true;
    }

    if (sample_adc(&percent))
    {
        g_battery.percent = percent;
        g_battery.valid   = true;
        g_battery.source  = BATTERY_SOURCE_ADC;
        return true;
    }

    g_battery.valid  = false;
    g_battery.source = BATTERY_SOURCE_NONE;
    return false;
}
