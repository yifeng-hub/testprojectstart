#include "battery_gauge.h"
#include "FreeRTOS.h"
#include "task.h"
#include "peripherals.h"

#define BQ4050_SOC_COMMAND 0x0DU
#define GAUGE_TIMEOUT_MS 5U
#define GAUGE_ERRORS (LPI2C_MSR_NDF_MASK | LPI2C_MSR_ALF_MASK | \
                      LPI2C_MSR_FEF_MASK | LPI2C_MSR_PLTF_MASK)
#define GAUGE_START LPI2C_MTDR_CMD(4U)
#define GAUGE_RECEIVE LPI2C_MTDR_CMD(1U)
#define GAUGE_STOP LPI2C_MTDR_CMD(2U)

battery_gauge_state_t g_battery;

void BatteryGauge_Init(void)
{
    g_battery = (battery_gauge_state_t){0};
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

bool BatteryGauge_Sample(void)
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
    g_battery.percent = (uint8_t)percent;
    g_battery.valid = true;
    return true;

failed:
    /* Bound failures so a missing gauge cannot stop key scans/display refresh. */
    g_battery.valid = false;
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
