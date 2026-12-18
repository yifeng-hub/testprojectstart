#include "panel_io.h"
#include <stdbool.h>
#include <stdint.h>
#include "fsl_clock.h"
#include "fsl_cmc.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_reset.h"
#include "fsl_wuu.h"

/* X1_NXP_1114 JP1. The panel's C8720 uses a clock and one-way serial data. */
#define PANEL_MODE_PIN 4U
#define PANEL_PLUS_PIN 5U
#define PANEL_MINUS_PIN 6U
#define PANEL_POWER_PIN 7U
#define PANEL_MODE_WAKE_INPUT 8U
#define PANEL_POWER_ON_SAMPLES 1000U
#define PANEL_POWER_RELEASE_SAMPLES 20U
#define PANEL_POWER_SAMPLE_US 1000U
#define PANEL_CLOCK_PIN 1U
#define PANEL_DATA_PIN 6U
#define PANEL_PAUSE_US 2U
#define PANEL_BYTE_BITS 8U
#define PANEL_BYTE_MSB (1U << (PANEL_BYTE_BITS - 1U))

#define C8720_HEAD_FIRST 0x5AU
#define C8720_HEAD_SECOND 0xFFU
#define C8720_CONFIG 0x01U
#define C8720_WRITE_DATA 0x02U
#define C8720_UPDATE 0x04U
#define C8720_RESET 0x0BU
#define C8720_SEG12_ENABLE (1U << 7U)
#define C8720_SEG11_ENABLE (1U << 6U)
#define C8720_CURRENT_38MA 63U
#define C8720_SCAN_EIGHT (7U << 2U)
#define C8720_AUTO_UPDATE (1U << 0U)
#define C8720_THERMAL_125_DISABLE (1U << 7U)
#define C8720_INTERNAL_8MHZ (3U << 4U)
#define C8720_OUTPUT_ENABLE (1U << 3U)
#define C8720_GHOST_SUPPRESSION (1U << 2U)
#define C8720_BLANKING_8T (1U << 0U)
#define C8720_POWER_RESET (1U << 1U)

static const port_pin_config_t s_output_pad = {
    .pullSelect = kPORT_PullDisable,
    .slewRate = kPORT_FastSlewRate,
    .openDrainEnable = kPORT_OpenDrainDisable,
    .driveStrength = kPORT_LowDriveStrength,
    .mux = kPORT_MuxAlt0,
    .inputBuffer = kPORT_InputBufferEnable,
};

static const uint8_t s_config[] = {
    C8720_SEG12_ENABLE | C8720_SEG11_ENABLE | C8720_CURRENT_38MA,
    C8720_SCAN_EIGHT | C8720_AUTO_UPDATE,
    C8720_THERMAL_125_DISABLE | C8720_INTERNAL_8MHZ | C8720_OUTPUT_ENABLE |
        C8720_GHOST_SUPPRESSION | C8720_BLANKING_8T,
    C8720_POWER_RESET,
};

static void init_key(uint32_t pin, const port_pin_config_t *pad)
{
    const gpio_pin_config_t input = {.pinDirection = kGPIO_DigitalInput, .outputLogic = 0U};
    GPIO_PinInit(GPIO1, pin, &input);
    PORT_SetPinConfig(PORT1, pin, pad);
}

static void init_key_supply(void)
{
    const gpio_pin_config_t enabled = {.pinDirection = kGPIO_DigitalOutput, .outputLogic = 0U};
    GPIO_PinInit(GPIO1, PANEL_POWER_PIN, &enabled);
    PORT_SetPinConfig(PORT1, PANEL_POWER_PIN, &s_output_pad);
}

void WUU0_IRQHandler(void)
{
    WUU_ClearExternalWakeupPinFlag(WUU0, PANEL_MODE_WAKE_INPUT);
    SDK_ISR_EXIT_BARRIER;
}

static bool power_key_pressed(void)
{
    return GPIO_PinRead(GPIO1, PANEL_MODE_PIN) != 0U;
}

static bool power_key_held(void)
{
    for (uint32_t sample = 0U; sample < PANEL_POWER_ON_SAMPLES; sample++)
    {
        if (!power_key_pressed())
        {
            return false;
        }
        SDK_DelayAtLeastUs(PANEL_POWER_SAMPLE_US, SystemCoreClock);
    }
    return power_key_pressed();
}

static void wait_for_power_key_release(void)
{
    uint32_t released = 0U;
    while (released < PANEL_POWER_RELEASE_SAMPLES)
    {
        SDK_DelayAtLeastUs(PANEL_POWER_SAMPLE_US, SystemCoreClock);
        released = power_key_pressed() ? 0U : (released + 1U);
    }
}

static void sleep_until_power_key(void)
{
    /* Keep the wake interrupt pending if M rises between the GPIO test and WFI. */
    CMC_PreEnterLowPowerMode();
    if (!power_key_pressed())
    {
        CMC_GlobalEnterLowPowerMode(CMC, kCMC_DeepSleepMode);
        SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    }
    CMC_PostExitLowPowerMode();
}

void PanelIo_WaitForPowerOn(void)
{
    const wuu_external_wakeup_pin_config_t wake = {
        .edge = kWUU_ExternalPinRisingEdge,
        .event = kWUU_ExternalPinInterrupt,
        .mode = kWUU_ExternalPinActiveAlways,
    };
    port_pin_config_t key_pad = s_output_pad;
    key_pad.pullSelect = kPORT_PullDown;

    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);
    init_key(PANEL_MODE_PIN, &key_pad);
    /* The panel supply also provides the key's high level during sleep. */
    init_key_supply();
    SystemCoreClockUpdate();

    WUU_ClearExternalWakeupPinFlag(WUU0, PANEL_MODE_WAKE_INPUT);
    WUU_SetExternalWakeUpPinsConfig(WUU0, PANEL_MODE_WAKE_INPUT, &wake);
    NVIC_ClearPendingIRQ(WUU0_IRQn);
    (void)EnableIRQ(WUU0_IRQn);
    CMC_SetPowerModeProtection(CMC, kCMC_AllowDeepSleepMode);
    while (!power_key_held())
    {
        sleep_until_power_key();
    }
    wait_for_power_key_release();

    (void)DisableIRQ(WUU0_IRQn);
    WUU_ClearExternalWakeupPinsConfig(WUU0, PANEL_MODE_WAKE_INPUT);
    WUU_ClearExternalWakeupPinFlag(WUU0, PANEL_MODE_WAKE_INPUT);
    NVIC_ClearPendingIRQ(WUU0_IRQn);
    CMC_SetGlobalPowerMode(CMC, kCMC_ActiveOrSleepMode);
    CMC_SetClockMode(CMC, kCMC_GateNoneClock);
}

void PanelIo_Init(void)
{
    const gpio_pin_config_t low = {.pinDirection = kGPIO_DigitalOutput, .outputLogic = 0U};
    port_pin_config_t key_pad = s_output_pad;
    key_pad.pullSelect = kPORT_PullDown;

    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    CLOCK_EnableClock(kCLOCK_GatePORT3);
    CLOCK_EnableClock(kCLOCK_GateGPIO3);
    init_key(PANEL_MODE_PIN, &key_pad);
    init_key(PANEL_PLUS_PIN, &key_pad);
    init_key(PANEL_MINUS_PIN, &key_pad);

    GPIO_PinInit(GPIO3, PANEL_CLOCK_PIN, &low);
    GPIO_PinInit(GPIO3, PANEL_DATA_PIN, &low);
    PORT_SetPinConfig(PORT3, PANEL_CLOCK_PIN, &s_output_pad);
    PORT_SetPinConfig(PORT3, PANEL_DATA_PIN, &s_output_pad);

    /* The high-side transistor supplies +3.3V_SCREEN when SCREEN is low. */
    init_key_supply();
}

uint8_t PanelIo_ReadKeys(void)
{
    const uint32_t levels = GPIO1->PDIR;
    uint8_t keys = 0U;
    if ((levels & (1UL << PANEL_MODE_PIN)) != 0U)
    {
        keys |= PANEL_KEY_MODE;
    }
    if ((levels & (1UL << PANEL_PLUS_PIN)) != 0U)
    {
        keys |= PANEL_KEY_PLUS;
    }
    if ((levels & (1UL << PANEL_MINUS_PIN)) != 0U)
    {
        keys |= PANEL_KEY_MINUS;
    }
    return keys;
}

static void write_byte(uint8_t value)
{
    uint8_t bit;
    for (bit = 0U; bit < PANEL_BYTE_BITS; bit++)
    {
        GPIO_PinWrite(GPIO3, PANEL_DATA_PIN, ((value & PANEL_BYTE_MSB) != 0U) ? 1U : 0U);
        SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
        GPIO_PortSet(GPIO3, 1UL << PANEL_CLOCK_PIN);
        SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
        GPIO_PortClear(GPIO3, 1UL << PANEL_CLOCK_PIN);
        value = (uint8_t)(value << 1U);
    }
}

static void write_command(uint8_t command)
{
    write_byte(C8720_HEAD_FIRST);
    write_byte(C8720_HEAD_SECOND);
    write_byte(command);
    write_byte((uint8_t)(C8720_HEAD_FIRST + C8720_HEAD_SECOND + command));
}

static void write_block(const uint8_t *data, uint8_t length)
{
    uint8_t index;
    uint8_t sum = 0U;
    for (index = 0U; index < length; index++)
    {
        write_byte(data[index]);
        sum = (uint8_t)(sum + data[index]);
    }
    write_byte(sum);
}

static void write_config(void)
{
    write_command(C8720_CONFIG);
    write_block(s_config, (uint8_t)sizeof(s_config));
}

void PanelIo_InitDisplay(void)
{
    write_command(C8720_RESET);
    SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
    write_config();
}

void PanelIo_WriteDisplay(const uint8_t display[PANEL_DISPLAY_SIZE])
{
    write_config();
    write_command(C8720_WRITE_DATA);
    write_block(display, PANEL_DISPLAY_SIZE);
    write_command(C8720_UPDATE);
    SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
    GPIO_PortSet(GPIO3, 1UL << PANEL_CLOCK_PIN);
    SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
    GPIO_PortClear(GPIO3, 1UL << PANEL_CLOCK_PIN);
}
