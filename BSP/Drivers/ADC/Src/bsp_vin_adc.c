#include <stdbool.h>
#include <stdint.h>

#include "bsp_vin_adc.h"
#include "fsl_clock.h"
#include "fsl_lpadc.h"
#include "fsl_port.h"
#include "fsl_reset.h"

#ifndef BOARD_VIN_R8_OHM
#define BOARD_VIN_R8_OHM 100000U
#endif
#ifndef BOARD_VIN_R7_OHM
#define BOARD_VIN_R7_OHM 10000U
#endif
#ifndef BOARD_VIN_MAX_MV
#define BOARD_VIN_MAX_MV 18000U
#endif

#define VIN_ADC_PIN 6U
#define VIN_ADC_CHANNEL 3U
#define VIN_ADC_COMMAND 1U
#define VIN_ADC_TRIGGER 0U
#define VIN_ADC_RAW_SHIFT 3U
#define VIN_ADC_RAW_MAX 4095U
#define VIN_ADC_RAW_SATURATION 4092U
#define VIN_ADC_REFERENCE_MV 3300U
#define VIN_ADC_MAX_PIN_MV 3000U

_Static_assert(BOARD_VIN_R7_OHM > 0U && BOARD_VIN_R8_OHM > 0U,
               "VIN divider must have nonzero resistor values");

static bool s_vin_initialized;

bsp_vin_adc_status_t BSP_VinAdcInit(void)
{
    static const port_pin_config_t analog_pin = {
        .mux = kPORT_MuxAlt0,
        .inputBuffer = kPORT_InputBufferDisable,
    };
    lpadc_config_t adc;
    lpadc_conv_command_config_t command;
    lpadc_conv_trigger_config_t trigger;

    if ((uint64_t)BOARD_VIN_MAX_MV * BOARD_VIN_R7_OHM >
        (uint64_t)VIN_ADC_MAX_PIN_MV * ((uint64_t)BOARD_VIN_R8_OHM + BOARD_VIN_R7_OHM))
    {
        return BSP_VIN_ADC_DIVIDER_OUT_OF_RANGE;
    }

    /* X1_NXP_1114 calls this net ADC0_IN. P2_6 routes it to ADC1_A3. */
    CLOCK_EnableClock(kCLOCK_GatePORT2);
    RESET_ReleasePeripheralReset(kPORT2_RST_SHIFT_RSTn);
    PORT_SetPinConfig(PORT2, VIN_ADC_PIN, &analog_pin);

    CLOCK_SetClockDiv(kCLOCK_DivADC, 1U);
    CLOCK_AttachClk(kFRO_LF_DIV_to_ADC);
    CLOCK_EnableClock(kCLOCK_GateADC1);
    RESET_ReleasePeripheralReset(kADC1_RST_SHIFT_RSTn);
    LPADC_GetDefaultConfig(&adc);
    LPADC_Init(ADC1, &adc);
    LPADC_DoAutoCalibration(ADC1);

    LPADC_GetDefaultConvCommandConfig(&command);
    command.channelNumber = VIN_ADC_CHANNEL;
    command.sampleChannelMode = kLPADC_SampleChannelSingleEndSideA;
    command.sampleTimeMode = kLPADC_SampleTimeADCK131;
    command.conversionResolutionMode = kLPADC_ConversionResolutionStandard;
    LPADC_SetConvCommandConfig(ADC1, VIN_ADC_COMMAND, &command);

    LPADC_GetDefaultConvTriggerConfig(&trigger);
    trigger.targetCommandId = VIN_ADC_COMMAND;
    trigger.enableHardwareTrigger = false;
    LPADC_SetConvTriggerConfig(ADC1, VIN_ADC_TRIGGER, &trigger);
    s_vin_initialized = true;
    return BSP_VIN_ADC_VALID;
}

void BSP_VinAdcStart(void)
{
    if (s_vin_initialized)
    {
        LPADC_DoResetFIFO(ADC1);
        LPADC_ClearStatusFlags(ADC1, (uint32_t)kLPADC_ResultFIFO0OverflowFlag);
        LPADC_DoSoftwareTrigger(ADC1, (1U << VIN_ADC_TRIGGER));
    }
}

bsp_vin_adc_status_t BSP_VinAdcRead(uint16_t *raw, uint32_t *vin_mv)
{
    lpadc_conv_result_t result;
    *raw = 0U;
    *vin_mv = 0U;
    if (!s_vin_initialized ||
        ((LPADC_GetStatusFlags(ADC1) & (uint32_t)kLPADC_ResultFIFO0OverflowFlag) != 0U) ||
        !LPADC_GetConvResult(ADC1, &result) || (result.commandIdSource != VIN_ADC_COMMAND))
    {
        return BSP_VIN_ADC_NO_RESULT;
    }
    *raw = (uint16_t)(result.convValue >> VIN_ADC_RAW_SHIFT);
    if (*raw >= VIN_ADC_RAW_SATURATION)
    {
        return BSP_VIN_ADC_SATURATED;
    }
    const uint64_t numerator = (uint64_t)*raw * VIN_ADC_REFERENCE_MV *
                               ((uint64_t)BOARD_VIN_R8_OHM + BOARD_VIN_R7_OHM);
    const uint64_t denominator = (uint64_t)VIN_ADC_RAW_MAX * BOARD_VIN_R7_OHM;
    *vin_mv = (uint32_t)((numerator + denominator / 2U) / denominator);
    return BSP_VIN_ADC_VALID;
}
