#ifndef BSP_VIN_ADC_H
#define BSP_VIN_ADC_H

#include <stdint.h>

typedef enum
{
    BSP_VIN_ADC_UNINITIALIZED = 0U,
    BSP_VIN_ADC_VALID = 1U,
    BSP_VIN_ADC_DIVIDER_OUT_OF_RANGE = 2U,
    BSP_VIN_ADC_NO_RESULT = 3U,
    BSP_VIN_ADC_SATURATED = 4U
} bsp_vin_adc_status_t;

bsp_vin_adc_status_t BSP_VinAdcInit(void);
void BSP_VinAdcStart(void);
bsp_vin_adc_status_t BSP_VinAdcRead(uint16_t *raw, uint32_t *vin_mv);

#endif
