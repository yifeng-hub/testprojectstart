#ifndef BATTERY_GAUGE_H
#define BATTERY_GAUGE_H

#include <stdbool.h>
#include <stdint.h>

/* BQ4050: 7-bit address; wire write/read addresses are 0x16/0x17. */
#ifndef BATTERY_GAUGE_ADDRESS
#define BATTERY_GAUGE_ADDRESS 0x0BU
#endif

typedef enum
{
    BATTERY_SOURCE_NONE   = 0U,
    BATTERY_SOURCE_BQ4050 = 1U,
    BATTERY_SOURCE_ADC    = 2U,
} battery_gauge_source_t;

typedef struct
{
    bool valid;
    uint8_t percent;
    battery_gauge_source_t source;
    float voltage;
    uint16_t adc_raw;
    uint32_t error_count;
    uint32_t last_status; /* Raw LPI2C MSR, useful in the debugger. */
} battery_gauge_state_t;

extern battery_gauge_state_t g_battery;

/* 独立的 ADC1 + DMA0 循环采集初始化（由 BatteryGauge_Init 内部调用） */
void BatteryGauge_AdcDmaInit(void);

/* Called only by the panel task, after board pin/clock initialization. */
void BatteryGauge_Init(void);
bool BatteryGauge_Sample(void);

#endif
