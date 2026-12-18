#ifndef BATTERY_GAUGE_H
#define BATTERY_GAUGE_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    uint8_t soc_percent;
    int16_t current_ma;
    bool soc_valid;
    bool current_valid;
} battery_gauge_reading_t;

/* Init and poll from the panel task only. The ISR completes the transfer. */
void BatteryGauge_Init(uint32_t now_ms);
bool BatteryGauge_Poll(uint32_t now_ms, battery_gauge_reading_t *reading);

#endif
