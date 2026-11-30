#ifndef BATTERY_GAUGE_H
#define BATTERY_GAUGE_H

#include <stdbool.h>
#include <stdint.h>

/* BQ4050: 7-bit address; wire write/read addresses are 0x16/0x17. */
#ifndef BATTERY_GAUGE_ADDRESS
#define BATTERY_GAUGE_ADDRESS 0x0BU
#endif

typedef struct
{
    bool valid;
    uint8_t percent;
    uint32_t error_count;
    uint32_t last_status; /* Raw LPI2C MSR, useful in the debugger. */
} battery_gauge_state_t;

extern battery_gauge_state_t g_battery;

/* Called only by the panel task, after board pin/clock initialization. */
void BatteryGauge_Init(void);
bool BatteryGauge_Sample(void);

#endif
