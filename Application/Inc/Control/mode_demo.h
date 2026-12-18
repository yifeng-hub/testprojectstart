#ifndef MODE_DEMO_H
#define MODE_DEMO_H
#include <stdint.h>
#include <stdbool.h>
void ModeDemoReset(void);
void ModeDemoStep(uint8_t gear, const float position_deg[2], const float velocity_rpm[2], float torque_nm[2]);
#endif
