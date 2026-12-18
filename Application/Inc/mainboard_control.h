#ifndef MAINBOARD_CONTROL_H
#define MAINBOARD_CONTROL_H
#include <stdint.h>
#include <stdbool.h>
/* Called only while holding the application protocol mutex. */
void MB_ControlInit(void);
void MB_ServiceControl(uint32_t now);
void MB_ServiceLockedStandby(uint32_t now);
void MB_ControlSuspend(void);
void MB_ControlResumeStandby(void);
bool MB_ControlOwnsMotors(void);
bool MB_ControlOwnsTransaction(uint8_t node, uint16_t sequence);
#endif
