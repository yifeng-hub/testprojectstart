#ifndef TUYA_TASK_H
#define TUYA_TASK_H

#include <stdbool.h>

bool Tuya_TaskCreate(void);
bool Tuya_TaskRequestPairingReset(void);
bool Tuya_TaskRequestDpReport(void);

#endif
