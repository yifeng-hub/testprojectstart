#ifndef PANEL_TASK_H
#define PANEL_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "mode_control.h"

bool Panel_TaskCreate(void);
void Panel_GetUiSelection(control_mode_t *mode, uint8_t *gear);
void Panel_BleQuick(uint8_t quick[2], bool write);
void Panel_SyncFromBluetooth(control_mode_t mode, uint8_t gear);

#endif
