#ifndef PANEL_IO_H
#define PANEL_IO_H

#include <stdbool.h>
#include <stdint.h>
#include "panel_ui.h"

void PanelIo_Init(void);
void PanelIo_WaitForPowerOn(void);
uint8_t PanelIo_ReadKeys(void);
void PanelIo_InitDisplay(void);
void PanelIo_WriteDisplay(const uint8_t display[PANEL_DISPLAY_SIZE]);

#endif
