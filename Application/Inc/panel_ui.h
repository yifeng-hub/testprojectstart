#ifndef PANEL_UI_H
#define PANEL_UI_H

#include <stdbool.h>
#include <stdint.h>
#include "mode_control.h"

#define PANEL_KEY_MODE  (1U << 0U)
#define PANEL_KEY_PLUS  (1U << 1U)
#define PANEL_KEY_MINUS (1U << 2U)
#define PANEL_DISPLAY_SIZE (12U * 8U)

typedef enum
{
    PANEL_CONTROL_NONE,
    PANEL_CONTROL_SELECT,
    PANEL_CONTROL_GEAR,
    PANEL_CONTROL_ZERO,
    PANEL_CONTROL_POWER_OFF,
    PANEL_CONTROL_VELOCITY_TEST,
    PANEL_CONTROL_LEAVE_VELOCITY_TEST,
    PANEL_CONTROL_RESET_PAIRING,
    PANEL_CONTROL_RESTORE_DEFAULTS
} panel_control_event_t;

typedef enum
{
    PANEL_PAIRING_INACTIVE,
    PANEL_PAIRING_HELD,
    PANEL_PAIRING_PROMPTED
} panel_pairing_chord_t;

typedef struct
{
    control_mode_t mode;
    control_mode_t quick_modes[2];
    uint8_t gear;
    uint8_t quick_index;
    uint8_t selection_slot;
    control_mode_t selection_origin;
    bool gait_observing;
    bool selecting;
    bool selection_changed;
    uint32_t selection_activity_ms;
    uint32_t selection_started_ms;
    bool keys_ready;
    uint8_t raw_keys;
    uint8_t keys;
    uint32_t raw_since_ms;
    uint32_t pressed_ms;
    uint32_t last_repeat_ms;
    uint32_t mode_released_ms;
    bool mode_pending;
    bool mode_double;
    bool repeat_started;
    bool chord_blocked;
    bool chord_armed;
    panel_pairing_chord_t pairing_chord;
    uint32_t pairing_flash_ms;
    uint32_t pairing_flash_duration_ms;
    uint32_t zero_result_ms;
    uint8_t zero_result;
    bool policy_hold_sent;
} panel_ui_t;

void PanelUi_Init(panel_ui_t *panel, uint32_t now_ms);
void PanelUi_Sync(panel_ui_t *panel, control_mode_t mode, uint8_t gear);
panel_control_event_t PanelUi_Process(panel_ui_t *panel, uint8_t keys, uint32_t now_ms);
void PanelUi_RestoreDefaults(panel_ui_t *panel, uint32_t now_ms);
void PanelUi_IndicateZero(panel_ui_t *panel, bool accepted, uint32_t now_ms);
void PanelUi_Draw(const panel_ui_t *panel, uint32_t now_ms, bool battery_valid,
                  uint8_t battery_percent, bool motor_fault, uint8_t display[PANEL_DISPLAY_SIZE]);

#endif
