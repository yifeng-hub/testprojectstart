#include "panel_ui.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define PANEL_DEBOUNCE_MS 20U
#define PANEL_DOUBLE_MS 300U
#define PANEL_LONG_MS 1000U
#define PANEL_ZERO_HOLD_MS 2000U
#define PANEL_POWER_OFF_HOLD_MS 2000U
#define PANEL_VELOCITY_TEST_HOLD_MS 3000U
#define PANEL_ZERO_RESULT_MS 600U
#define PANEL_PAIRING_PROMPT_MS 5000U
#define PANEL_PAIRING_RESTORE_MS 10000U
#define PANEL_PAIRING_FLASH_INTERVAL_MS 200U
#define PANEL_PAIRING_PROMPT_FLASH_MS (8U * PANEL_PAIRING_FLASH_INTERVAL_MS)
#define PANEL_PAIRING_RESTORE_FLASH_MS 2000U
#define PANEL_REPEAT_MS 50U
#define PANEL_SELECT_TIMEOUT_MS 13000U
#define PANEL_SELECT_FLASH_MS 500U
#define PANEL_OBSERVE_FLASH_MS 500U
#define PANEL_LOW_BATTERY_FLASH_MS 500U
#define PANEL_FAULT_FLASH_MS 200U
#define PANEL_LOW_BATTERY_PERCENT 10U
#define PANEL_MODE_CHORD (PANEL_KEY_PLUS | PANEL_KEY_MINUS)
#define PANEL_ZERO_CHORD (PANEL_KEY_MODE | PANEL_KEY_PLUS)
#define PANEL_PAIRING_CHORD (PANEL_KEY_MODE | PANEL_KEY_MINUS)
#define PANEL_MIN_GEAR 1U
#define PANEL_MAX_GEAR 8U
#define PANEL_DEFAULT_GEAR 5U
#define PANEL_QUICK_COUNT 2U
#define PANEL_RGB_COUNT 3U

typedef enum
{
    PANEL_EVENT_NONE,
    PANEL_EVENT_MODE,
    PANEL_EVENT_DOUBLE,
    PANEL_EVENT_PLUS,
    PANEL_EVENT_MINUS,
    PANEL_EVENT_PLUS_REPEAT,
    PANEL_EVENT_MINUS_REPEAT,
    PANEL_EVENT_CHORD,
    PANEL_EVENT_ZERO,
    PANEL_EVENT_POWER_OFF,
    PANEL_EVENT_VELOCITY_TEST,
    PANEL_EVENT_RESET_PAIRING,
    PANEL_EVENT_RESTORE_DEFAULTS
} panel_event_t;

enum
{
    PANEL_ZERO_HIDDEN = 0U,
    PANEL_ZERO_ACCEPTED,
    PANEL_ZERO_REJECTED
};

typedef struct
{
    uint8_t red;
    uint8_t green;
    uint8_t blue;
} panel_color_t;

static const control_mode_t s_modes[] = {
    MODE_STRONG, MODE_AI, MODE_SMALL, MODE_SOFT, MODE_LEFTWEAK, MODE_RIGHTWEAK, MODE_ADJUST, MODE_SINE_TEST,
};
#define PANEL_MODE_COUNT ((uint8_t)(sizeof(s_modes) / sizeof(s_modes[0])))

static const panel_color_t s_colors[MODE_MANUAL_MIT + 1U] = {
    [MODE_STRONG]    = {255U,   0U,   0U},
    [MODE_SOFT]      = { 76U, 255U, 255U},
    [MODE_EXERCISE]  = {255U, 255U,   0U},
    [MODE_ADJUST]    = {255U,   0U, 255U},
    [MODE_LEFTWEAK]  = {  0U, 255U,   0U},
    [MODE_RIGHTWEAK] = {255U, 178U, 204U},
    [MODE_AI]        = {  0U,   0U, 255U},
    [MODE_SMALL]     = {  0U, 255U, 255U},
    [MODE_DEMO]      = {255U, 127U,   0U},
    [MODE_SINE_TEST] = {255U, 255U, 255U},
    [MODE_VELOCITY_TEST] = {128U, 0U, 255U},
    [MODE_GAIT_ASSIST] = {225U, 0U, 255U},
    [MODE_MANUAL_MIT] = {128U, 0U, 255U},
};

static const uint8_t s_gear_groups[PANEL_MAX_GEAR] = {2U, 10U, 6U, 8U, 16U, 12U, 4U, 0U};
static const uint8_t s_battery_groups[] = {9U, 17U, 13U, 5U, 1U};

static uint8_t quick_slot(const panel_ui_t *panel, control_mode_t mode)
{
    uint8_t index;
    for (index = 0U; index < PANEL_QUICK_COUNT; index++)
    {
        if (panel->quick_modes[index] == mode)
        {
            return index;
        }
    }
    return PANEL_QUICK_COUNT;
}

static void initialize_presets(panel_ui_t *panel)
{
    panel->mode = MODE_STRONG;
    panel->gear = PANEL_DEFAULT_GEAR;
    panel->quick_modes[0] = MODE_STRONG;
    panel->quick_modes[1] = MODE_AI;
    panel->quick_index = 0U;
    panel->selecting = false;
    panel->selection_changed = false;
}

void PanelUi_Init(panel_ui_t *panel, uint32_t now_ms)
{
    memset(panel, 0, sizeof(*panel));
    panel->raw_since_ms = now_ms;
    initialize_presets(panel);
}

void PanelUi_RestoreDefaults(panel_ui_t *panel, uint32_t now_ms)
{
    initialize_presets(panel);
    panel->gait_observing = false;
    panel->pairing_flash_ms = now_ms;
    panel->pairing_flash_duration_ms = PANEL_PAIRING_RESTORE_FLASH_MS;
}

void PanelUi_Sync(panel_ui_t *panel, control_mode_t mode, uint8_t gear)
{
    const uint8_t slot = quick_slot(panel, mode);
    panel->mode = mode;
    if ((mode != MODE_VELOCITY_TEST) && (mode != MODE_MANUAL_MIT))
    {
        panel->gear = gear;
    }
    if (slot < PANEL_QUICK_COUNT)
    {
        panel->quick_index = slot;
    }
}

static bool is_chord(uint8_t keys)
{
    return (keys != 0U) && ((keys & (keys - 1U)) != 0U);
}

static panel_event_t key_released(panel_ui_t *panel, uint8_t previous, uint32_t now)
{
    uint32_t held = now - panel->pressed_ms;
    if (panel->chord_blocked || panel->repeat_started || (held < PANEL_DEBOUNCE_MS) || (held >= PANEL_LONG_MS))
    {
        return PANEL_EVENT_NONE;
    }
    if (previous == PANEL_KEY_PLUS)
    {
        return PANEL_EVENT_PLUS;
    }
    if (previous == PANEL_KEY_MINUS)
    {
        return PANEL_EVENT_MINUS;
    }
    if (previous == PANEL_KEY_MODE)
    {
        if (panel->mode == MODE_MANUAL_MIT)
        {
            return PANEL_EVENT_MODE;
        }
        if (panel->mode_double)
        {
            return PANEL_EVENT_DOUBLE;
        }
        panel->mode_pending = true;
        panel->mode_released_ms = now;
    }
    return PANEL_EVENT_NONE;
}

static panel_event_t pairing_release(const panel_ui_t *panel, uint8_t keys)
{
    if ((panel->pairing_chord == PANEL_PAIRING_INACTIVE) || ((keys & PANEL_KEY_PLUS) != 0U))
    {
        return PANEL_EVENT_NONE;
    }

    const uint32_t held = panel->raw_since_ms - panel->pressed_ms;
    if (held >= PANEL_PAIRING_RESTORE_MS)
    {
        return PANEL_EVENT_RESTORE_DEFAULTS;
    }
    return (panel->pairing_chord == PANEL_PAIRING_PROMPTED) ? PANEL_EVENT_RESET_PAIRING : PANEL_EVENT_NONE;
}

static panel_event_t key_transition(panel_ui_t *panel, uint8_t keys, uint32_t now)
{
    const uint8_t previous = panel->keys;
    const panel_event_t pairing_event = pairing_release(panel, keys);
    panel->keys = keys;
    panel->pairing_chord = PANEL_PAIRING_INACTIVE;
    if (keys == 0U)
    {
        const panel_event_t event = key_released(panel, previous, now);
        panel->chord_blocked = false;
        panel->chord_armed = false;
        panel->mode_double = false;
        return (pairing_event != PANEL_EVENT_NONE) ? pairing_event : event;
    }

    panel->pressed_ms = now;
    panel->repeat_started = false;
    panel->policy_hold_sent = false;
    if (panel->chord_blocked || is_chord(keys) || (previous != 0U))
    {
        panel->chord_armed = !panel->chord_blocked && (keys == PANEL_MODE_CHORD);
        if (!panel->chord_blocked && (keys == PANEL_PAIRING_CHORD))
        {
            panel->pairing_chord = PANEL_PAIRING_HELD;
        }
        panel->chord_blocked = true;
        panel->mode_pending = false;
        panel->mode_double = false;
        return pairing_event;
    }
    if ((keys == PANEL_KEY_MODE) && panel->mode_pending)
    {
        panel->mode_pending = false;
        panel->mode_double = true;
    }
    return PANEL_EVENT_NONE;
}

static panel_event_t key_held(panel_ui_t *panel, uint32_t now)
{
    if ((uint32_t)(now - panel->pressed_ms) < PANEL_LONG_MS)
    {
        return PANEL_EVENT_NONE;
    }
    if (panel->pairing_chord != PANEL_PAIRING_INACTIVE)
    {
        const uint32_t held = now - panel->pressed_ms;
        if (held >= PANEL_PAIRING_RESTORE_MS)
        {
            panel->pairing_chord = PANEL_PAIRING_INACTIVE;
            return PANEL_EVENT_RESTORE_DEFAULTS;
        }
        if ((held >= PANEL_PAIRING_PROMPT_MS) && (panel->pairing_chord == PANEL_PAIRING_HELD))
        {
            panel->pairing_chord = PANEL_PAIRING_PROMPTED;
            panel->pairing_flash_ms = now;
            panel->pairing_flash_duration_ms = PANEL_PAIRING_PROMPT_FLASH_MS;
        }
        return PANEL_EVENT_NONE;
    }
    if (panel->chord_armed)
    {
        panel->chord_armed = false;
        return PANEL_EVENT_CHORD;
    }
    if ((panel->keys == PANEL_ZERO_CHORD) && !panel->repeat_started &&
        ((uint32_t)(now - panel->pressed_ms) >= PANEL_ZERO_HOLD_MS))
    {
        panel->repeat_started = true;
        return PANEL_EVENT_ZERO;
    }
    if (!panel->chord_blocked && (panel->keys == PANEL_KEY_MODE) && !panel->repeat_started &&
        ((uint32_t)(now - panel->pressed_ms) >= PANEL_POWER_OFF_HOLD_MS))
    {
        panel->repeat_started = true;
        return PANEL_EVENT_POWER_OFF;
    }
    if (panel->chord_blocked || ((panel->keys != PANEL_KEY_PLUS) && (panel->keys != PANEL_KEY_MINUS)))
    {
        return PANEL_EVENT_NONE;
    }
    if ((panel->keys == PANEL_KEY_MINUS) &&
        ((uint32_t)(now - panel->pressed_ms) > PANEL_VELOCITY_TEST_HOLD_MS))
    {
        if (!panel->policy_hold_sent)
        {
            panel->policy_hold_sent = true;
            return PANEL_EVENT_VELOCITY_TEST;
        }
        return PANEL_EVENT_NONE;
    }
    if (panel->repeat_started && ((uint32_t)(now - panel->last_repeat_ms) < PANEL_REPEAT_MS))
    {
        return PANEL_EVENT_NONE;
    }
    panel->repeat_started = true;
    panel->last_repeat_ms = now;
    return (panel->keys == PANEL_KEY_PLUS) ? PANEL_EVENT_PLUS_REPEAT : PANEL_EVENT_MINUS_REPEAT;
}

static panel_event_t scan_keys(panel_ui_t *panel, uint8_t keys, uint32_t now)
{
    if (keys != panel->raw_keys)
    {
        panel->raw_keys = keys;
        panel->raw_since_ms = now;
    }
    if (!panel->keys_ready)
    {
        panel->keys_ready = (keys == 0U) && ((uint32_t)(now - panel->raw_since_ms) >= PANEL_DEBOUNCE_MS);
        return PANEL_EVENT_NONE;
    }
    if (panel->mode_pending && (keys != PANEL_PAIRING_CHORD) &&
        ((uint32_t)(now - panel->mode_released_ms) > PANEL_DOUBLE_MS) &&
        ((keys != PANEL_KEY_MODE) || ((uint32_t)(panel->raw_since_ms - panel->mode_released_ms) > PANEL_DOUBLE_MS)))
    {
        panel->mode_pending = false;
        return PANEL_EVENT_MODE;
    }
    if ((uint32_t)(now - panel->raw_since_ms) < PANEL_DEBOUNCE_MS)
    {
        return PANEL_EVENT_NONE;
    }
    if (keys != panel->keys)
    {
        return key_transition(panel, keys, now);
    }
    return key_held(panel, now);
}

static void finish_selection(panel_ui_t *panel)
{
    if (panel->selection_changed && (panel->selection_slot < PANEL_QUICK_COUNT) &&
        (panel->mode != MODE_SINE_TEST))
    {
        panel->quick_modes[panel->selection_slot] = panel->mode;
    }
    panel->selecting = false;
}

static void cycle_mode(panel_ui_t *panel, bool forward)
{
    uint8_t index = 0U;
    uint8_t current = 0U;
    control_mode_t skip = MODE_EMPTY;
    if (panel->selection_slot < PANEL_QUICK_COUNT)
    {
        skip = panel->quick_modes[1U - panel->selection_slot];
    }
    while ((current < PANEL_MODE_COUNT) && (s_modes[current] != panel->mode))
    {
        current++;
    }
    if (current < PANEL_MODE_COUNT)
    {
        index = forward ? ((current + 1U) % PANEL_MODE_COUNT) :
                          ((current + PANEL_MODE_COUNT - 1U) % PANEL_MODE_COUNT);
    }
    if (s_modes[index] == skip)
    {
        index = forward ? ((index + 1U) % PANEL_MODE_COUNT) : ((index + PANEL_MODE_COUNT - 1U) % PANEL_MODE_COUNT);
    }
    panel->mode = s_modes[index];
    panel->selection_changed = true;
}

static panel_control_event_t apply_event(panel_ui_t *panel, panel_event_t action, uint32_t now)
{
    uint8_t slot;
    if (action == PANEL_EVENT_RESET_PAIRING)
    {
        return PANEL_CONTROL_RESET_PAIRING;
    }
    if (action == PANEL_EVENT_RESTORE_DEFAULTS)
    {
        return PANEL_CONTROL_RESTORE_DEFAULTS;
    }
    if (action == PANEL_EVENT_ZERO)
    {
        return PANEL_CONTROL_ZERO;
    }
    if (action == PANEL_EVENT_POWER_OFF)
    {
        return PANEL_CONTROL_POWER_OFF;
    }
    if (action == PANEL_EVENT_VELOCITY_TEST)
    {
        return PANEL_CONTROL_VELOCITY_TEST;
    }
    if (panel->selecting)
    {
        if (action == PANEL_EVENT_MODE)
        {
            finish_selection(panel);
            return PANEL_CONTROL_SELECT;
        }
        else if ((action == PANEL_EVENT_PLUS) || (action == PANEL_EVENT_MINUS))
        {
            cycle_mode(panel, action == PANEL_EVENT_PLUS);
            panel->selection_activity_ms = now;
        }
        return PANEL_CONTROL_NONE;
    }
    switch (action)
    {
        case PANEL_EVENT_CHORD:
            if ((panel->mode != MODE_EXERCISE) && (panel->mode != MODE_VELOCITY_TEST) && (panel->mode != MODE_MANUAL_MIT))
            {
                panel->selection_slot = quick_slot(panel, panel->mode);
                panel->selecting = true;
                panel->selection_origin = panel->mode;
                panel->selection_changed = false;
                panel->selection_activity_ms = now;
                panel->selection_started_ms = now;
            }
            return PANEL_CONTROL_NONE;
        case PANEL_EVENT_MODE:
            if ((panel->mode == MODE_VELOCITY_TEST) || (panel->mode == MODE_GAIT_ASSIST) ||
                (panel->mode == MODE_MANUAL_MIT))
            {
                panel->mode = MODE_EMPTY;
                return PANEL_CONTROL_LEAVE_VELOCITY_TEST;
            }
            if ((panel->mode == MODE_DEMO) || (panel->mode == MODE_SINE_TEST))
            {
                panel->mode = MODE_EMPTY;
                return PANEL_CONTROL_SELECT;
            }
            slot = quick_slot(panel, panel->mode);
            if (slot < PANEL_QUICK_COUNT)
            {
                panel->quick_index = slot;
            }
            panel->quick_index = (panel->quick_index + 1U) % PANEL_QUICK_COUNT;
            panel->mode = panel->quick_modes[panel->quick_index];
            return PANEL_CONTROL_SELECT;
        case PANEL_EVENT_DOUBLE:
            if ((panel->mode == MODE_VELOCITY_TEST) || (panel->mode == MODE_GAIT_ASSIST) ||
                (panel->mode == MODE_MANUAL_MIT))
            {
                panel->mode = MODE_EMPTY;
                return PANEL_CONTROL_LEAVE_VELOCITY_TEST;
            }
            panel->mode = MODE_EXERCISE;
            return PANEL_CONTROL_SELECT;
        case PANEL_EVENT_PLUS:
        case PANEL_EVENT_PLUS_REPEAT:
            if ((panel->mode != MODE_SINE_TEST) && (panel->mode != MODE_VELOCITY_TEST) &&
                (panel->mode != MODE_MANUAL_MIT) && (panel->gear < PANEL_MAX_GEAR))
            {
                panel->gear++;
                return PANEL_CONTROL_GEAR;
            }
            return PANEL_CONTROL_NONE;
        case PANEL_EVENT_MINUS:
        case PANEL_EVENT_MINUS_REPEAT:
            if ((panel->mode != MODE_SINE_TEST) && (panel->mode != MODE_VELOCITY_TEST) &&
                (panel->mode != MODE_MANUAL_MIT) && (panel->gear > PANEL_MIN_GEAR))
            {
                panel->gear--;
                return PANEL_CONTROL_GEAR;
            }
            return PANEL_CONTROL_NONE;
        default:
            return PANEL_CONTROL_NONE;
    }
}

panel_control_event_t PanelUi_Process(panel_ui_t *panel, uint8_t keys, uint32_t now_ms)
{
    if (panel->selecting && ((uint32_t)(now_ms - panel->selection_activity_ms) >= PANEL_SELECT_TIMEOUT_MS))
    {
        panel->mode = panel->selection_origin;
        panel->selecting = false;
    }
    return apply_event(panel, scan_keys(panel, keys, now_ms), now_ms);
}

void PanelUi_IndicateZero(panel_ui_t *panel, bool accepted, uint32_t now_ms)
{
    panel->zero_result = accepted ? PANEL_ZERO_ACCEPTED : PANEL_ZERO_REJECTED;
    panel->zero_result_ms = now_ms;
}

static void draw_group(uint8_t display[PANEL_DISPLAY_SIZE], uint8_t group, panel_color_t color)
{
    const uint8_t base = group * PANEL_RGB_COUNT;
    display[base] = color.blue;
    display[base + 1U] = color.green;
    display[base + 2U] = color.red;
}

static void draw_battery(uint8_t *display, uint32_t now, bool valid, uint8_t percent, bool fault)
{
    static const uint8_t thresholds[] = {0U, 40U, 60U, 80U, 90U};
    const panel_color_t color = fault ? (panel_color_t){255U, 0U, 0U} : (panel_color_t){25U, 255U, 25U};
    uint8_t index;
    if (fault && (((now / PANEL_FAULT_FLASH_MS) & 1U) != 0U))
    {
        return;
    }
    if (!fault && (!valid || ((percent < PANEL_LOW_BATTERY_PERCENT) &&
                              (((now / PANEL_LOW_BATTERY_FLASH_MS) & 1U) != 0U))))
    {
        return;
    }
    for (index = 0U; index < sizeof(s_battery_groups); index++)
    {
        if (percent < thresholds[index])
        {
            break;
        }
        draw_group(display, s_battery_groups[index], color);
    }
}

void PanelUi_Draw(const panel_ui_t *panel, uint32_t now_ms, bool battery_valid,
                  uint8_t battery_percent, bool motor_fault, uint8_t display[PANEL_DISPLAY_SIZE])
{
    const uint32_t selection_ms = now_ms - panel->selection_started_ms;
    const uint32_t pairing_ms = now_ms - panel->pairing_flash_ms;
    const uint8_t gear = (panel->gear <= PANEL_MAX_GEAR) ? panel->gear : PANEL_MAX_GEAR;
    uint8_t index;
    memset(display, 0, PANEL_DISPLAY_SIZE);
    if (pairing_ms < panel->pairing_flash_duration_ms)
    {
        const bool restore = panel->pairing_flash_duration_ms == PANEL_PAIRING_RESTORE_FLASH_MS;
        const bool lit = ((pairing_ms / PANEL_PAIRING_FLASH_INTERVAL_MS) & 1U) == 0U;
        if (lit)
        {
            const panel_color_t color = s_colors[restore ? MODE_STRONG : MODE_AI];
            for (index = 0U; index < gear; ++index)
            {
                draw_group(display, s_gear_groups[index], color);
            }
        }
        if (lit || !restore || motor_fault)
        {
            draw_battery(display, now_ms, battery_valid, battery_valid ? battery_percent : 0U, motor_fault);
        }
        return;
    }
    if (!motor_fault && (panel->zero_result != PANEL_ZERO_HIDDEN) &&
        ((uint32_t)(now_ms - panel->zero_result_ms) < PANEL_ZERO_RESULT_MS))
    {
        const panel_color_t color = (panel->zero_result == PANEL_ZERO_ACCEPTED) ?
                                    s_colors[MODE_LEFTWEAK] : s_colors[MODE_STRONG];
        for (index = 0U; index < PANEL_MAX_GEAR; ++index)
        {
            draw_group(display, s_gear_groups[index], color);
        }
    }
    else if (panel->gait_observing)
    {
        if (((now_ms / PANEL_OBSERVE_FLASH_MS) & 1U) == 0U)
        {
            draw_group(display, s_gear_groups[0], s_colors[MODE_VELOCITY_TEST]);
        }
    }
    else if ((panel->mode >= MODE_STRONG) && (panel->mode <= MODE_MANUAL_MIT) &&
        (!panel->selecting || (((selection_ms / PANEL_SELECT_FLASH_MS) & 1U) == 0U)))
    {
        const uint8_t displayed_gear = ((panel->mode == MODE_VELOCITY_TEST) || (panel->mode == MODE_MANUAL_MIT)) ?
                                       PANEL_MAX_GEAR : gear;
        for (index = 0U; index < displayed_gear; index++)
        {
            draw_group(display, s_gear_groups[index], s_colors[panel->mode]);
        }
    }
    draw_battery(display, now_ms, battery_valid, battery_valid ? battery_percent : 0U, motor_fault);
}
