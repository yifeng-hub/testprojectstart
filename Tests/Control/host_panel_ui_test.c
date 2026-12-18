#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "panel_ui.h"

#define TICK_MS 10U
#define CHECK(condition) verify((condition), #condition, __LINE__)

static panel_ui_t s_panel;
static uint32_t s_now;
static uint32_t s_checks;
static panel_control_event_t s_last_event;

static void verify(bool passed, const char *name, uint32_t line)
{
    s_checks++;
    if (!passed)
    {
        fprintf(stderr, "Panel check failed at line %u: %s\n", line, name);
        exit(EXIT_FAILURE);
    }
}

static uint32_t hold(uint8_t keys, uint32_t duration)
{
    uint32_t requests = 0U;
    while (duration > 0U)
    {
        s_now += TICK_MS;
        duration -= TICK_MS;
        const panel_control_event_t event = PanelUi_Process(&s_panel, keys, s_now);
        if (event != PANEL_CONTROL_NONE)
        {
            s_last_event = event;
            requests++;
        }
    }
    return requests;
}

static uint32_t tap(uint8_t key)
{
    uint32_t requests = hold(key, 60U);
    return requests + hold(0U, 60U);
}

static void reset_panel(void)
{
    s_now = 0U;
    s_last_event = PANEL_CONTROL_NONE;
    PanelUi_Init(&s_panel, s_now);
}

static void test_velocity_long_press(void)
{
    reset_panel();
    (void)hold(0U, 50U);
    (void)hold(PANEL_KEY_MINUS, 3030U);
    CHECK(s_last_event != PANEL_CONTROL_VELOCITY_TEST);
    CHECK(hold(PANEL_KEY_MINUS, 10U) == 1U && s_last_event == PANEL_CONTROL_VELOCITY_TEST);
    CHECK(hold(PANEL_KEY_MINUS, 1000U) == 0U);
    CHECK(hold(0U, 50U) == 0U);
    const uint8_t previous_gear = s_panel.gear;
    PanelUi_Sync(&s_panel, MODE_VELOCITY_TEST, 8U);
    CHECK(tap(PANEL_KEY_PLUS) == 0U && s_panel.gear == previous_gear);
    CHECK(tap(PANEL_KEY_MODE) == 0U);
    CHECK(hold(0U, 310U) == 1U && s_last_event == PANEL_CONTROL_LEAVE_VELOCITY_TEST &&
          s_panel.mode == MODE_EMPTY);
}

static void test_keys(void)
{
    reset_panel();
    CHECK(hold(PANEL_KEY_PLUS, 1800U) == 0U);
    CHECK(hold(0U, 50U) == 0U);
    CHECK(s_panel.gear == 5U && s_panel.mode == MODE_STRONG);
    CHECK(hold(PANEL_KEY_PLUS, 10U) == 0U);
    CHECK(hold(0U, 50U) == 0U);
    CHECK(tap(PANEL_KEY_PLUS) == 1U && s_panel.gear == 6U);
    CHECK(s_last_event == PANEL_CONTROL_GEAR);
    CHECK(hold(PANEL_KEY_PLUS, 1400U) == 2U && s_panel.gear == 8U);
    CHECK(hold(0U, 50U) == 0U);
    CHECK(hold(PANEL_KEY_MINUS, 1600U) == 7U && s_panel.gear == 1U);
    CHECK(hold(0U, 50U) == 0U);
    CHECK(tap(PANEL_KEY_MODE) == 0U);
    CHECK(hold(0U, 310U) == 1U && s_panel.mode == MODE_AI);
    CHECK(s_last_event == PANEL_CONTROL_SELECT);
    CHECK(tap(PANEL_KEY_MODE) == 0U);
    CHECK(tap(PANEL_KEY_MODE) == 1U && s_panel.mode == MODE_EXERCISE);
    CHECK(hold(0U, 310U) == 0U);
    CHECK(hold(PANEL_KEY_MODE, 1800U) == 0U);
    CHECK(hold(0U, 400U) == 0U && s_panel.mode == MODE_EXERCISE);
    CHECK(hold(PANEL_KEY_MODE, 2020U) == 0U);
    CHECK(hold(PANEL_KEY_MODE, 10U) == 1U && s_last_event == PANEL_CONTROL_POWER_OFF);
    CHECK(hold(PANEL_KEY_MODE, 1500U) == 0U);
    CHECK(hold(0U, 400U) == 0U && s_panel.mode == MODE_EXERCISE);
}

static void test_zero_chord(void)
{
    const uint8_t zero_chord = PANEL_KEY_MODE | PANEL_KEY_PLUS;
    reset_panel();
    (void)hold(0U, 50U);
    CHECK(hold(zero_chord, 2020U) == 0U);
    CHECK(hold(zero_chord, 10U) == 1U && s_last_event == PANEL_CONTROL_ZERO);
    CHECK(hold(zero_chord, 1200U) == 0U);
    CHECK(hold(PANEL_KEY_MODE, 2500U) == 0U);
    CHECK(hold(0U, 400U) == 0U);
    CHECK(hold(PANEL_KEY_MODE, 1800U) == 0U);
    CHECK(hold(zero_chord, 2020U) == 0U);
    CHECK(hold(zero_chord, 10U) == 1U && s_last_event == PANEL_CONTROL_ZERO);
    CHECK(hold(PANEL_KEY_PLUS, 300U) == 0U && s_panel.gear == 5U);
    CHECK(hold(0U, 400U) == 0U);
}

static void test_pairing_chord(void)
{
    const uint8_t chord = PANEL_KEY_MODE | PANEL_KEY_MINUS;
    uint8_t display[PANEL_DISPLAY_SIZE];
    reset_panel();
    (void)hold(0U, 50U);
    CHECK(hold(chord, 4990U) == 0U);
    CHECK(hold(0U, 60U) == 0U);
    CHECK(hold(chord, 5000U) == 0U && s_panel.pairing_chord == PANEL_PAIRING_HELD);
    CHECK(hold(chord, 60U) == 0U && s_panel.pairing_chord == PANEL_PAIRING_PROMPTED);
    PanelUi_Draw(&s_panel, s_now, false, 0U, false, display);
    CHECK(display[6] == 255U && display[8] == 0U);
    PanelUi_Draw(&s_panel, s_now + 200U, false, 0U, false, display);
    CHECK(display[6] == 0U && display[8] == 0U);
    CHECK(hold(PANEL_KEY_MODE, 30U) == 1U && s_last_event == PANEL_CONTROL_RESET_PAIRING);
    CHECK(hold(PANEL_KEY_MODE, 2500U) == 0U);
    CHECK(hold(0U, 60U) == 0U);
    CHECK(hold(PANEL_KEY_MINUS, 60U) == 0U);
    CHECK(hold(chord, 10020U) == 0U);
    CHECK(hold(chord, 10U) == 1U && s_last_event == PANEL_CONTROL_RESTORE_DEFAULTS);
    s_panel.mode = MODE_SOFT;
    s_panel.gear = 2U;
    s_panel.quick_modes[0] = MODE_SOFT;
    PanelUi_RestoreDefaults(&s_panel, s_now);
    CHECK(s_panel.mode == MODE_STRONG && s_panel.gear == 5U);
    CHECK(s_panel.quick_modes[0] == MODE_STRONG && s_panel.quick_modes[1] == MODE_AI);
    CHECK(hold(chord, 1000U) == 0U);
    CHECK(hold(0U, 60U) == 0U);
    CHECK(hold(chord, 5300U) == 0U);
    CHECK(hold(chord | PANEL_KEY_PLUS, 60U) == 0U);
    CHECK(hold(0U, 60U) == 0U);

    CHECK(tap(PANEL_KEY_MODE) == 0U);
    CHECK(hold(0U, 270U) == 0U);
    CHECK(hold(chord, 5300U) == 0U && !s_panel.mode_pending && s_panel.mode == MODE_STRONG);
    CHECK(hold(PANEL_KEY_MINUS, 40U) == 1U && s_last_event == PANEL_CONTROL_RESET_PAIRING);
    CHECK(hold(PANEL_KEY_MINUS, 3100U) == 0U);
}

static void test_selection(void)
{
    const uint8_t chord = PANEL_KEY_PLUS | PANEL_KEY_MINUS;
    reset_panel();
    (void)hold(0U, 50U);
    CHECK(hold(chord, 1100U) == 0U && s_panel.selecting);
    CHECK(hold(PANEL_KEY_PLUS, 90U) == 0U);
    CHECK(hold(0U, 90U) == 0U);
    CHECK(tap(PANEL_KEY_PLUS) == 0U && s_panel.mode == MODE_SMALL);
    CHECK(s_panel.quick_modes[0] == MODE_STRONG);
    CHECK(tap(PANEL_KEY_MODE) == 0U);
    CHECK(hold(0U, 310U) == 1U);
    CHECK(!s_panel.selecting && s_panel.quick_modes[0] == MODE_SMALL);
    CHECK(tap(PANEL_KEY_MODE) == 0U);
    CHECK(hold(0U, 310U) == 1U && s_panel.mode == MODE_AI);
    CHECK(hold(chord, 1100U) == 0U && s_panel.selecting);
    CHECK(hold(0U, 100U) == 0U);
    CHECK(tap(PANEL_KEY_MINUS) == 0U && s_panel.mode == MODE_STRONG);
    CHECK(hold(0U, 13000U) == 0U);
    CHECK(!s_panel.selecting && s_panel.mode == MODE_AI && s_panel.quick_modes[1] == MODE_AI);
}

static void test_sine_selection(void)
{
    uint8_t display[PANEL_DISPLAY_SIZE];
    reset_panel();
    (void)hold(0U, 50U);
    CHECK(hold(PANEL_KEY_PLUS | PANEL_KEY_MINUS, 1100U) == 0U && s_panel.selecting);
    CHECK(hold(0U, 100U) == 0U);
    CHECK(tap(PANEL_KEY_MINUS) == 0U && s_panel.mode == MODE_SINE_TEST);
    CHECK(tap(PANEL_KEY_MODE) == 0U);
    CHECK(hold(0U, 310U) == 1U && s_last_event == PANEL_CONTROL_SELECT);
    CHECK(s_panel.quick_modes[0] == MODE_STRONG && s_panel.quick_modes[1] == MODE_AI);
    PanelUi_Draw(&s_panel, s_now, false, 0U, false, display);
    CHECK(display[6] == 255U && display[7] == 255U && display[8] == 255U);
    CHECK(tap(PANEL_KEY_PLUS) == 0U && s_panel.gear == 5U);
    CHECK(tap(PANEL_KEY_MODE) == 0U);
    CHECK(hold(0U, 310U) == 1U && s_panel.mode == MODE_EMPTY);
}

static void test_display(void)
{
    uint8_t display[PANEL_DISPLAY_SIZE];
    reset_panel();
    PanelUi_Sync(&s_panel, MODE_AI, 2U);
    PanelUi_Draw(&s_panel, 0U, true, 60U, false, display);
    CHECK(display[6] == 255U && display[7] == 0U && display[8] == 0U);
    CHECK(display[30] == 255U && display[18] == 0U);
    CHECK(display[28] == 255U && display[52] == 255U && display[40] == 255U && display[16] == 0U);
    PanelUi_Draw(&s_panel, 500U, true, 9U, false, display);
    CHECK(display[28] == 0U);
    PanelUi_Draw(&s_panel, 0U, false, 100U, false, display);
    CHECK(display[28] == 0U);
    PanelUi_Draw(&s_panel, 0U, false, 0U, true, display);
    CHECK(display[28] == 0U && display[29] == 255U);
    PanelUi_Draw(&s_panel, 200U, false, 0U, true, display);
    CHECK(display[29] == 0U);
    PanelUi_IndicateZero(&s_panel, true, 300U);
    PanelUi_Draw(&s_panel, 300U, true, 60U, false, display);
    CHECK(display[7] == 255U && display[19] == 255U && display[8] == 0U);
    PanelUi_Draw(&s_panel, 900U, true, 60U, false, display);
    CHECK(display[6] == 255U && display[7] == 0U);
}

static void test_observation_display(void)
{
    uint8_t display[PANEL_DISPLAY_SIZE];
    reset_panel();
    PanelUi_Sync(&s_panel, MODE_VELOCITY_TEST, 8U);
    s_panel.gait_observing = true;
    PanelUi_Draw(&s_panel, 0U, false, 0U, false, display);
    CHECK(display[6] == 255U && display[8] == 128U && display[30] == 0U);
    PanelUi_Draw(&s_panel, 500U, false, 0U, false, display);
    CHECK(display[6] == 0U && display[8] == 0U && display[30] == 0U);
    s_panel.gait_observing = false;
    PanelUi_Draw(&s_panel, 500U, false, 0U, false, display);
    CHECK(display[6] == 255U && display[8] == 128U && display[30] == 255U);
}

static void test_manual_mit_exit(void)
{
    reset_panel();
    (void)hold(0U, 50U);
    PanelUi_Sync(&s_panel, MODE_MANUAL_MIT, 8U);
    CHECK(tap(PANEL_KEY_MODE) == 1U);
    CHECK(s_last_event == PANEL_CONTROL_LEAVE_VELOCITY_TEST && s_panel.mode == MODE_EMPTY);
}

int32_t main(void)
{
    test_keys();
    test_zero_chord();
    test_pairing_chord();
    test_velocity_long_press();
    test_selection();
    test_sine_selection();
    test_display();
    test_observation_display();
    test_manual_mit_exit();
    printf("PASS: %u panel checks\n", s_checks);
    return EXIT_SUCCESS;
}
