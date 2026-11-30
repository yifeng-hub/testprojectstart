#include <assert.h>
#include <stdio.h>
#include "panel_ui.h"

static unsigned battery_bars(const uint8_t *frame)
{
    static const unsigned groups[] = {9, 17, 13, 5, 1};
    unsigned count = 0;
    for (unsigned i = 0; i < 5; ++i)
    {
        unsigned base = groups[i] * 3;
        if (frame[base + 1])
        {
            assert(frame[base] == 25 && frame[base + 1] == 255 && frame[base + 2] == 25);
            ++count;
        }
    }
    return count;
}

int main(void)
{
    static const unsigned values[] = {0, 9, 10, 39, 40, 59, 60, 79, 80, 89, 90, 100};
    static const unsigned bars[] =   {1, 1,  1,  1,  2,  2,  3,  3,  4,  4,  5,   5};
    uint8_t frame[PANEL_DISPLAY_SIZE];
    PanelUi_Init();
    for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    {
        PanelUi_SetBattery(true, values[i], 0);
        PanelUi_BuildFrame(frame);
        assert(battery_bars(frame) == bars[i]);
        assert(frame[2 * 3] == 255 && frame[2 * 3 + 1] == 255 && frame[2 * 3 + 2] == 76);
    }
    PanelUi_SetBattery(true, 9, 500);
    PanelUi_BuildFrame(frame);
    assert(battery_bars(frame) == 0);
    PanelUi_SetBattery(true, 9, 1000);
    PanelUi_BuildFrame(frame);
    assert(battery_bars(frame) == 1);
    PanelUi_SetBattery(false, 100, 0);
    PanelUi_BuildFrame(frame);
    assert(battery_bars(frame) == 0);
    PanelUi_SetBattery(true, 255, 0);
    PanelUi_BuildFrame(frame);
    assert(battery_bars(frame) == 5);
    assert(!PanelUi_ProcessKeys(PANEL_KEY_MODE, 1000));
    assert(PanelUi_ProcessKeys(PANEL_KEY_MODE, 1020));
    PanelUi_BuildFrame(frame);
    assert(g_panel_mode == Strong && frame[2 * 3 + 2] == 255 && frame[2 * 3] == 0);
    assert(battery_bars(frame) == 5);
    puts("Battery thresholds, blink, invalid data and key/display coexistence passed.");
    return 0;
}
