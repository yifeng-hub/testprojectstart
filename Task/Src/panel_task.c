#include "panel_task.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "canfd_app.h"
#include "panel_io.h"
#include "panel_ui.h"
#include "battery_gauge.h"
#include "board.h"
#include "bsp_vin_adc.h"
#include "bsp_voice.h"
#include "tuya_task.h"

#define PANEL_TASK_PERIOD_MS 10U
#define PANEL_POWER_SETTLE_MS 50U
#define PANEL_SHUTDOWN_DRAIN_MS 50U
#define PANEL_SHUTDOWN_RELEASE_SAMPLES 5U
#define PANEL_REFRESH_MS 1000U
#define PANEL_TASK_STACK_WORDS 384U
#define PANEL_TASK_PRIORITY (tskIDLE_PRIORITY + 1U)
#define PANEL_PERCENT_MAX 100U
#define PANEL_BATTERY_DEADBAND 5U
#define PANEL_MS_PER_SEC 1000U
#define VIN_SAMPLE_PERIOD_MS 100U

static panel_ui_t s_panel;
static bool s_ble_quick_pending;
static uint8_t s_ble_quick[2] = {MODE_STRONG, MODE_AI};
static bool s_ble_sync_pending;
static control_mode_t s_ble_sync_mode = MODE_STRONG;
static uint8_t s_ble_sync_gear = 5U;
static uint8_t s_frame[PANEL_DISPLAY_SIZE];
static uint8_t s_previous_frame[PANEL_DISPLAY_SIZE];
static uint32_t s_last_refresh;
static uint32_t s_mode_generation;
static uint8_t s_battery_percent;
static bool s_battery_seen;
static bool s_display_written;
static bsp_vin_adc_status_t s_vin_init_status;
static uint32_t s_vin_last_ms;
static bool s_vin_pending;

static uint32_t panel_now_ms(void)
{
    return (uint32_t)((uint64_t)xTaskGetTickCount() * PANEL_MS_PER_SEC / configTICK_RATE_HZ);
}

static void service_vin(uint32_t now)
{
    if (s_vin_pending)
    {
        uint16_t raw;
        uint32_t mv;
        const bsp_vin_adc_status_t status = BSP_VinAdcRead(&raw, &mv);
        (void)CANFD_AppPublishVin(mv, raw, (uint32_t)status);
        s_vin_pending = false;
    }
    if ((uint32_t)(now - s_vin_last_ms) < VIN_SAMPLE_PERIOD_MS)
    {
        return;
    }
    s_vin_last_ms = now;
    if (s_vin_init_status == BSP_VIN_ADC_VALID)
    {
        BSP_VinAdcStart();
        s_vin_pending = true;
    }
    else
    {
        (void)CANFD_AppPublishVin(0U, 0U, (uint32_t)s_vin_init_status);
    }
}

static void update_battery(uint8_t percent)
{
    const uint8_t delta = (percent >= s_battery_percent) ? (percent - s_battery_percent) :
                                                          (s_battery_percent - percent);
    if (!s_battery_seen || (delta >= PANEL_BATTERY_DEADBAND) || (percent == 0U) || (percent == PANEL_PERCENT_MAX))
    {
        s_battery_percent = percent;
    }
    s_battery_seen = true;
}

static void sync_control(const canfd_panel_state_t *state)
{
    s_panel.gait_observing = state->gait_observing;
    if ((state->generation != s_mode_generation) && !s_panel.selecting)
    {
        const control_mode_t mode = state->mode_selected ? state->mode : MODE_EMPTY;
        const uint8_t gear = state->mode_selected ? state->gear : s_panel.gear;
        PanelUi_Sync(&s_panel, mode, gear);
        s_mode_generation = state->generation;
    }
    if (state->battery_valid && !state->battery_from_gauge)
    {
        update_battery(state->battery_percent);
    }
    else
    {
        s_battery_seen = false;
    }
}

static void refresh_display(const canfd_panel_state_t *state, uint32_t now)
{
    const uint8_t percent = state->battery_from_gauge ? state->battery_percent : s_battery_percent;
    PanelUi_Draw(&s_panel, now, state->battery_valid, percent, state->motor_fault, s_frame);
    if (!s_display_written || (memcmp(s_frame, s_previous_frame, sizeof(s_frame)) != 0) ||
        ((uint32_t)(now - s_last_refresh) >= PANEL_REFRESH_MS))
    {
        PanelIo_WriteDisplay(s_frame);
        memcpy(s_previous_frame, s_frame, sizeof(s_previous_frame));
        s_last_refresh = now;
        s_display_written = true;
    }
}

static bool s_panel_zero_pending;

static void power_off_panel(void)
{
    uint32_t released = 0U;
    /* Allow the CAN stop frame to leave the controller before cutting motor power. */
    vTaskDelay(pdMS_TO_TICKS(PANEL_SHUTDOWN_DRAIN_MS));
    BOARD_MotorPowerOff();
    (void)bsp_voice_power(false);
    memset(s_frame, 0, sizeof(s_frame));
    PanelIo_WriteDisplay(s_frame);

    while (released < PANEL_SHUTDOWN_RELEASE_SAMPLES)
    {
        vTaskDelay(pdMS_TO_TICKS(PANEL_TASK_PERIOD_MS));
        released = ((PanelIo_ReadKeys() & PANEL_KEY_MODE) == 0U) ? (released + 1U) : 0U;
    }
    NVIC_SystemReset();
}

static void handle_control_event(panel_control_event_t event, const canfd_panel_state_t *state,
                                 uint32_t now)
{
    if (event == PANEL_CONTROL_RESTORE_DEFAULTS)
    {
        if (!CANFD_AppEnterPanelStandby(&s_mode_generation))
        {
            PanelUi_IndicateZero(&s_panel, false, now);
            return;
        }
        PanelUi_RestoreDefaults(&s_panel, now);
    }
    if ((event == PANEL_CONTROL_RESET_PAIRING) || (event == PANEL_CONTROL_RESTORE_DEFAULTS))
    {
        if (!Tuya_TaskRequestPairingReset())
        {
            PanelUi_IndicateZero(&s_panel, false, now);
        }
        return;
    }
    if (event == PANEL_CONTROL_POWER_OFF)
    {
        if (CANFD_AppRequestPowerOff())
        {
            power_off_panel();
        }
        else
        {
            PanelUi_IndicateZero(&s_panel, false, now);
        }
        return;
    }
    if (event == PANEL_CONTROL_LEAVE_VELOCITY_TEST)
    {
        if (!CANFD_AppSetGaitObservation(false) && !CANFD_AppModeLeaveVelocityTest() && state->mode_selected)
        {
            PanelUi_Sync(&s_panel, state->mode, state->gear);
        }
        return;
    }
    if (event == PANEL_CONTROL_VELOCITY_TEST)
    {
        if (CANFD_AppModeStartManualMit())
        {
            s_panel.selecting = false;
        }
        else
        {
            PanelUi_IndicateZero(&s_panel, false, now);
        }
        return;
    }
    if (event == PANEL_CONTROL_ZERO)
    {
        if (!s_panel_zero_pending)
        {
            s_panel_zero_pending = CANFD_AppModeZeroJoints();
            if (!s_panel_zero_pending)
            {
                PanelUi_IndicateZero(&s_panel, false, now);
            }
        }
        return;
    }
    const bool update_gear = (event == PANEL_CONTROL_GEAR) && state->mode_selected &&
                             (s_panel.mode == state->mode);
    if (((event == PANEL_CONTROL_SELECT) || update_gear) &&
        !CANFD_AppModeSelect(s_panel.mode, s_panel.gear))
    {
        if (state->mode_selected)
        {
            PanelUi_Sync(&s_panel, state->mode, state->gear);
        }
        else if (s_panel.mode == MODE_SINE_TEST)
        {
            PanelUi_Sync(&s_panel, s_panel.selection_origin, s_panel.gear);
        }
    }
}

static void panel_task(void *argument)
{
    TickType_t wake;
    (void)argument;
    PanelIo_Init();
    vTaskDelay(pdMS_TO_TICKS(PANEL_POWER_SETTLE_MS));
    PanelIo_InitDisplay();
    PanelUi_Init(&s_panel, panel_now_ms());
    s_vin_init_status = BSP_VinAdcInit();
    s_vin_last_ms = panel_now_ms() - VIN_SAMPLE_PERIOD_MS;
    BatteryGauge_Init(panel_now_ms());
    wake = xTaskGetTickCount();
    for (;;)
    {
        canfd_panel_state_t state = {0};
        const uint32_t now = panel_now_ms();
        battery_gauge_reading_t battery;
        service_vin(now);
        if (BatteryGauge_Poll(now, &battery))
        {
            (void)CANFD_AppPublishBattery(battery.soc_valid, battery.soc_percent,
                                         battery.current_valid, battery.current_ma);
        }
        if (CANFD_AppGetPanelState(&state))
        {
            sync_control(&state);
            if (s_panel_zero_pending && (state.joint_zero != CANFD_JOINT_ZERO_PENDING))
            {
                s_panel_zero_pending = false;
                PanelUi_IndicateZero(&s_panel, state.joint_zero == CANFD_JOINT_ZERO_DONE, now);
            }
        }
        handle_control_event(PanelUi_Process(&s_panel, PanelIo_ReadKeys(), now), &state, now);
        taskENTER_CRITICAL();
        if (s_ble_quick_pending)
        {
            s_panel.selecting = false;
            s_panel.quick_modes[0] = (control_mode_t)s_ble_quick[0];
            s_panel.quick_modes[1] = (control_mode_t)s_ble_quick[1];
            s_ble_quick_pending = false;
        }
        else
        {
            s_ble_quick[0] = (uint8_t)s_panel.quick_modes[0];
            s_ble_quick[1] = (uint8_t)s_panel.quick_modes[1];
        }
        if (s_ble_sync_pending)
        {
            s_panel.selecting = false;
            PanelUi_Sync(&s_panel, s_ble_sync_mode, s_ble_sync_gear);
            s_ble_sync_pending = false;
        }
        taskEXIT_CRITICAL();
        refresh_display(&state, now);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(PANEL_TASK_PERIOD_MS));
    }
}

bool Panel_TaskCreate(void)
{
    return xTaskCreate(panel_task, "Panel", PANEL_TASK_STACK_WORDS, NULL, PANEL_TASK_PRIORITY, NULL) == pdPASS;
}

void Panel_GetUiSelection(control_mode_t *mode, uint8_t *gear)
{
    taskENTER_CRITICAL();
    if (mode != NULL)
    {
        *mode = s_panel.mode;
    }
    if (gear != NULL)
    {
        *gear = s_panel.gear;
    }
    taskEXIT_CRITICAL();
}

void Panel_BleQuick(uint8_t quick[2], bool write)
{
    if (quick == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    if (write)
    {
        memcpy(s_ble_quick, quick, sizeof(s_ble_quick));
        s_ble_quick_pending = true;
    }
    else
    {
        memcpy(quick, s_ble_quick, sizeof(s_ble_quick));
    }
    taskEXIT_CRITICAL();
}

void Panel_SyncFromBluetooth(control_mode_t mode, uint8_t gear)
{
    taskENTER_CRITICAL();
    s_ble_sync_mode = mode;
    s_ble_sync_gear = gear;
    s_ble_sync_pending = true;
    taskEXIT_CRITICAL();
}
