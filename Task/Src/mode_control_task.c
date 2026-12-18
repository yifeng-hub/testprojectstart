#include "mode_control_task.h"
#include "mode_control.h"
#include "wear_detection.h"
#include "mode_register_port.h"
#include "canfd_app.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define MODE_TASK_STACK_WORDS 768U
#define MODE_TASK_PRIORITY (tskIDLE_PRIORITY + 2U)
static uint32_t s_generation;
static uint32_t s_gait_generation;
static gait_phase_result_t s_gait_result;
static control_mode_t s_effective = MODE_EMPTY;

static void reset_computation(void)
{
    ModeControl_Reset();
    WearDetection_Cancel();
    ModeActuator_Reset();
    GaitAssist_Reset();
    s_effective = MODE_EMPTY;
}

static void run_control_cycle(void)
{
    mode_control_config_t config;
    mode_control_input_t input;
    mode_control_output_t mode;
    wear_output_t wear;
    mode_command_registers_t commands[MODE_CONTROL_SIDE_COUNT];
    uint32_t generation;
    uint32_t now;
    if (!ModeRegisters_Read(&config, &input, &generation))
    {
        reset_computation();
        return;
    }
    if (s_generation != generation)
    {
        reset_computation();
        s_generation = generation;
    }
    now = (uint32_t)((uint64_t)xTaskGetTickCount() * 1000U / configTICK_RATE_HZ);
    input.probe_active = WearDetection_ProbeActive();
    if (config.mode == MODE_GAIT_ASSIST)
    {
        const gait_phase_result_t *phase = (s_gait_generation == generation) ? &s_gait_result : NULL;
        GaitAssist_Step(phase, &input, now, &mode);
    }
    else if (!ModeControl_Step(&config, &input, now, &mode))
    {
        ModeRegisters_Abort(generation);
        reset_computation();
        return;
    }
    if (s_effective != mode.effective_mode)
    {
        WearDetection_Cancel();
        s_effective = mode.effective_mode;
    }
    WearDetection_Step(config.wear_detection_enabled, &input, &mode, now, &wear);
    if (!ModeActuator_BuildRegisters(&mode, &wear, now, commands) ||
        !ModeRegisters_WriteControl(generation, &mode, commands))
    {
        ModeRegisters_Abort(generation);
        reset_computation();
    }
}

static void run_gait_cycle(void)
{
    gait_phase_input_t input;
    gait_phase_result_t result = {0};
    uint32_t generation;
    const gait_phase_state_t state = CANFD_AppReadGait(&input, &generation);
    if (state == GAIT_PHASE_OFF)
    {
        GaitPhase_Reset();
        s_gait_result = (gait_phase_result_t){0};
        return;
    }
    if ((state != GAIT_PHASE_READY) || (generation != s_gait_generation))
    {
        GaitPhase_Reset();
        s_gait_generation = generation;
    }
    result.time_ms = input.time_ms;
    result.state = state;
    if (state == GAIT_PHASE_READY)
    {
        GaitPhase_Step(&input, &result);
    }
    s_gait_result = result;
    CANFD_AppWriteGait(generation, &result);
}

static void mode_control_task(void *argument)
{
    TickType_t wake;
    TickType_t previous;
    TickType_t now;
    (void)argument;
    reset_computation();
    WearDetection_Reset();
    wake = xTaskGetTickCount();
    previous = wake;
    for (;;)
    {
        now = xTaskGetTickCount();
        /* Never catch up missed physical output cycles after a long stall. */
        if ((now - previous) > pdMS_TO_TICKS(MODE_CONTROL_MAX_AGE_MS))
        {
            ModeRegisters_Abort(s_generation);
            reset_computation();
            wake = now;
        }
        if ((now - previous) > pdMS_TO_TICKS(MODE_CONTROL_PERIOD_MS))
        {
            wake = now;
        }
        previous = now;
        run_gait_cycle();
        run_control_cycle();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(MODE_CONTROL_PERIOD_MS));
    }
}

bool ModeControl_TaskCreate(void)
{
    return xTaskCreate(mode_control_task, "ModeControl", MODE_TASK_STACK_WORDS, NULL, MODE_TASK_PRIORITY,
                       NULL) == pdPASS;
}
