#ifndef GAIT_PHASE_MODEL_H
#define GAIT_PHASE_MODEL_H
#include <stdint.h>
#include <stdbool.h>
#include "mode_control.h"

enum { GAIT_PHASE_COUNT = 4U, GAIT_PHASE_WINDOW = 25U, GAIT_PHASE_AXES = 3U };
typedef enum
{
    GAIT_PHASE_OFF = 0U,
    GAIT_PHASE_WAITING = 1U,
    GAIT_PHASE_WARMUP = 2U,
    GAIT_PHASE_READY = 3U
} gait_phase_state_t;
typedef struct
{
    uint32_t time_ms;
    float joint_rad[2];
    float joint_rad_s[2];
    int32_t accel_mg[GAIT_PHASE_AXES];
    int32_t gyro_mdps[GAIT_PHASE_AXES];
} gait_phase_input_t;
typedef struct
{
    uint32_t time_ms;
    gait_phase_state_t state;
    uint32_t history_count;
    float walking;
    float phase[GAIT_PHASE_COUNT]; /* left/right heel, then left/right toe */
} gait_phase_result_t;

void GaitPhase_Reset(void);
void GaitPhase_Step(const gait_phase_input_t *input, gait_phase_result_t *result);
void GaitAssist_Reset(void);
bool GaitAssist_AllowsPair(const gait_phase_result_t *phase, const mode_control_input_t *input,
                           uint8_t flexion_side, uint32_t now);
void GaitAssist_Step(const gait_phase_result_t *phase, const mode_control_input_t *input,
                     uint32_t now, mode_control_output_t *output);
#endif
