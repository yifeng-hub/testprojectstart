#ifndef X1_POSTURE_H
#define X1_POSTURE_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_attitude.h"
#include "mode_control.h"

enum
{
    X1_POSTURE_FEATURES = 10U,
    X1_POSTURE_HISTORY = 20U,
    X1_POSTURE_INPUTS = X1_POSTURE_FEATURES * X1_POSTURE_HISTORY,
    X1_POSTURE_STRONG_SAMPLES = 40U
};

typedef struct
{
    float history[X1_POSTURE_INPUTS];
    uint8_t votes[X1_POSTURE_HISTORY];
    uint8_t feature_count;
    uint8_t vote_count;
    uint8_t strong_count;
} x1_posture_state_t;

typedef struct
{
    control_posture_t posture;
    control_mode_t ai_mode;
} x1_posture_result_t;

void X1Posture_Reset(x1_posture_state_t *state);
/* Feed one aligned, time-matched sample every 30 ms. Reset on loss of either source. */
bool X1Posture_Step(x1_posture_state_t *state, const imu_attitude_t *attitude,
                    const float joint_rpm[MODE_CONTROL_SIDE_COUNT], x1_posture_result_t *result);

#endif
