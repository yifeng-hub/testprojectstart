#ifndef WEAR_DETECTION_H
#define WEAR_DETECTION_H
#include <stdint.h>
#include <stdbool.h>
#include "mode_control.h"

typedef enum
{
    WEAR_UNKNOWN = 0,
    WEAR_MONITORING = 1, /* Not evidence of correctly worn equipment. */
    WEAR_PROBING = 2,
    WEAR_DETACHED = 3,
    WEAR_INPUT_INVALID = 4
} wear_state_t;

typedef struct
{
    wear_state_t state;
    bool override_mode;
    bool inhibit;
    float torque_nm[MODE_CONTROL_SIDE_COUNT];
    float velocity_rad_s[MODE_CONTROL_SIDE_COUNT];
    float kd[MODE_CONTROL_SIDE_COUNT];
} wear_output_t;

/* All functions belong to the single business-control task.
 * Cancel drops a probe but preserves the detached latch. Reset is explicit. */
void WearDetection_Reset(void);
void WearDetection_Cancel(void);
bool WearDetection_ProbeActive(void);
bool WearDetection_FeedbackValid(const mode_control_input_t *input, uint32_t now_ms);
void WearDetection_Step(bool enabled, const mode_control_input_t *input, const mode_control_output_t *mode,
                        uint32_t now_ms, wear_output_t *output);
#endif
