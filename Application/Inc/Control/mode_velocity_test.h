#ifndef MODE_VELOCITY_TEST_H
#define MODE_VELOCITY_TEST_H

#include <stdint.h>
#include <stdbool.h>
#include "mode_control.h"

#define MODE_VELOCITY_TEST_MAX_FEEDBACK_AGE_MS 15U
#define MODE_VELOCITY_TEST_PEAK_GEAR 8U

void ModeVelocityTest_Reset(void);
float ModeVelocityTest_TorqueLimit(const mode_control_config_t *config);
bool ModeVelocityTest_WithinLimits(const mode_control_input_t *input);
float ModeVelocityTest_AssistTorque(float feedback_rpm, float requested_nm, float torque_limit_nm);
bool ModeVelocityTest_Step(const mode_control_config_t *config, const mode_control_input_t *input,
                           uint32_t now_ms, mode_control_output_t *output);

#endif
