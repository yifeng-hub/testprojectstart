#ifndef MODE_SINE_TEST_H
#define MODE_SINE_TEST_H

#include <stdbool.h>
#include <stdint.h>

#include "mode_control.h"

void ModeSineTest_Reset(void);
bool ModeSineTest_Ready(const mode_control_input_t *input);
bool ModeSineTest_WithinLimits(const mode_control_input_t *input);
bool ModeSineTest_Step(const mode_control_input_t *input, float torque_limit_nm,
                      uint32_t now_ms, mode_control_output_t *output);

#endif
