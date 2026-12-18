#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "Control/mode_sine_test.h"

enum
{
    SINE_TEST_PERIOD_MS = 12000U,
    SINE_TEST_RAMP_MS = 2000U,
    SINE_TEST_MS_PER_SECOND = 1000U
};

#define SINE_TEST_AMPLITUDE_DEG (90.0f)
#define SINE_TEST_LIMIT_DEG (95.0f)
#define SINE_TEST_LIMIT_RPM (20.0f)
#define SINE_TEST_START_DEG (5.0f)
#define SINE_TEST_START_RPM (1.0f)
#define SINE_TEST_TORQUE_NM (2.0f)
#define SINE_TEST_REFERENCE_RPM (12.0f)
#define SINE_TEST_KP_NM_PER_RAD (0.45f)
#define SINE_TEST_KD_NM_S_PER_RAD (0.08f)
#define SINE_TEST_TWO_PI (6.283185307179586f)
#define SINE_TEST_DEG_S_PER_RPM (6.0f)

static bool s_started;
static uint32_t s_start_ms;

void ModeSineTest_Reset(void)
{
    s_started = false;
}

bool ModeSineTest_Ready(const mode_control_input_t *input)
{
    return input->motor_valid &&
           (fabsf(input->position_deg[0]) <= SINE_TEST_START_DEG) &&
           (fabsf(input->position_deg[1]) <= SINE_TEST_START_DEG) &&
           (fabsf(input->velocity_rpm[0]) <= SINE_TEST_START_RPM) &&
           (fabsf(input->velocity_rpm[1]) <= SINE_TEST_START_RPM);
}

bool ModeSineTest_WithinLimits(const mode_control_input_t *input)
{
    return (fabsf(input->position_deg[0]) <= SINE_TEST_LIMIT_DEG) &&
           (fabsf(input->position_deg[1]) <= SINE_TEST_LIMIT_DEG) &&
           (fabsf(input->velocity_rpm[0]) <= SINE_TEST_LIMIT_RPM) &&
           (fabsf(input->velocity_rpm[1]) <= SINE_TEST_LIMIT_RPM);
}

static void sine_reference(uint32_t elapsed_ms, float *position_deg, float *velocity_rpm)
{
    const float phase = SINE_TEST_TWO_PI * (float)(elapsed_ms % SINE_TEST_PERIOD_MS) /
                        (float)SINE_TEST_PERIOD_MS;
    const float phase_rate = SINE_TEST_TWO_PI * (float)SINE_TEST_MS_PER_SECOND /
                             (float)SINE_TEST_PERIOD_MS;
    const float ramp_time = fminf(1.0f, (float)elapsed_ms / (float)SINE_TEST_RAMP_MS);
    const float ramp = ramp_time * ramp_time * (3.0f - 2.0f * ramp_time);
    const float ramp_rate = 6.0f * ramp_time * (1.0f - ramp_time) *
                            (float)SINE_TEST_MS_PER_SECOND / (float)SINE_TEST_RAMP_MS;
    const float wave = sinf(phase);

    *position_deg = SINE_TEST_AMPLITUDE_DEG * ramp * wave;
    const float speed = (SINE_TEST_AMPLITUDE_DEG / SINE_TEST_DEG_S_PER_RPM) *
                        (ramp_rate * wave + ramp * phase_rate * cosf(phase));
    *velocity_rpm = fminf(SINE_TEST_REFERENCE_RPM, fmaxf(-SINE_TEST_REFERENCE_RPM, speed));
}

bool ModeSineTest_Step(const mode_control_input_t *input, float torque_limit_nm,
                      uint32_t now_ms, mode_control_output_t *output)
{
    float position_deg;
    float velocity_rpm;
    const mode_sine_reference_t *reference = &input->sine_reference;
    const float max_scale = fmaxf(fabsf(reference->radians_per_joint_deg[0]),
                                 fabsf(reference->radians_per_joint_deg[1]));

    if (!reference->valid || !isfinite(max_scale) || (max_scale <= 0.0f))
    {
        return false;
    }
    if (!s_started)
    {
        if (!ModeSineTest_Ready(input))
        {
            return false;
        }
        s_start_ms = now_ms;
        s_started = true;
    }
    sine_reference(now_ms - s_start_ms, &position_deg, &velocity_rpm);
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        const float direction = (side == 0U) ? 1.0f : -1.0f;
        const float scale = direction * reference->radians_per_joint_deg[side];

        output->mit_position_rad[side] = reference->center_rad[side] + scale * position_deg;
        output->mit_velocity_rad_s[side] = scale * velocity_rpm * SINE_TEST_DEG_S_PER_RPM;
    }
    /* Bound the gains using the largest error inside the monitored test envelope. */
    const float torque_bound = max_scale *
        (SINE_TEST_KP_NM_PER_RAD * (SINE_TEST_AMPLITUDE_DEG + SINE_TEST_LIMIT_DEG) +
         SINE_TEST_KD_NM_S_PER_RAD * (SINE_TEST_REFERENCE_RPM + SINE_TEST_LIMIT_RPM) *
         SINE_TEST_DEG_S_PER_RPM);
    const float gain_scale = fminf(1.0f, fminf(torque_limit_nm, SINE_TEST_TORQUE_NM) / torque_bound);
    output->mit_kp = SINE_TEST_KP_NM_PER_RAD * gain_scale;
    output->mit_kd = SINE_TEST_KD_NM_S_PER_RAD * gain_scale;
    output->effective_mode = MODE_SINE_TEST;
    output->produced_ms = now_ms;
    output->valid = true;
    return true;
}
