#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#include "Control/mode_velocity_test.h"
#include "local_mode_config.h"

#define VELOCITY_TEST_RPM_TO_RAD_S 0.10471975511965977F
#define VELOCITY_TEST_START_RAD_S 0.18F
#define VELOCITY_TEST_RELEASE_RAD_S 0.07F
#define VELOCITY_TEST_RETURN_RAD_S 0.22F
#define VELOCITY_TEST_SPEED_TAPER_RAD_S 1.8F
#define VELOCITY_TEST_SPEED_CUTOFF_RAD_S 3.0F
#define VELOCITY_TEST_VALID_SPEED_MAX_RPM 60.0F
#define VELOCITY_TEST_STARTUP_STILL_MS 100U
#define VELOCITY_TEST_LIFT_CONFIRM_MS 40U
#define VELOCITY_TEST_LIFT_MIN_TRAVEL_RAD 0.015F
#define VELOCITY_TEST_RETURN_CONFIRM_MS 60U
#define VELOCITY_TEST_RETURN_MIN_TRAVEL_RAD 0.035F
#define VELOCITY_TEST_REARM_DELAY_MS 150U
#define VELOCITY_TEST_MAX_SAMPLE_GAP_MS (2U * MODE_CONTROL_PERIOD_MS)
#define VELOCITY_TEST_RAMP_UP_MS 100U
#define VELOCITY_TEST_RAMP_DOWN_AT_MS 150U
#define VELOCITY_TEST_MAX_ASSIST_MS 250U
#define VELOCITY_TEST_MS_TO_S 0.001F

typedef enum
{
    VELOCITY_TEST_WAIT_STILL = 0,
    VELOCITY_TEST_WAIT_LIFT,
    VELOCITY_TEST_ASSIST,
    VELOCITY_TEST_WAIT_RETURN
} velocity_test_phase_t;

typedef struct
{
    uint32_t last_sample_ms;
    uint32_t phase_started_ms;
    uint32_t motion_started_ms;
    float motion_travel_rad;
    float previous_speed_rad_s;
    float lift_speed_rad_s;
    velocity_test_phase_t phase;
    bool sample_seen;
    bool motion_started;
    bool return_confirmed;
} velocity_test_side_t;

static velocity_test_side_t s_side[MODE_CONTROL_SIDE_COUNT];

void ModeVelocityTest_Reset(void)
{
    (void)memset(s_side, 0, sizeof(s_side));
}

float ModeVelocityTest_TorqueLimit(const mode_control_config_t *config)
{
    const float limit = (config->gear == MODE_VELOCITY_TEST_PEAK_GEAR) ?
                        S2_ASSIST_MAX_TORQUE_NM : (float)config->gear;
    return fminf(config->maximum_torque_nm, limit);
}

bool ModeVelocityTest_WithinLimits(const mode_control_input_t *input)
{
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        if (!(fabsf(input->velocity_rpm[side]) <= VELOCITY_TEST_VALID_SPEED_MAX_RPM))
        {
            return false;
        }
    }
    return true;
}

static float smoothstep(float progress)
{
    const float bounded = fminf(fmaxf(progress, 0.0F), 1.0F);
    return bounded * bounded * (3.0F - 2.0F * bounded);
}

float ModeVelocityTest_AssistTorque(float feedback_rpm, float requested_nm, float torque_limit_nm)
{
    const float lift_speed = -feedback_rpm * VELOCITY_TEST_RPM_TO_RAD_S;
    if (!(lift_speed > VELOCITY_TEST_RELEASE_RAD_S && lift_speed < VELOCITY_TEST_SPEED_CUTOFF_RAD_S) ||
        !isfinite(requested_nm) || !(requested_nm < 0.0F) || !(torque_limit_nm > 0.0F))
    {
        return 0.0F;
    }
    const float low_speed = (lift_speed - VELOCITY_TEST_RELEASE_RAD_S) /
                            (VELOCITY_TEST_START_RAD_S - VELOCITY_TEST_RELEASE_RAD_S);
    const float high_speed = (VELOCITY_TEST_SPEED_CUTOFF_RAD_S - lift_speed) /
                             (VELOCITY_TEST_SPEED_CUTOFF_RAD_S - VELOCITY_TEST_SPEED_TAPER_RAD_S);
    return fmaxf(requested_nm, -torque_limit_nm) * smoothstep(fminf(low_speed, high_speed));
}

static void wait_for_return(velocity_test_side_t *state, uint32_t now_ms)
{
    state->phase = VELOCITY_TEST_WAIT_RETURN;
    state->phase_started_ms = now_ms;
    state->motion_started = false;
    state->return_confirmed = false;
}

static void observe_motion(velocity_test_side_t *state, uint32_t sample_ms, uint32_t interval_ms,
                           float speed, float threshold)
{
    if (speed < threshold)
    {
        state->motion_started = false;
        return;
    }
    if (!state->motion_started || (interval_ms > VELOCITY_TEST_MAX_SAMPLE_GAP_MS))
    {
        state->motion_started = true;
        state->motion_started_ms = sample_ms;
        state->motion_travel_rad = 0.0F;
    }
    else
    {
        state->motion_travel_rad += 0.5F * (state->previous_speed_rad_s + speed) *
                                    (float)interval_ms * VELOCITY_TEST_MS_TO_S;
    }
    state->previous_speed_rad_s = speed;
}

static void confirm_startup_still(velocity_test_side_t *state, uint32_t sample_ms,
                                  uint32_t interval_ms, float speed)
{
    if (fabsf(speed) > VELOCITY_TEST_RELEASE_RAD_S)
    {
        state->motion_started = false;
        return;
    }
    if (!state->motion_started || (interval_ms > VELOCITY_TEST_MAX_SAMPLE_GAP_MS))
    {
        state->motion_started = true;
        state->motion_started_ms = sample_ms;
        return;
    }
    if ((sample_ms - state->motion_started_ms) >= VELOCITY_TEST_STARTUP_STILL_MS)
    {
        state->phase = VELOCITY_TEST_WAIT_LIFT;
        state->motion_started = false;
    }
}

static void run_assist(velocity_test_side_t *state, uint8_t side, float lift_speed,
                       uint32_t now_ms, mode_control_output_t *output)
{
    const uint32_t elapsed = now_ms - state->phase_started_ms;
    if ((elapsed >= VELOCITY_TEST_MAX_ASSIST_MS) || (lift_speed <= VELOCITY_TEST_RELEASE_RAD_S) ||
        (lift_speed >= VELOCITY_TEST_SPEED_CUTOFF_RAD_S))
    {
        wait_for_return(state, now_ms);
        return;
    }

    const float rise = (float)elapsed / (float)VELOCITY_TEST_RAMP_UP_MS;
    const float fall = (float)(VELOCITY_TEST_MAX_ASSIST_MS - elapsed) /
                       (float)(VELOCITY_TEST_MAX_ASSIST_MS - VELOCITY_TEST_RAMP_DOWN_AT_MS);
    const float envelope = smoothstep(fminf(rise, fall));
    output->filtered_velocity_rpm[side] = -state->lift_speed_rad_s / VELOCITY_TEST_RPM_TO_RAD_S;
    output->torque_nm[side] = (envelope > 0.0F) ? -output->torque_limit_nm * envelope : 0.0F;
}

static void step_side(uint8_t side, uint32_t sample_ms, float speed,
                      uint32_t now_ms, mode_control_output_t *output)
{
    velocity_test_side_t *const state = &s_side[side];
    if ((uint32_t)(now_ms - sample_ms) > MODE_VELOCITY_TEST_MAX_FEEDBACK_AGE_MS)
    {
        if (state->phase == VELOCITY_TEST_ASSIST)
        {
            wait_for_return(state, now_ms);
        }
        state->motion_started = false;
        return;
    }

    const bool fresh_sample = !state->sample_seen || (sample_ms != state->last_sample_ms);
    const uint32_t interval_ms = sample_ms - state->last_sample_ms;
    state->sample_seen = true;
    state->last_sample_ms = sample_ms;

    if (state->phase == VELOCITY_TEST_ASSIST)
    {
        run_assist(state, side, speed, now_ms, output);
        return;
    }
    if (!fresh_sample)
    {
        return;
    }

    if (state->phase == VELOCITY_TEST_WAIT_STILL)
    {
        confirm_startup_still(state, sample_ms, interval_ms, speed);
        return;
    }

    if (state->phase == VELOCITY_TEST_WAIT_RETURN)
    {
        if (!state->return_confirmed)
        {
            observe_motion(state, sample_ms, interval_ms, -speed, VELOCITY_TEST_RETURN_RAD_S);
            state->return_confirmed = state->motion_started &&
                ((uint32_t)(sample_ms - state->motion_started_ms) >= VELOCITY_TEST_RETURN_CONFIRM_MS) &&
                (state->motion_travel_rad >= VELOCITY_TEST_RETURN_MIN_TRAVEL_RAD);
        }
        if (state->return_confirmed && ((uint32_t)(now_ms - state->phase_started_ms) >= VELOCITY_TEST_REARM_DELAY_MS))
        {
            state->phase = VELOCITY_TEST_WAIT_LIFT;
            state->motion_started = false;
        }
        return;
    }

    observe_motion(state, sample_ms, interval_ms, speed, VELOCITY_TEST_START_RAD_S);
    const uint32_t lift_ms = sample_ms - state->motion_started_ms;
    if (state->motion_started && (lift_ms >= VELOCITY_TEST_LIFT_CONFIRM_MS) &&
        (state->motion_travel_rad >= VELOCITY_TEST_LIFT_MIN_TRAVEL_RAD))
    {
        state->lift_speed_rad_s = state->motion_travel_rad / ((float)lift_ms * VELOCITY_TEST_MS_TO_S);
        state->phase = VELOCITY_TEST_ASSIST;
        state->phase_started_ms = now_ms;
        state->motion_started = false;
    }
}

bool ModeVelocityTest_Step(const mode_control_config_t *config, const mode_control_input_t *input,
                           uint32_t now_ms, mode_control_output_t *output)
{
    output->effective_mode = MODE_VELOCITY_TEST;
    output->produced_ms = now_ms;
    output->torque_limit_nm = ModeVelocityTest_TorqueLimit(config);
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        const float speed = -input->velocity_rpm[side] * VELOCITY_TEST_RPM_TO_RAD_S;
        step_side(side, input->received_ms[side], speed, now_ms, output);
    }
    output->valid = true;
    return true;
}
