#include "gait_phase_model.h"
#include "mode_control.h"
#include "local_mode_config.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "gait_phase_weights.inc"

enum { FEATURE_COUNT = 42U, FIRST_WIDTH = 48U, SECOND_WIDTH = 24U, OUTPUT_COUNT = 9U };
static const uint8_t s_lags[] = {0U, 3U, 6U, 9U, 12U, 18U, 24U};
static const float s_tau = 6.28318530718F;
static const float s_gravity = 9.80665F;
static const float s_milli = 0.001F;
static const float s_mdps_to_rads = 0.00001745329252F;

typedef struct
{
    float position[2];
    float speed[2];
    float accel;
    float gyro;
} gait_frame_t;

static gait_frame_t s_history[GAIT_PHASE_WINDOW];
static uint8_t s_next;
static uint8_t s_count;
static uint32_t s_time_ms;

void GaitPhase_Reset(void)
{
    s_next = 0U;
    s_count = 0U;
    s_time_ms = 0U;
}

static float norm(const int32_t axes[GAIT_PHASE_AXES])
{
    float sum = 0.0F;
    for (uint8_t i = 0U; i < GAIT_PHASE_AXES; ++i)
    {
        const float axis = (float)axes[i];
        sum += axis * axis;
    }
    return sqrtf(sum);
}

static void dense(const float *input, uint8_t inputs, float *output, uint8_t outputs,
                  const float *weights, const float *bias, bool relu)
{
    for (uint8_t j = 0U; j < outputs; ++j)
    {
        float value = bias[j];
        for (uint8_t i = 0U; i < inputs; ++i)
        {
            value += input[i] * weights[(uint16_t)i * outputs + j];
        }
        output[j] = relu ? fmaxf(value, 0.0F) : value;
    }
}

static void predict(const gait_frame_t *latest, gait_phase_result_t *result)
{
    float input[FEATURE_COUNT];
    float first[FIRST_WIDTH];
    float second[SECOND_WIDTH];
    float raw[OUTPUT_COUNT];
    for (uint8_t tap = 0U; tap < sizeof(s_lags); ++tap)
    {
        const uint8_t index = (uint8_t)((s_next + GAIT_PHASE_WINDOW - 1U - s_lags[tap]) % GAIT_PHASE_WINDOW);
        const gait_frame_t *past = &s_history[index];
        const uint8_t offset = (uint8_t)(tap * 6U);
        input[offset] = latest->position[0] - past->position[0];
        input[offset + 1U] = latest->position[1] - past->position[1];
        input[offset + 2U] = past->speed[0];
        input[offset + 3U] = past->speed[1];
        input[offset + 4U] = past->accel;
        input[offset + 5U] = past->gyro;
    }
    for (uint8_t i = 0U; i < FEATURE_COUNT; ++i)
    {
        input[i] = (input[i] - s_mean[i]) / s_std[i];
    }
    dense(input, FEATURE_COUNT, first, FIRST_WIDTH, s_p0, s_p1, true);
    dense(first, FIRST_WIDTH, second, SECOND_WIDTH, s_p2, s_p3, true);
    dense(second, SECOND_WIDTH, raw, OUTPUT_COUNT, s_p4, s_p5, false);
    const float logit = fmaxf(-30.0F, fminf(30.0F, raw[OUTPUT_COUNT - 1U]));
    result->walking = 1.0F / (1.0F + expf(-logit));
    for (uint8_t i = 0U; i < GAIT_PHASE_COUNT; ++i)
    {
        const float angle = atan2f(raw[i + GAIT_PHASE_COUNT], raw[i]) / s_tau;
        const float phase = angle < 0.0F ? angle + 1.0F : angle;
        result->phase[i] = phase < 1.0F ? phase : 0.0F;
    }
    result->state = GAIT_PHASE_READY;
}

void GaitPhase_Step(const gait_phase_input_t *input, gait_phase_result_t *result)
{
    *result = (gait_phase_result_t){.time_ms = input->time_ms, .state = GAIT_PHASE_WARMUP};
    if ((s_count != 0U) && ((uint32_t)(input->time_ms - s_time_ms) != MODE_CONTROL_PERIOD_MS))
    {
        GaitPhase_Reset();
    }
    s_time_ms = input->time_ms;
    gait_frame_t *frame = &s_history[s_next];
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        frame->position[i] = input->joint_rad[i];
        frame->speed[i] = input->joint_rad_s[i];
    }
    frame->accel = (norm(input->accel_mg) * s_milli - 1.0F) * s_gravity;
    frame->gyro = norm(input->gyro_mdps) * s_mdps_to_rads;
    s_next = (uint8_t)((s_next + 1U) % GAIT_PHASE_WINDOW);
    if (s_count < GAIT_PHASE_WINDOW)
    {
        ++s_count;
    }
    result->history_count = s_count;
    if (s_count == GAIT_PHASE_WINDOW)
    {
        predict(frame, result);
    }
}

enum
{
    ASSIST_CONFIRM_SAMPLES = 8U,
    ASSIST_DEFAULT_WINDOW_MS = 360U,
    ASSIST_MIN_WINDOW_MS = 300U,
    ASSIST_MAX_WINDOW_MS = 440U,
    ASSIST_RISE_MS = 100U,
    ASSIST_FALL_MS = 120U,
    ASSIST_CONTACT_CHECK_MS = 90U,
    ASSIST_CONTACT_SAMPLES = 2U,
    ASSIST_LATE_SAMPLES = 3U,
    ASSIST_REFRACTORY_MS = 500U,
    ASSIST_MIN_STRIDE_MS = 600U,
    ASSIST_MAX_STRIDE_MS = 1800U,
    ASSIST_NO_SIDE = MODE_CONTROL_SIDE_COUNT
};
static const float s_walk_enter = 0.80F;
static const float s_walk_exit = 0.55F;
static const float s_toe_before = 0.78F;
static const float s_toe_after = 0.12F;
static const float s_heel_min = 0.45F;
static const float s_heel_start_limit = 0.85F;
static const float s_heel_release = 0.82F;
static const float s_heel_contact_high = 0.96F;
static const float s_heel_contact_low = 0.10F;
static const float s_max_phase_increment = 0.15F;
static const float s_start_rpm = 1.8F;
static const float s_full_speed_rpm = 9.0F;
static const float s_support_full_speed_rpm = 4.0F;
static const float s_support_phase_start = 0.03F;
static const float s_support_phase_end = 0.49F;
static const float s_overspeed_taper_rpm = 6.0F;
static const float s_speed_delta_gain = 0.35F;
static const float s_speed_lookahead_cycles = 7.0F;
static const float s_phase_taper_step = 0.025F;
static const float s_swing_taper_start = 0.76F;
static const float s_swing_taper_end = 0.89F;
static const float s_support_taper_start = 0.30F;
static const float s_support_taper_end = 0.45F;
static const float s_max_rise_nm = 0.8F;
static const float s_max_predicted_fall_nm = 0.9F;
typedef struct
{
    float previous;
    float delta;
} assist_speed_t;
static uint8_t s_walk_samples;
static uint8_t s_active_side = ASSIST_NO_SIDE;
static uint8_t s_contact_samples;
static uint8_t s_late_samples;
static uint32_t s_pulse_start;
static uint32_t s_pulse_window_ms;
static uint32_t s_release_start_ms;
static float s_last_magnitude;
static float s_release_magnitude;
static assist_speed_t s_swing_speed;
static assist_speed_t s_support_speed;
static float s_swing_phase;
static float s_support_phase;
static bool s_releasing;
static uint32_t s_last_toe_ms[MODE_CONTROL_SIDE_COUNT];
static bool s_has_toe[MODE_CONTROL_SIDE_COUNT];
static float s_previous_toe[MODE_CONTROL_SIDE_COUNT];
static bool s_has_phase;

static void clear_pulse(void)
{
    s_active_side = ASSIST_NO_SIDE;
    s_contact_samples = 0U;
    s_late_samples = 0U;
    s_last_magnitude = 0.0F;
    s_releasing = false;
}

void GaitAssist_Reset(void)
{
    s_walk_samples = 0U;
    s_has_phase = false;
    clear_pulse();
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        s_has_toe[side] = false;
    }
}

static bool forward_speed(const mode_control_input_t *input, uint8_t side)
{
    return (input->velocity_rpm[side] < -S2_GAIT_ASSIST_MIN_RPM) &&
           (input->velocity_rpm[side] >= -S2_GAIT_ASSIST_MAX_RPM);
}

bool GaitAssist_AllowsPair(const gait_phase_result_t *phase, const mode_control_input_t *input,
                           uint8_t flexion_side, uint32_t now)
{
    const uint8_t support_side = (uint8_t)(1U - flexion_side);
    const float heel = phase->phase[support_side];
    const float extension = input->velocity_rpm[support_side];
    return (phase->state == GAIT_PHASE_READY) &&
           ((uint32_t)(now - phase->time_ms) < MODE_CONTROL_MAX_AGE_MS) &&
           (phase->walking >= s_walk_exit) && forward_speed(input, flexion_side) &&
           (heel >= s_support_phase_start) && (heel < s_support_phase_end) &&
           (extension > S2_GAIT_ASSIST_MIN_RPM) && (extension <= S2_GAIT_ASSIST_MAX_RPM);
}

static bool toe_event(const gait_phase_result_t *phase, const mode_control_input_t *input, uint8_t side, uint32_t now)
{
    const float toe = phase->phase[side + MODE_CONTROL_SIDE_COUNT];
    const float heel = phase->phase[side];
    return s_has_phase && (!s_has_toe[side] || ((uint32_t)(now - s_last_toe_ms[side]) >= ASSIST_REFRACTORY_MS)) &&
           (s_previous_toe[side] >= s_toe_before) && (toe >= 0.0F) &&
           (toe <= s_toe_after) && (heel >= s_heel_min) && (heel < s_heel_start_limit) &&
           ((1.0F + toe - s_previous_toe[side]) <= s_max_phase_increment) &&
           (input->velocity_rpm[side] <= -s_start_rpm) && GaitAssist_AllowsPair(phase, input, side, now);
}

static void start_pulse(uint8_t side, const gait_phase_result_t *phase, const mode_control_input_t *input,
                        uint32_t now)
{
    const uint32_t stride = now - s_last_toe_ms[side];
    s_pulse_window_ms = ASSIST_DEFAULT_WINDOW_MS;
    if (s_has_toe[side] && (stride >= ASSIST_MIN_STRIDE_MS) && (stride <= ASSIST_MAX_STRIDE_MS))
    {
        const uint32_t swing = stride / 3U;
        s_pulse_window_ms = (swing < ASSIST_MIN_WINDOW_MS) ? ASSIST_MIN_WINDOW_MS : swing;
        if (s_pulse_window_ms > ASSIST_MAX_WINDOW_MS)
        {
            s_pulse_window_ms = ASSIST_MAX_WINDOW_MS;
        }
    }
    s_active_side = side;
    s_pulse_start = now;
    const uint8_t support_side = (uint8_t)(1U - side);
    s_swing_speed = (assist_speed_t){.previous = -input->velocity_rpm[side]};
    s_support_speed = (assist_speed_t){.previous = input->velocity_rpm[support_side]};
    s_swing_phase = phase->phase[side];
    s_support_phase = phase->phase[support_side];
    s_last_toe_ms[side] = now;
    s_has_toe[side] = true;
}

static void update_release(const gait_phase_result_t *phase, const mode_control_input_t *input, uint32_t now)
{
    const uint32_t elapsed = now - s_pulse_start;
    if ((elapsed >= s_pulse_window_ms) || !GaitAssist_AllowsPair(phase, input, s_active_side, now))
    {
        clear_pulse();
        return;
    }
    if (elapsed >= ASSIST_CONTACT_CHECK_MS)
    {
        const float heel = phase->phase[s_active_side];
        const bool contact = (heel >= s_heel_contact_high) || (heel <= s_heel_contact_low);
        const bool late = heel >= s_heel_release;
        s_contact_samples = contact ? (uint8_t)(s_contact_samples + 1U) : 0U;
        s_late_samples = late ? (uint8_t)(s_late_samples + 1U) : 0U;
        if (s_contact_samples >= ASSIST_CONTACT_SAMPLES)
        {
            clear_pulse();
            return;
        }
    }
    if (!s_releasing && (s_late_samples >= ASSIST_LATE_SAMPLES))
    {
        s_releasing = true;
        s_release_start_ms = now;
        s_release_magnitude = s_last_magnitude;
    }
    if (s_releasing && ((uint32_t)(now - s_release_start_ms) >= ASSIST_FALL_MS))
    {
        clear_pulse();
    }
}

static void update_pulse(const gait_phase_result_t *phase, const mode_control_input_t *input, uint32_t now)
{
    if (s_active_side != ASSIST_NO_SIDE)
    {
        update_release(phase, input, now);
        return;
    }
    const bool left = toe_event(phase, input, 0U, now);
    const bool right = toe_event(phase, input, 1U, now);
    if (left != right)
    {
        start_pulse(left ? 0U : 1U, phase, input, now);
    }
}

static float smooth_unit(float fraction)
{
    const float unit = fmaxf(0.0F, fminf(1.0F, fraction));
    return unit * unit * (3.0F - 2.0F * unit);
}

static float assist_speed_gain(float speed, float full_speed)
{
    return smooth_unit((speed - S2_GAIT_ASSIST_MIN_RPM) / (full_speed - S2_GAIT_ASSIST_MIN_RPM));
}

static float approach_speed(assist_speed_t *estimate, float speed, float full_speed)
{
    estimate->delta += s_speed_delta_gain * (speed - estimate->previous - estimate->delta);
    estimate->previous = speed;
    const float predicted = speed + fminf(0.0F, estimate->delta) * s_speed_lookahead_cycles;
    return assist_speed_gain(predicted, full_speed);
}

static float measured_speed_limit(float speed, float full_speed)
{
    const float overspeed = smooth_unit((S2_GAIT_ASSIST_MAX_RPM - speed) / s_overspeed_taper_rpm);
    return fminf(assist_speed_gain(speed, full_speed), overspeed);
}

static float phase_taper(float *tracked, float phase, float start, float end)
{
    /* Bound the influence of a single phase jump and keep the release monotonic. */
    if (isfinite(phase) && (phase >= *tracked) && (phase <= 1.0F))
    {
        *tracked = fminf(phase, *tracked + s_phase_taper_step);
    }
    return smooth_unit((end - *tracked) / (end - start));
}

static float assisted_magnitude(const gait_phase_result_t *phase, const mode_control_input_t *input, uint32_t now)
{
    const uint32_t elapsed = now - s_pulse_start;
    const float rise = smooth_unit((float)elapsed / (float)ASSIST_RISE_MS);
    const float fall = smooth_unit((float)(s_pulse_window_ms - elapsed) / (float)ASSIST_FALL_MS);
    const uint8_t support_side = (uint8_t)(1U - s_active_side);
    const float swing_speed = -input->velocity_rpm[s_active_side];
    const float support_speed = input->velocity_rpm[support_side];
    const float swing_approach = approach_speed(&s_swing_speed, swing_speed, s_full_speed_rpm);
    const float support_approach = approach_speed(&s_support_speed, support_speed, s_support_full_speed_rpm);
    const float swing_tail = phase_taper(&s_swing_phase, phase->phase[s_active_side],
                                         s_swing_taper_start, s_swing_taper_end);
    const float support_tail = phase_taper(&s_support_phase, phase->phase[support_side],
                                           s_support_taper_start, s_support_taper_end);
    const float phase_limit = fminf(swing_tail, support_tail);
    const float measured_limit = fminf(measured_speed_limit(swing_speed, s_full_speed_rpm),
                                       measured_speed_limit(support_speed, s_support_full_speed_rpm));
    const float envelope = S2_GAIT_ASSIST_PEAK_NM * rise * fall;
    const float requested = envelope * fminf(swing_approach, support_approach);
    float magnitude = fminf(envelope * fminf(phase_limit, measured_limit),
                            fmaxf(requested, s_last_magnitude - s_max_predicted_fall_nm));
    if (s_releasing)
    {
        const float early_fall = 1.0F - smooth_unit((float)(now - s_release_start_ms) / (float)ASSIST_FALL_MS);
        magnitude = fminf(magnitude, s_release_magnitude * early_fall);
    }
    return fminf(magnitude, s_last_magnitude + s_max_rise_nm);
}

void GaitAssist_Step(const gait_phase_result_t *phase, const mode_control_input_t *input,
                     uint32_t now, mode_control_output_t *output)
{
    *output = (mode_control_output_t){
        .torque_limit_nm = S2_GAIT_ASSIST_PEAK_NM, .effective_mode = MODE_GAIT_ASSIST,
        .produced_ms = now, .valid = true
    };
    if ((phase == NULL) || (phase->state != GAIT_PHASE_READY) ||
        ((uint32_t)(now - phase->time_ms) > MODE_CONTROL_PERIOD_MS) ||
        !isfinite(phase->walking) || (phase->walking < s_walk_exit))
    {
        s_walk_samples = 0U;
        s_has_phase = false;
        clear_pulse();
        return;
    }
    if (s_walk_samples < ASSIST_CONFIRM_SAMPLES)
    {
        s_walk_samples = phase->walking >= s_walk_enter ? (uint8_t)(s_walk_samples + 1U) : 0U;
    }
    if (s_walk_samples == ASSIST_CONFIRM_SAMPLES)
    {
        update_pulse(phase, input, now);
    }
    for (uint8_t side = 0U; side < MODE_CONTROL_SIDE_COUNT; ++side)
    {
        s_previous_toe[side] = phase->phase[side + MODE_CONTROL_SIDE_COUNT];
    }
    s_has_phase = true;
    if (s_active_side != ASSIST_NO_SIDE)
    {
        s_last_magnitude = assisted_magnitude(phase, input, now);
        output->gait_envelope = s_last_magnitude / S2_GAIT_ASSIST_PEAK_NM;
        output->torque_nm[s_active_side] = -s_last_magnitude;
        output->torque_nm[1U - s_active_side] = s_last_magnitude;
    }
}
