#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "Control/x1_posture.h"

enum
{
    X1_POSTURE_HIDDEN_1 = 40U,
    X1_POSTURE_HIDDEN_2 = 20U,
    X1_POSTURE_CLASSES = 7U,
    X1_LEFT_RPM = 1U,
    X1_RIGHT_RPM = 3U,
    X1_WORLD_ACCEL_X = 4U,
    X1_WORLD_GYRO_X = 7U
};

#define X1_RPM_TO_RAD_S (6.0f * IMU_RAD_PER_DEG)
#define X1_WORLD_ACCEL_GAIN (0.2f)

_Static_assert(CYCLING_POSTURE + 1U == X1_POSTURE_CLASSES,
               "The posture enum must match X1 model output order");

#include "x1_posture_weights.inc"

static void dense_layer(const float *input, uint16_t input_count, const float *weights,
                        const float *bias, uint8_t output_count, float *output)
{
    for (uint8_t neuron = 0U; neuron < output_count; ++neuron)
    {
        float sum = 0.0f;
        for (uint16_t feature = 0U; feature < input_count; ++feature)
        {
            const uint32_t weight = (uint32_t)feature * output_count + neuron;
            sum += input[feature] * weights[weight];
        }
        output[neuron] = sum + bias[neuron];
    }
}

static void relu(float *values, uint8_t length)
{
    for (uint8_t index = 0U; index < length; ++index)
    {
        values[index] = fmaxf(values[index], 0.0f);
    }
}

static uint8_t predict(const float input[X1_POSTURE_INPUTS])
{
    float layer1[X1_POSTURE_HIDDEN_1];
    float layer2[X1_POSTURE_HIDDEN_2];
    float scores[X1_POSTURE_CLASSES];
    uint8_t best = 0U;

    dense_layer(input, X1_POSTURE_INPUTS, s_weights1, s_bias1, X1_POSTURE_HIDDEN_1, layer1);
    relu(layer1, X1_POSTURE_HIDDEN_1);
    dense_layer(layer1, X1_POSTURE_HIDDEN_1, s_weights2, s_bias2, X1_POSTURE_HIDDEN_2, layer2);
    relu(layer2, X1_POSTURE_HIDDEN_2);
    dense_layer(layer2, X1_POSTURE_HIDDEN_2, s_weights3, s_bias3, X1_POSTURE_CLASSES, scores);

    for (uint8_t index = 1U; index < X1_POSTURE_CLASSES; ++index)
    {
        if (scores[index] > scores[best])
        {
            best = index;
        }
    }
    return best;
}

static bool append_features(x1_posture_state_t *state, const imu_attitude_t *attitude,
                             const float joint_rpm[MODE_CONTROL_SIDE_COUNT])
{
    enum { LAST_FEATURES = X1_POSTURE_INPUTS - X1_POSTURE_FEATURES };
    /* X1 leaves the two position slots at zero and uses both signed joint speeds. */
    float features[X1_POSTURE_FEATURES] = {0.0f};

    features[X1_LEFT_RPM] = joint_rpm[0] * X1_RPM_TO_RAD_S;
    features[X1_RIGHT_RPM] = joint_rpm[1] * X1_RPM_TO_RAD_S;
    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; ++axis)
    {
        features[X1_WORLD_ACCEL_X + axis] = X1_WORLD_ACCEL_GAIN * attitude->world_accel_mps2[axis];
        features[X1_WORLD_GYRO_X + axis] = attitude->world_gyro_rad_s[axis];
    }
    for (uint8_t index = 0U; index < X1_POSTURE_FEATURES; ++index)
    {
        if (!isfinite(features[index]))
        {
            return false;
        }
    }
    (void)memmove(state->history, &state->history[X1_POSTURE_FEATURES],
                  LAST_FEATURES * sizeof(state->history[0]));
    (void)memcpy(&state->history[LAST_FEATURES], features, sizeof(features));
    return true;
}

static control_posture_t majority_posture(const x1_posture_state_t *state)
{
    uint8_t count[X1_POSTURE_CLASSES] = {0U};
    uint8_t best = 0U;

    for (uint8_t index = 0U; index < X1_POSTURE_HISTORY; ++index)
    {
        ++count[state->votes[index]];
    }
    for (uint8_t index = 1U; index < X1_POSTURE_CLASSES; ++index)
    {
        if (count[index] > count[best])
        {
            best = index;
        }
    }
    return (control_posture_t)best;
}

static control_mode_t update_ai(x1_posture_state_t *state, control_posture_t posture)
{
    if ((posture != WALK_POSTURE) && (posture != UPSTAIRS_POSTURE) &&
        (posture != SLOW_UPSTAIRS_POSTURE) && (posture != CYCLING_POSTURE))
    {
        state->strong_count = 0U;
        return MODE_SOFT;
    }
    if (state->strong_count < X1_POSTURE_STRONG_SAMPLES)
    {
        ++state->strong_count;
    }
    return (state->strong_count == X1_POSTURE_STRONG_SAMPLES) ? MODE_STRONG : MODE_SOFT;
}

void X1Posture_Reset(x1_posture_state_t *state)
{
    (void)memset(state, 0, sizeof(*state));
}

bool X1Posture_Step(x1_posture_state_t *state, const imu_attitude_t *attitude,
                    const float joint_rpm[MODE_CONTROL_SIDE_COUNT], x1_posture_result_t *result)
{
    if (!append_features(state, attitude, joint_rpm))
    {
        X1Posture_Reset(state);
        return false;
    }
    if (state->feature_count < X1_POSTURE_HISTORY)
    {
        ++state->feature_count;
        if (state->feature_count < X1_POSTURE_HISTORY)
        {
            return false;
        }
    }
    (void)memmove(state->votes, &state->votes[1], sizeof(state->votes) - sizeof(state->votes[0]));
    state->votes[X1_POSTURE_HISTORY - 1U] = predict(state->history);
    if (state->vote_count < X1_POSTURE_HISTORY)
    {
        ++state->vote_count;
        if (state->vote_count < X1_POSTURE_HISTORY)
        {
            return false;
        }
    }
    result->posture = majority_posture(state);
    result->ai_mode = update_ai(state, result->posture);
    return true;
}
