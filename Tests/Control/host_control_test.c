#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "mode_control.h"
#include "gait_phase_model.h"
#include "local_mode_config.h"
#include "mode_actuator.h"
#include "mode_register_port.h"
#include "wear_detection.h"
#include "Control/mode_legacy_internal.h"
#include "Control/mode_velocity_test.h"

#define CHECK(value) check((value), #value, __LINE__)
static uint32_t s_checks;
static void check(bool condition, const char *expression, uint32_t line)
{
    s_checks++;
    if (!condition)
    {
        printf("FAIL %u: %s\n", line, expression);
        exit(EXIT_FAILURE);
    }
}

static float get_float(const uint8_t *bytes)
{
    float value;
    memcpy(&value, bytes, sizeof(value));
    return value;
}

static mode_control_config_t config_for(control_mode_t mode)
{
    mode_control_config_t config = {mode, 5U, 18.0F, 1.2F, 1.0F, 1.0F, false};
    return config;
}

static void refresh(mode_control_input_t *input, uint32_t now)
{
    input->received_ms[0] = now;
    input->received_ms[1] = now;
    input->torque_received_ms[0] = now;
    input->torque_received_ms[1] = now;
    input->imu_ms = now;
    input->motor_valid = true;
    input->torque_valid = true;
    input->imu_valid = true;
    input->posture = WALK_POSTURE;
    input->ai_mode = MODE_SOFT;
}

static void check_normal_mit(const bsp_canfd_frame_t *frame)
{
    uint8_t field;
    CHECK(frame->data[0] == CANFD_CMD_MIT);
    CHECK(frame->data_len == 24U);
    for (field = 8U; field < 24U; field += 4U)
    {
        CHECK(get_float(&frame->data[field]) == 0.0F);
    }
    for (field = 8U; field < 24U; field++)
    {
        CHECK(frame->data[field] == 0U);
    }
}

static void test_output_contract(void)
{
    mode_control_output_t mode = {0};
    wear_output_t wear = {0};
    bsp_canfd_frame_t frames[2];
    uint32_t cycle;
    ModeActuator_Reset();
    mode.valid = true;
    mode.effective_mode = MODE_STRONG;
    mode.torque_nm[0] = 3.0F;
    mode.torque_nm[1] = -3.0F;
    mode.torque_limit_nm = 2.0F;
    mode.slew_nm_per_cycle = 0.05F;
    for (cycle = 0U; cycle < 60U; cycle++)
    {
        mode.produced_ms = cycle * 10U;
        CHECK(ModeActuator_Build(&mode, &wear, mode.produced_ms, frames));
        check_normal_mit(&frames[0]);
        check_normal_mit(&frames[1]);
        CHECK(fabsf(get_float(&frames[0].data[4])) <= 2.0F);
    }
    CHECK(get_float(&frames[0].data[4]) == -2.0F);
    CHECK(get_float(&frames[1].data[4]) == -2.0F);
    mode.torque_limit_nm = 0.5F;
    CHECK(ModeActuator_Build(&mode, &wear, mode.produced_ms, frames));
    CHECK(fabsf(get_float(&frames[0].data[4])) <= 0.5F);
    wear.override_mode = true;
    wear.state = WEAR_PROBING;
    wear.torque_nm[0] = -0.5F;
    wear.torque_nm[1] = -0.5F;
    wear.velocity_rad_s[0] = 0.3F;
    wear.velocity_rad_s[1] = 0.5F;
    wear.kd[0] = 4.0F;
    wear.kd[1] = 4.0F;
    CHECK(ModeActuator_Build(&mode, &wear, mode.produced_ms, frames));
    CHECK(get_float(&frames[0].data[8]) == 0.0F);
    CHECK(get_float(&frames[0].data[12]) == -0.3F);
    CHECK(get_float(&frames[1].data[12]) == 0.5F);
    CHECK(get_float(&frames[0].data[16]) == 0.0F);
    CHECK(get_float(&frames[0].data[20]) == 4.0F);
    wear.override_mode = false;
    CHECK(ModeActuator_Build(&mode, &wear, mode.produced_ms, frames));
    check_normal_mit(&frames[0]);
    wear.inhibit = true;
    CHECK(!ModeActuator_Build(&mode, &wear, mode.produced_ms, frames));
    wear.inhibit = false;
    CHECK(!ModeActuator_Build(&mode, &wear, mode.produced_ms + 31U, frames));
    mode.produced_ms = UINT32_MAX - 5U;
    CHECK(ModeActuator_Build(&mode, &wear, 4U, frames));
    mode.torque_nm[0] = NAN;
    CHECK(!ModeActuator_Build(&mode, &wear, 4U, frames));
}

static void test_modes(void)
{
    static const control_mode_t modes[] = {MODE_STRONG,   MODE_SOFT,      MODE_EXERCISE, MODE_ADJUST,
                                           MODE_LEFTWEAK, MODE_RIGHTWEAK, MODE_AI,       MODE_SMALL,
                                           MODE_DEMO,     MODE_EMPTY};
    mode_control_input_t input = {0};
    mode_control_output_t output;
    wear_output_t wear = {0};
    bsp_canfd_frame_t frames[2];
    uint8_t index;
    uint32_t cycle;
    for (index = 0U; index < (sizeof(modes) / sizeof(modes[0])); index++)
    {
        mode_control_config_t config = config_for(modes[index]);
        float maximum = 0.0F;
        ModeControl_Reset();
        ModeActuator_Reset();
        for (cycle = 0U; cycle < 800U; cycle++)
        {
            float phase = (float)cycle * 0.062831853F;
            uint32_t now = cycle * 10U;
            refresh(&input, now);
            input.position_deg[0] = -30.0F + 25.0F * sinf(phase);
            input.position_deg[1] = -30.0F - 25.0F * sinf(phase);
            input.velocity_rpm[0] = -20.0F * cosf(phase);
            input.velocity_rpm[1] = 20.0F * cosf(phase);
            CHECK(ModeControl_Step(&config, &input, now, &output));
            CHECK(ModeActuator_Build(&output, &wear, now, frames));
            check_normal_mit(&frames[0]);
            CHECK(isfinite(output.torque_nm[0]) && isfinite(output.torque_nm[1]));
            maximum = fmaxf(maximum, fabsf(output.torque_nm[0]) + fabsf(output.torque_nm[1]));
        }
        if ((modes[index] == MODE_EXERCISE) || (modes[index] == MODE_EMPTY))
        {
            CHECK(maximum == 0.0F);
        }
        else
        {
            CHECK(maximum > 0.0F);
        }
        refresh(&input, 9000U);
        CHECK(!ModeControl_Step(&config, &input, 9031U, &output));
        CHECK(!output.valid);
    }
    {
        mode_control_config_t config = config_for(MODE_AI);
        refresh(&input, 10U);
        input.ai_mode = MODE_DEMO;
        CHECK(!ModeControl_Step(&config, &input, 10U, &output));
        config.gear = 0U;
        CHECK(!ModeControl_ConfigValid(&config));
        config = config_for(MODE_STRONG);
        config.maximum_torque_nm = NAN;
        CHECK(!ModeControl_ConfigValid(&config));
    }
}

static void step_velocity(const mode_control_config_t *config, mode_control_input_t *input,
                          mode_control_output_t *output, uint32_t now, float left_rpm, float right_rpm)
{
    refresh(input, now);
    input->imu_valid = false;
    input->velocity_rpm[0] = left_rpm;
    input->velocity_rpm[1] = right_rpm;
    CHECK(ModeControl_Step(config, input, now, output));
}

static void test_velocity_mode(void)
{
    mode_control_config_t config = config_for(MODE_VELOCITY_TEST);
    mode_control_input_t input = {0};
    mode_control_output_t output;
    const wear_output_t wear = {0};
    bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];

    config.gear = 1U;
    input.position_deg[0] = NAN;
    input.position_deg[1] = 2000.0F;
    ModeControl_Reset();
    for (uint32_t now = 0U; now < 80U; now += MODE_CONTROL_PERIOD_MS)
    {
        step_velocity(&config, &input, &output, now, -8.0F, -14.5F);
        CHECK(output.torque_nm[0] == 0.0F && output.torque_nm[1] == 0.0F);
    }
    for (uint32_t now = 80U; now <= 190U; now += MODE_CONTROL_PERIOD_MS)
    {
        step_velocity(&config, &input, &output, now, 0.0F, 0.0F);
        CHECK(output.torque_nm[0] == 0.0F && output.torque_nm[1] == 0.0F);
    }

    for (uint32_t now = 200U; now <= 240U; now += MODE_CONTROL_PERIOD_MS)
    {
        step_velocity(&config, &input, &output, now, -8.0F, 0.0F);
        CHECK(output.torque_nm[0] == 0.0F && output.torque_nm[1] == 0.0F);
    }
    step_velocity(&config, &input, &output, 250U, -8.0F, 0.0F);
    CHECK(output.effective_mode == MODE_VELOCITY_TEST && output.torque_limit_nm == 1.0F);
    CHECK(output.torque_nm[0] < 0.0F && output.torque_nm[0] > -0.04F);
    CHECK(output.torque_nm[1] == 0.0F);
    CHECK(ModeActuator_Build(&output, &wear, 250U, frames));
    CHECK(get_float(&frames[0].data[4]) == output.torque_nm[0]);
    CHECK(get_float(&frames[1].data[4]) == 0.0F);
    for (uint8_t offset = 8U; offset < 24U; ++offset)
    {
        CHECK(frames[0].data[offset] == 0U && frames[1].data[offset] == 0U);
    }

    step_velocity(&config, &input, &output, 290U, -8.0F, 0.0F);
    CHECK(fabsf(output.torque_nm[0] + 0.5F) < 0.001F);
    step_velocity(&config, &input, &output, 340U, -8.0F, 0.0F);
    CHECK(output.torque_nm[0] == -1.0F && output.torque_nm[1] == 0.0F);
    CHECK(fabsf(output.filtered_velocity_rpm[0] + 8.0F) < 0.001F);

    CHECK(ModeVelocityTest_AssistTorque(-8.0F, -4.0F, 1.0F) == -1.0F);
    CHECK(ModeVelocityTest_AssistTorque(8.0F, -1.0F, 1.0F) == 0.0F);
    CHECK(ModeVelocityTest_AssistTorque(0.0F, -1.0F, 1.0F) == 0.0F);
    CHECK(ModeVelocityTest_AssistTorque(-30.0F, -1.0F, 1.0F) == 0.0F);
    const float low_torque = ModeVelocityTest_AssistTorque(-1.0F, -1.0F, 1.0F);
    const float near_cutoff = ModeVelocityTest_AssistTorque(-28.0F, -1.0F, 1.0F);
    CHECK(low_torque < 0.0F && low_torque > -0.30F);
    CHECK(near_cutoff < 0.0F && near_cutoff > -0.04F);

    /* Overspeed ends the pulse. Slowing down in the lift direction cannot restart it. */
    step_velocity(&config, &input, &output, 350U, -30.0F, 0.0F);
    for (uint32_t now = 360U; now <= 430U; now += MODE_CONTROL_PERIOD_MS)
    {
        step_velocity(&config, &input, &output, now, -8.0F, 0.0F);
        CHECK(output.torque_nm[0] == 0.0F);
    }
    for (uint32_t now = 440U; now <= 520U; now += MODE_CONTROL_PERIOD_MS)
    {
        step_velocity(&config, &input, &output, now, 8.0F, 0.0F);
        CHECK(output.torque_nm[0] == 0.0F);
    }
    config.gear = 8U;
    for (uint32_t now = 530U; now <= 640U; now += MODE_CONTROL_PERIOD_MS)
    {
        step_velocity(&config, &input, &output, now, -8.0F, 0.0F);
    }
    CHECK(output.torque_limit_nm == 12.0F && output.torque_nm[0] < -6.0F);
    CHECK(output.torque_nm[1] == 0.0F);
    CHECK(ModeControl_Step(&config, &input, 660U, &output));
    CHECK(output.torque_nm[0] == 0.0F);
    for (uint32_t now = 670U; now <= 740U; now += MODE_CONTROL_PERIOD_MS)
    {
        step_velocity(&config, &input, &output, now, -8.0F, 0.0F);
        CHECK(output.torque_nm[0] == 0.0F);
    }
    refresh(&input, 750U);
    input.velocity_rpm[0] = 61.0F;
    CHECK(!ModeControl_Step(&config, &input, 750U, &output));
}

static void test_gait_phase(void)
{
    gait_phase_input_t input = {
        .accel_mg = {80, -50, 970}, .gyro_mdps = {13000, -8000, 21000}
    };
    gait_phase_result_t result = {0};
    GaitPhase_Reset();
    for (uint8_t i = 0U; i < 32U; ++i)
    {
        const float step = (float)i;
        input.time_ms = (uint32_t)i * MODE_CONTROL_PERIOD_MS;
        input.joint_rad[0] = 0.003F * step * step;
        input.joint_rad[1] = -0.04F * step;
        input.joint_rad_s[0] = 0.06F * step;
        input.joint_rad_s[1] = -0.8F;
        GaitPhase_Step(&input, &result);
        CHECK(result.state == (i < 24U ? GAIT_PHASE_WARMUP : GAIT_PHASE_READY));
    }
    CHECK(result.history_count == GAIT_PHASE_WINDOW && result.walking > 0.999F);
    /* Reference values from the exported NumPy network for the same SI inputs. */
    CHECK(fabsf(result.phase[0] - 0.68760359F) < 0.0001F);
    CHECK(fabsf(result.phase[1] - 0.41504979F) < 0.0001F);
    CHECK(fabsf(result.phase[2] - 0.90582854F) < 0.0001F);
    CHECK(fabsf(result.phase[3] - 0.26879102F) < 0.0001F);
    input.time_ms += 2U * MODE_CONTROL_PERIOD_MS;
    GaitPhase_Step(&input, &result);
    CHECK(result.state == GAIT_PHASE_WARMUP && result.history_count == 1U);
}

static void test_gait_assist_release(void)
{
    gait_phase_result_t gait = {
        .state = GAIT_PHASE_READY, .walking = 0.98F, .phase = {0.60F, 0.20F, 0.94F, 0.45F}
    };
    mode_control_input_t input = {.velocity_rpm = {-15.0F, 8.0F}};
    mode_control_output_t output = {0};
    mode_command_registers_t registers[MODE_CONTROL_SIDE_COUNT];
    const wear_output_t wear = {0};
    GaitAssist_Reset();
    for (uint8_t i = 0U; i < 8U; ++i)
    {
        gait.time_ms = (uint32_t)i * MODE_CONTROL_PERIOD_MS;
        GaitAssist_Step(&gait, &input, gait.time_ms, &output);
        CHECK(output.torque_nm[0] == 0.0F && output.torque_nm[1] == 0.0F);
    }
    gait.phase[2] = 0.02F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    CHECK(output.torque_nm[0] == 0.0F);
    for (uint8_t i = 0U; i < 24U; ++i)
    {
        gait.time_ms += MODE_CONTROL_PERIOD_MS;
        gait.phase[2] = ((i % 2U) == 0U) ? 0.04F : 0.97F;
        gait.phase[0] = (i == 10U) ? 0.99F : 0.63F;
        GaitAssist_Step(&gait, &input, gait.time_ms, &output);
        CHECK(output.torque_nm[0] < 0.0F && output.torque_nm[0] >= -S2_GAIT_ASSIST_PEAK_NM);
        CHECK(output.torque_nm[1] == -output.torque_nm[0]);
    }
    CHECK(output.torque_nm[0] < -0.95F * S2_GAIT_ASSIST_PEAK_NM);
    CHECK(ModeActuator_BuildRegisters(&output, &wear, gait.time_ms, registers));
    CHECK(registers[0].torque_nm > 0.95F * S2_GAIT_ASSIST_PEAK_NM &&
          registers[0].kp == 0.0F && registers[0].kd == 0.0F);
    CHECK(registers[1].torque_nm == registers[0].torque_nm);
    CHECK(GaitAssist_AllowsPair(&gait, &input, 0U, gait.time_ms));
    CHECK(!GaitAssist_AllowsPair(&gait, &input, 0U, gait.time_ms + MODE_CONTROL_MAX_AGE_MS));
    const float before_deceleration = output.torque_nm[1];
    input.velocity_rpm[1] = 3.2F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    CHECK(output.torque_nm[1] > 0.0F && output.torque_nm[1] < before_deceleration);
    CHECK(output.torque_nm[0] == -output.torque_nm[1]);
    input.velocity_rpm[1] = -8.0F;
    CHECK(!GaitAssist_AllowsPair(&gait, &input, 0U, gait.time_ms));
    input.velocity_rpm[1] = 8.0F;
    gait.phase[1] = 0.6F;
    CHECK(!GaitAssist_AllowsPair(&gait, &input, 0U, gait.time_ms));
    gait.phase[1] = 0.2F;
    gait.phase[0] = 0.98F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    CHECK(output.torque_nm[0] < 0.0F);
    gait.phase[0] = 0.02F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    CHECK(output.torque_nm[0] == 0.0F);
    gait.phase[0] = 0.63F;
    gait.phase[2] = 0.96F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    gait.phase[2] = 0.02F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    gait.phase[2] = 0.03F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    CHECK(output.torque_nm[0] == 0.0F);

    gait.phase[1] = 0.63F;
    gait.phase[0] = 0.21F;
    gait.phase[3] = 0.96F;
    input.velocity_rpm[0] = 8.0F;
    input.velocity_rpm[1] = -9.0F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    gait.phase[3] = 0.02F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    gait.phase[3] = 0.04F;
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    CHECK(output.torque_nm[0] > 0.0F && output.torque_nm[1] == -output.torque_nm[0]);
    CHECK(ModeActuator_BuildRegisters(&output, &wear, gait.time_ms, registers));
    CHECK(registers[0].torque_nm < 0.0F && registers[1].torque_nm == registers[0].torque_nm);
    input.velocity_rpm[1] = 1.0F;
    CHECK(!GaitAssist_AllowsPair(&gait, &input, 1U, gait.time_ms));
    gait.time_ms += MODE_CONTROL_PERIOD_MS;
    GaitAssist_Step(&gait, &input, gait.time_ms, &output);
    CHECK(output.torque_nm[0] == 0.0F && output.torque_nm[1] == 0.0F);
}

static void test_sine_mode(void)
{
    mode_control_config_t config = config_for(MODE_SINE_TEST);
    mode_control_input_t input = {0};
    mode_control_output_t output;
    wear_output_t wear = {0};
    bsp_canfd_frame_t frames[MODE_CONTROL_SIDE_COUNT];

    ModeControl_Reset();
    ModeActuator_Reset();
    refresh(&input, 100U);
    input.imu_valid = false;
    CHECK(!ModeControl_Step(&config, &input, 100U, &output));
    input.sine_reference = (mode_sine_reference_t){{0.25F, -0.5F}, {0.01745329252F, -0.01745329252F}, true};
    input.position_deg[0] = 6.0F;
    CHECK(!ModeControl_Step(&config, &input, 100U, &output));
    input.position_deg[0] = 0.0F;
    CHECK(ModeControl_Step(&config, &input, 100U, &output));
    CHECK(output.effective_mode == MODE_SINE_TEST && output.mit_kp > 0.0F);
    CHECK(output.torque_nm[0] == 0.0F && output.torque_nm[1] == 0.0F);
    CHECK(output.mit_position_rad[0] == 0.25F && output.mit_position_rad[1] == -0.5F);
    CHECK(output.mit_velocity_rad_s[0] == 0.0F && output.mit_velocity_rad_s[1] == 0.0F);

    refresh(&input, 350U);
    CHECK(ModeControl_Step(&config, &input, 350U, &output));
    CHECK(ModeActuator_Build(&output, &wear, 350U, frames));
    CHECK(get_float(&frames[0].data[4]) == 0.0F && get_float(&frames[1].data[4]) == 0.0F);
    CHECK(get_float(&frames[0].data[8]) > 0.25F && get_float(&frames[1].data[8]) > -0.5F);
    CHECK(get_float(&frames[0].data[16]) > 0.0F && get_float(&frames[0].data[20]) > 0.0F);

    refresh(&input, 3100U);
    input.position_deg[0] = 90.0F;
    input.position_deg[1] = -90.0F;
    CHECK(ModeControl_Step(&config, &input, 3100U, &output));
    CHECK(fabsf(output.mit_position_rad[0] - (0.25F + 1.5707963F)) < 0.001F);
    CHECK(fabsf(output.mit_position_rad[1] - (-0.5F + 1.5707963F)) < 0.001F);
    CHECK(fabsf(output.mit_velocity_rad_s[0]) < 0.001F);
    refresh(&input, 9100U);
    input.position_deg[0] = -90.0F;
    input.position_deg[1] = 90.0F;
    CHECK(ModeControl_Step(&config, &input, 9100U, &output));
    CHECK(fabsf(output.mit_position_rad[0] - (0.25F - 1.5707963F)) < 0.001F);
    CHECK(fabsf(output.mit_position_rad[1] - (-0.5F - 1.5707963F)) < 0.001F);
    refresh(&input, 15100U);
    input.position_deg[0] = 0.0F;
    input.position_deg[1] = 0.0F;
    CHECK(ModeControl_Step(&config, &input, 15100U, &output));
    CHECK(fabsf(output.mit_position_rad[0] - (0.25F + 1.5707963F)) < 0.001F);
    CHECK(output.mit_kp * (185.0F * 0.01745329252F) +
          output.mit_kd * (32.0F * 6.0F * 0.01745329252F) <= 2.0F);
    CHECK(ModeActuator_Build(&output, &wear, 15100U, frames));
    CHECK(get_float(&frames[0].data[4]) == 0.0F);

    input.position_deg[1] = 96.0F;
    CHECK(!ModeControl_Step(&config, &input, 15100U, &output));
    CHECK(!output.valid);
    input.position_deg[1] = 0.0F;
    input.velocity_rpm[1] = 21.0F;
    CHECK(!ModeControl_Step(&config, &input, 15100U, &output));
}

static void prepare_weak(mode_legacy_state_t *state)
{
    ModeLegacyReset(state);
    state->little_step_start_timer = 1.1F;
    state->requested_step_period = 1.2F;
    state->motor_torque_max = 6.0F;
}

static void test_weak_side_parameters(void)
{
    mode_legacy_state_t state;
    uint32_t cycle;
    prepare_weak(&state);
    state.lingzu_speedR = -10.0F;
    ModeWeakStep(&state, MODE_LEFTWEAK);
    CHECK(state.little_step_status == LITTLESTEP_RIGHT);
    CHECK(state.motorL_torque == 0.0F && state.motorR_torque == 0.0F);
    prepare_weak(&state);
    state.lingzu_speedL = -10.0F;
    ModeWeakStep(&state, MODE_RIGHTWEAK);
    CHECK(state.little_step_status == LITTLESTEP_RESET);
    /* Higher threshold on the right-weak mode must still be preserved. */
    prepare_weak(&state);
    state.lingzu_speedL = -20.0F;
    ModeWeakStep(&state, MODE_RIGHTWEAK);
    CHECK(state.little_step_status == LITTLESTEP_LEFT);
    state.lingzu_speedL = 0.1F;
    for (cycle = 0U; cycle < 35U; cycle++)
    {
        ModeWeakStep(&state, MODE_RIGHTWEAK);
    }
    CHECK(state.motorR_torque < 0.0F && state.motorL_torque > 0.0F);
    CHECK(state.motorL_torque == -0.25F * state.motorR_torque);
    prepare_weak(&state);
    state.lingzu_speedR = -20.0F;
    ModeWeakStep(&state, MODE_LEFTWEAK);
    state.lingzu_speedR = 0.1F;
    for (cycle = 0U; cycle < 35U; cycle++)
    {
        ModeWeakStep(&state, MODE_LEFTWEAK);
    }
    CHECK(state.motorL_torque < 0.0F && state.motorR_torque > 0.0F);
    CHECK(state.motorR_torque == -0.25F * state.motorL_torque);
    state.little_step_timer = state.little_step_half_T;
    ModeWeakStep(&state, MODE_LEFTWEAK);
    CHECK(state.motorL_torque == 0.0F && state.motorR_torque == 0.0F);
    state.little_step_timer = state.little_step_end_T;
    ModeWeakStep(&state, MODE_LEFTWEAK);
    CHECK(state.little_step_status == LITTLESTEP_RESET && state.little_step_timer == 0.0F);
}

static void test_wear(void)
{
    mode_control_input_t input = {0};
    mode_control_output_t mode = {0};
    wear_output_t wear;
    uint32_t cycle;
    WearDetection_Reset();
    mode.valid = true;
    mode.effective_mode = MODE_STRONG;
    for (cycle = 0U; cycle < 60U; cycle++)
    {
        refresh(&input, cycle * 10U);
        WearDetection_Step(true, &input, &mode, cycle * 10U, &wear);
    }
    CHECK(WearDetection_ProbeActive());
    CHECK(wear.override_mode && (wear.state == WEAR_PROBING));
    CHECK(wear.kd[0] == 4.0F && wear.velocity_rad_s[0] == 0.3F);
    for (cycle = 60U; cycle < 170U; cycle++)
    {
        refresh(&input, cycle * 10U);
        mode.filtered_velocity_rpm[0] = (cycle < 95U) ? (0.3F / 0.104719755F) : (0.5F / 0.104719755F);
        mode.filtered_velocity_rpm[1] = mode.filtered_velocity_rpm[0];
        WearDetection_Step(true, &input, &mode, cycle * 10U, &wear);
    }
    CHECK(wear.state == WEAR_DETACHED && wear.inhibit);
    WearDetection_Cancel();
    WearDetection_Step(false, &input, &mode, 1700U, &wear);
    CHECK(wear.state == WEAR_DETACHED && wear.inhibit);
    WearDetection_Reset();
    input.torque_valid = false;
    WearDetection_Step(true, &input, &mode, 1700U, &wear);
    CHECK(wear.state == WEAR_INPUT_INVALID && wear.inhibit);
    refresh(&input, 1800U);
    input.torque_received_ms[0] = 1700U;
    WearDetection_Step(true, &input, &mode, 1800U, &wear);
    CHECK(wear.state == WEAR_INPUT_INVALID && !WearDetection_ProbeActive());
    WearDetection_Step(false, &input, &mode, 1800U, &wear);
    CHECK(!wear.override_mode && !wear.inhibit);
}

int32_t main(void)
{
    test_output_contract();
    test_modes();
    test_sine_mode();
    test_gait_phase();
    test_gait_assist_release();
    test_velocity_mode();
    test_weak_side_parameters();
    test_wear();
    printf("PASS: %u control checks\n", s_checks);
    return EXIT_SUCCESS;
}
