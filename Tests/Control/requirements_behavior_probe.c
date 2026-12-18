#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "mode_control.h"
#include "mode_actuator.h"
#include "wear_detection.h"

static void require(bool value)
{
    if (!value)
    {
        fprintf(stderr, "Probe setup failed\n");
        exit(EXIT_FAILURE);
    }
}

static float frame_torque(const bsp_canfd_frame_t *frame)
{
    float value;
    memcpy(&value, &frame->data[4], sizeof(value));
    return value;
}

static mode_control_input_t valid_input(uint32_t now)
{
    mode_control_input_t input = {0};
    input.motor_valid = true;
    input.imu_valid = true;
    input.torque_valid = true;
    input.received_ms[0] = now;
    input.received_ms[1] = now;
    input.torque_received_ms[0] = now;
    input.torque_received_ms[1] = now;
    input.imu_ms = now;
    input.posture = WALK_POSTURE;
    input.ai_mode = MODE_SOFT;
    return input;
}

static void probe_transmitted_slew(void)
{
    mode_control_output_t mode = {0};
    wear_output_t wear = {0};
    bsp_canfd_frame_t frames[2];
    float previous = 0.0F;
    float maximum_delta = 0.0F;
    uint32_t cycle;
    mode.valid = true;
    mode.effective_mode = MODE_STRONG;
    mode.torque_limit_nm = 10.0F;
    mode.slew_nm_per_cycle = 0.05F;
    mode.torque_nm[0] = 3.0F;
    mode.torque_nm[1] = 3.0F;
    ModeActuator_Reset();
    for (cycle = 0U; cycle < 100U; cycle++)
    {
        float current;
        mode.produced_ms = cycle * 10U;
        require(ModeActuator_Build(&mode, &wear, mode.produced_ms, frames));
        current = frame_torque(&frames[0]);
        maximum_delta = fmaxf(maximum_delta, fabsf(current - previous));
        previous = current;
    }
    printf("{\"case\":\"deadband_after_slew\",\"configured_step_nm\":%.6f,\"maximum_sent_step_nm\":%.6f}\n",
           mode.slew_nm_per_cycle, maximum_delta);
    wear.override_mode = true;
    wear.state = WEAR_PROBING;
    wear.torque_nm[0] = -0.5F;
    wear.torque_nm[1] = -0.5F;
    wear.velocity_rad_s[0] = 0.3F;
    wear.velocity_rad_s[1] = 0.3F;
    wear.kd[0] = 4.0F;
    wear.kd[1] = 4.0F;
    mode.produced_ms = 1000U;
    require(ModeActuator_Build(&mode, &wear, mode.produced_ms, frames));
    printf("{\"case\":\"normal_to_probe\",\"previous_sent_nm\":%.6f,\"new_sent_nm\":%.6f,\"sent_step_nm\":%.6f}\n",
           previous, frame_torque(&frames[0]), fabsf(frame_torque(&frames[0]) - previous));
}

static void probe_config_boundaries(void)
{
    mode_control_config_t config = {MODE_SOFT, 1U, 1.0F, 1.2F, 1.0F, 1.0F, false};
    mode_control_input_t input = valid_input(100U);
    mode_control_output_t output;
    float first_limit;
    require(ModeControl_ConfigValid(&config));
    ModeControl_Reset();
    require(ModeControl_Step(&config, &input, 100U, &output));
    first_limit = output.torque_limit_nm;
    config.gear = 8U;
    ModeControl_Reset();
    require(ModeControl_Step(&config, &input, 100U, &output));
    printf("{\"case\":\"soft_low_physical_limit\",\"config_accepted\":true,\"gear1_limit_nm\":%.6f,\"gear8_limit_nm\":%.6f}\n",
           first_limit, output.torque_limit_nm);
    config.mode = MODE_DEMO;
    input.imu_valid = false;
    ModeControl_Reset();
    printf("{\"case\":\"demo_without_imu\",\"step_accepted\":%s}\n",
           ModeControl_Step(&config, &input, 100U, &output) ? "true" : "false");
    config.mode = MODE_EXERCISE;
    input = valid_input(100U);
    ModeControl_Reset();
    require(ModeControl_Step(&config, &input, 100U, &output));
    printf("{\"case\":\"exercise\",\"output_valid\":true,\"left_torque_nm\":%.6f,\"right_torque_nm\":%.6f}\n",
           output.torque_nm[0], output.torque_nm[1]);
}

int32_t main(void)
{
    probe_transmitted_slew();
    probe_config_boundaries();
    return EXIT_SUCCESS;
}
