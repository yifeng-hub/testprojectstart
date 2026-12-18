#include <stddef.h>

#include "FreeRTOS.h"
#include "task.h"
#include "bsp_icm42688.h"
#include "canfd_app.h"
#include "Control/x1_posture.h"
#include "imu_task.h"
#include "local_mode_config.h"

enum
{
    IMU_TASK_STACK_WORDS = 384U,
    IMU_TASK_PRIORITY = tskIDLE_PRIORITY + 2U,
    IMU_RETRY_DELAY_MS = 250U,
    IMU_RESTART_AFTER_ERRORS = 3U,
    IMU_MAX_SAMPLE_AGE_MS = 2U * IMU_ATTITUDE_PERIOD_MS,
    IMU_MILLI_PER_UNIT = 1000U
};

_Static_assert((IMU_ATTITUDE_PERIOD_MS * configTICK_RATE_HZ) % IMU_MILLI_PER_UNIT == 0U,
               "The X1 attitude period must be an exact number of RTOS ticks");
_Static_assert((uint32_t)ICM42688_AXES == (uint32_t)IMU_AXIS_COUNT,
               "ICM-42688 and attitude axes must have the same length");
_Static_assert((uint32_t)CANFD_IMU_AXIS_COUNT == (uint32_t)IMU_AXIS_COUNT,
               "CAN FD telemetry and attitude axes must have the same length");

static imu_attitude_filter_t s_filter;
static imu_task_sample_t s_imu_sample;
static x1_posture_state_t s_recognizer;
static uint32_t s_calibration_generation;
static const int8_t s_mounting[IMU_AXIS_COUNT] = {
    S2_IMU_X1_AXIS_X, S2_IMU_X1_AXIS_Y, S2_IMU_X1_AXIS_Z
};

static void convert_axes(const icm42688_sample_t *raw, imu_axes_t *axes)
{
    /* Keep six-axis telemetry in package coordinates. */
    const float accel_scale = IMU_GRAVITY_MPS2 / ICM42688_ACCEL_LSB_PER_G;
    const float gyro_scale = IMU_RAD_PER_DEG / ICM42688_GYRO_LSB_PER_DEG_S;

    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; ++axis)
    {
        axes->accel_mps2[axis] = (float)raw->accel[axis] * accel_scale;
        axes->gyro_rad_s[axis] = (float)raw->gyro[axis] * gyro_scale;
    }
}

static void publish_sample(const imu_axes_t *axes, const imu_attitude_t *attitude,
                           uint32_t sample_ms)
{
    canfd_imu_telemetry_t telemetry = {
        .sample_ms = sample_ms,
        .attitude_mdeg = {
            (int32_t)(attitude->roll_deg * (float)IMU_MILLI_PER_UNIT),
            (int32_t)(attitude->pitch_deg * (float)IMU_MILLI_PER_UNIT),
            (int32_t)(attitude->yaw_deg * (float)IMU_MILLI_PER_UNIT)
        }
    };

    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; ++axis)
    {
        telemetry.accel_mg[axis] = (int32_t)(axes->accel_mps2[axis] *
                                            ((float)IMU_MILLI_PER_UNIT / IMU_GRAVITY_MPS2));
        telemetry.gyro_mdps[axis] = (int32_t)(axes->gyro_rad_s[axis] *
                                             ((float)IMU_MILLI_PER_UNIT / IMU_RAD_PER_DEG));
    }
    taskENTER_CRITICAL();
    s_imu_sample.axes = *axes;
    s_imu_sample.attitude = *attitude;
    s_imu_sample.sample_ms = sample_ms;
    ++s_imu_sample.sequence;
    s_imu_sample.valid = true;
    taskEXIT_CRITICAL();

    (void)CANFD_AppPublishImuTelemetry(&telemetry);
}

static void invalidate_posture(void)
{
    X1Posture_Reset(&s_recognizer);
    (void)CANFD_AppPublishPosture(NULL, 0U);
}

static void update_posture(const imu_attitude_t *attitude, uint32_t sample_ms, bool aligned)
{
    canfd_posture_motor_feedback_t feedback;
    x1_posture_result_t recognized;

    if (!aligned || !CANFD_AppGetPostureFeedback(sample_ms, &feedback))
    {
        invalidate_posture();
        return;
    }
    if (feedback.calibration_generation != s_calibration_generation)
    {
        X1Posture_Reset(&s_recognizer);
        s_calibration_generation = feedback.calibration_generation;
    }
    if (!X1Posture_Step(&s_recognizer, attitude, feedback.velocity_rpm, &recognized))
    {
        (void)CANFD_AppPublishPosture(NULL, 0U);
        return;
    }
    const canfd_mode_posture_t posture = {
        .sample_ms = sample_ms,
        .roll_deg = attitude->roll_deg,
        .pitch_deg = attitude->pitch_deg,
        .yaw_deg = attitude->yaw_deg,
        .world_gyro_x_rad_s = attitude->world_gyro_rad_s[IMU_AXIS_X],
        .world_gyro_z_average_rad_s = attitude->world_gyro_z_mean_rad_s,
        .world_y_velocity_abs = attitude->world_y_velocity_abs_mps,
        .posture = recognized.posture,
        .ai_mode = recognized.ai_mode
    };
    if (!CANFD_AppPublishPosture(&posture, feedback.calibration_generation))
    {
        X1Posture_Reset(&s_recognizer);
    }
}

static void invalidate_sample(bool read_error)
{
    taskENTER_CRITICAL();
    s_imu_sample.valid = false;
    if (read_error)
    {
        ++s_imu_sample.read_errors;
    }
    taskEXIT_CRITICAL();

    (void)CANFD_AppPublishImuTelemetry(NULL);
    invalidate_posture();
}

static void process_sample(const icm42688_sample_t *raw, TickType_t sampled, TickType_t previous)
{
    const TickType_t elapsed = sampled - previous;
    const uint32_t sample_ms = sampled * portTICK_PERIOD_MS;
    imu_axes_t chip;
    imu_axes_t body;
    imu_attitude_t attitude;

    if (elapsed > pdMS_TO_TICKS(MODE_CONTROL_IMU_MAX_AGE_MS))
    {
        invalidate_posture();
    }
    if (elapsed > pdMS_TO_TICKS(IMU_MAX_SAMPLE_AGE_MS))
    {
        ImuAttitude_Reset(&s_filter);
    }
    convert_axes(raw, &chip);
    const bool aligned = ImuAttitude_MapAxes(s_mounting, &chip, &body);
    const imu_axes_t *fusion_axes = aligned ? &body : &chip;
    if (ImuAttitude_Update(&s_filter, fusion_axes, (float)elapsed / (float)configTICK_RATE_HZ, &attitude))
    {
        publish_sample(&chip, &attitude, sample_ms);
        update_posture(&attitude, sample_ms, aligned);
    }
    else
    {
        invalidate_sample(false);
    }
}

static void sample_until_fault(void)
{
    const TickType_t period = pdMS_TO_TICKS(IMU_ATTITUDE_PERIOD_MS);
    TickType_t wake = xTaskGetTickCount();
    TickType_t previous = wake - period;
    uint8_t errors = 0U;
    icm42688_sample_t raw;

    ImuAttitude_Reset(&s_filter);
    while (errors < IMU_RESTART_AFTER_ERRORS)
    {
        if (ICM42688_ReadSample(&raw))
        {
            const TickType_t sampled = xTaskGetTickCount();

            process_sample(&raw, sampled, previous);
            previous = sampled;
            errors = 0U;
        }
        else
        {
            invalidate_sample(true);
            ++errors;
        }
        if (xTaskDelayUntil(&wake, period) == pdFALSE)
        {
            wake = xTaskGetTickCount();
            (void)xTaskDelayUntil(&wake, period);
        }
    }
}

static void imu_task(void *argument)
{
    (void)argument;

    for (;;)
    {
        if (ICM42688_Init())
        {
            sample_until_fault();
        }
        else
        {
            invalidate_sample(true);
        }
        vTaskDelay(pdMS_TO_TICKS(IMU_RETRY_DELAY_MS));
    }
}

bool Imu_TaskCreate(void)
{
    return xTaskCreate(imu_task, "Imu", IMU_TASK_STACK_WORDS, NULL,
                       IMU_TASK_PRIORITY, NULL) == pdPASS;
}

bool Imu_TaskGetAttitude(imu_task_sample_t *sample)
{
    if (sample == NULL)
    {
        return false;
    }
    taskENTER_CRITICAL();
    *sample = s_imu_sample;
    taskEXIT_CRITICAL();

    const uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if ((uint32_t)(now_ms - sample->sample_ms) > IMU_MAX_SAMPLE_AGE_MS)
    {
        sample->valid = false;
    }
    return sample->valid;
}
