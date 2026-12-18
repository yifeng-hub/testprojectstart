#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "imu_attitude.h"

#define TEST_STEP_S ((float)IMU_ATTITUDE_PERIOD_MS / 1000.0f)
#define TEST_TOLERANCE (0.05f)

static void expect_near(float actual, float expected)
{
    assert(fabsf(actual - expected) < TEST_TOLERANCE);
}

static void test_static_tilt(void)
{
    imu_attitude_filter_t filter;
    imu_attitude_t output;
    imu_axes_t axes = {0};
    const float roll = 30.0f * IMU_RAD_PER_DEG;
    const float pitch = -20.0f * IMU_RAD_PER_DEG;

    ImuAttitude_Reset(&filter);
    assert(!ImuAttitude_Update(&filter, &axes, TEST_STEP_S, &output));
    axes.accel_mps2[IMU_AXIS_X] = -IMU_GRAVITY_MPS2 * sinf(pitch);
    axes.accel_mps2[IMU_AXIS_Y] = IMU_GRAVITY_MPS2 * cosf(pitch) * sinf(roll);
    axes.accel_mps2[IMU_AXIS_Z] = IMU_GRAVITY_MPS2 * cosf(pitch) * cosf(roll);

    assert(ImuAttitude_Update(&filter, &axes, TEST_STEP_S, &output));
    expect_near(output.roll_deg, 30.0f);
    expect_near(output.pitch_deg, -20.0f);
    expect_near(output.yaw_deg, 0.0f);
    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; ++axis)
    {
        expect_near(output.world_accel_mps2[axis], 0.0f);
    }
}

static void test_relative_yaw_and_filters(void)
{
    imu_attitude_filter_t filter;
    imu_attitude_t output;
    imu_axes_t axes = { .accel_mps2 = {0.0f, 0.0f, IMU_GRAVITY_MPS2} };
    const float turn_rate = 60.0f * IMU_RAD_PER_DEG;

    ImuAttitude_Reset(&filter);
    assert(ImuAttitude_Update(&filter, &axes, TEST_STEP_S, &output));
    axes.gyro_rad_s[IMU_AXIS_Z] = turn_rate;
    for (uint8_t sample = 0U; sample < 50U; ++sample)
    {
        assert(ImuAttitude_Update(&filter, &axes, TEST_STEP_S, &output));
    }
    expect_near(output.roll_deg, 0.0f);
    expect_near(output.pitch_deg, 0.0f);
    expect_near(output.yaw_deg, 90.0f);
    expect_near(output.world_gyro_z_mean_rad_s, turn_rate);

    axes.gyro_rad_s[IMU_AXIS_Z] = 0.0f;
    axes.accel_mps2[IMU_AXIS_Y] = IMU_GRAVITY_MPS2;
    for (uint8_t sample = 0U; sample < IMU_WORLD_Y_WINDOW + 1U; ++sample)
    {
        assert(ImuAttitude_Update(&filter, &axes, TEST_STEP_S, &output));
    }
    /* Large translation is excluded from gravity feedback. X1 levels the axes with yaw zero. */
    expect_near(output.roll_deg, 0.0f);
    expect_near(output.world_accel_mps2[IMU_AXIS_X], 0.0f);
    expect_near(output.world_accel_mps2[IMU_AXIS_Y], IMU_GRAVITY_MPS2);
    expect_near(output.world_velocity_abs_mps, IMU_GRAVITY_MPS2 * TEST_STEP_S * IMU_WORLD_ACCEL_WINDOW);
    expect_near(output.world_y_velocity_abs_mps, IMU_GRAVITY_MPS2 * TEST_STEP_S * IMU_WORLD_Y_WINDOW);
    expect_near(output.world_gyro_z_mean_rad_s, 0.0f);
}

static void test_mounting(void)
{
    const imu_axes_t chip = {{1.0f, 2.0f, 3.0f}, {4.0f, 5.0f, 6.0f}};
    const int8_t rotated[IMU_AXIS_COUNT] = {-2, 1, 3};
    const int8_t reflected[IMU_AXIS_COUNT] = {2, 1, 3};
    const int8_t repeated[IMU_AXIS_COUNT] = {1, 1, 3};
    const int8_t unset[IMU_AXIS_COUNT] = {1, 2, 0};
    imu_axes_t body;

    assert(ImuAttitude_MapAxes(rotated, &chip, &body));
    expect_near(body.accel_mps2[IMU_AXIS_X], -2.0f);
    expect_near(body.accel_mps2[IMU_AXIS_Y], 1.0f);
    expect_near(body.accel_mps2[IMU_AXIS_Z], 3.0f);
    expect_near(body.gyro_rad_s[IMU_AXIS_X], -5.0f);
    assert(!ImuAttitude_MapAxes(reflected, &chip, &body));
    assert(!ImuAttitude_MapAxes(repeated, &chip, &body));
    assert(!ImuAttitude_MapAxes(unset, &chip, &body));
}

int32_t main(void)
{
    test_static_tilt();
    test_relative_yaw_and_filters();
    test_mounting();
    (void)puts("PASS: IMU attitude and X1 world features");
    return 0;
}
