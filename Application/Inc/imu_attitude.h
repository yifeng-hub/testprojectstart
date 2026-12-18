#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

enum
{
    IMU_AXIS_X,
    IMU_AXIS_Y,
    IMU_AXIS_Z,
    IMU_AXIS_COUNT,
    IMU_ATTITUDE_PERIOD_MS = 30U,
    IMU_WORLD_ACCEL_WINDOW = 10U,
    IMU_WORLD_Y_WINDOW = 90U,
    IMU_WORLD_GYRO_Z_WINDOW = 20U
};

#define IMU_GRAVITY_MPS2 (9.81f)
#define IMU_RAD_PER_DEG (0.017453292519943295f)

typedef struct
{
    float accel_mps2[IMU_AXIS_COUNT];
    float gyro_rad_s[IMU_AXIS_COUNT];
} imu_axes_t;

typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float world_accel_mps2[IMU_AXIS_COUNT];
    float world_gyro_rad_s[IMU_AXIS_COUNT];
    float world_velocity_abs_mps;
    float world_y_velocity_abs_mps;
    float world_gyro_z_mean_rad_s;
} imu_attitude_t;

typedef struct
{
    float q[4];
    float world_accel_window[IMU_WORLD_ACCEL_WINDOW];
    float world_y_window[IMU_WORLD_Y_WINDOW];
    float gyro_z_window[IMU_WORLD_GYRO_Z_WINDOW];
    float world_accel_sum;
    float world_y_sum;
    float gyro_z_sum;
    uint8_t world_accel_index;
    uint8_t world_y_index;
    uint8_t gyro_z_index;
    bool initialized;
} imu_attitude_filter_t;

void ImuAttitude_Reset(imu_attitude_filter_t *filter);
/* Map chip axes to the X1 body frame using a right-handed signed permutation.
 * Each output axis selects a signed source axis, numbered 1 to 3. */
bool ImuAttitude_MapAxes(const int8_t mounting[IMU_AXIS_COUNT], const imu_axes_t *chip,
                         imu_axes_t *body);
bool ImuAttitude_Update(imu_attitude_filter_t *filter, const imu_axes_t *axes,
                        float dt_s, imu_attitude_t *attitude);

#endif
