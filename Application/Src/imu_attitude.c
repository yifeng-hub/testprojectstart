#include <math.h>
#include "imu_attitude.h"

#define IMU_ACCEL_MIN_MPS2 (0.8f * IMU_GRAVITY_MPS2)
#define IMU_ACCEL_MAX_MPS2 (1.2f * IMU_GRAVITY_MPS2)
#define IMU_GRAVITY_GAIN_PER_S (2.0f)
#define IMU_PERIOD_SECONDS ((float)IMU_ATTITUDE_PERIOD_MS / 1000.0f)

static void initialize_orientation(float q[4], const float accel[IMU_AXIS_COUNT])
{
    const float ay = accel[IMU_AXIS_Y];
    const float az = accel[IMU_AXIS_Z];
    const float roll_half = 0.5f * atan2f(ay, az);
    const float pitch_half = 0.5f * atan2f(-accel[IMU_AXIS_X], sqrtf(ay * ay + az * az));
    const float cr = cosf(roll_half);
    const float sr = sinf(roll_half);
    const float cp = cosf(pitch_half);
    const float sp = sinf(pitch_half);

    q[0] = cr * cp;
    q[1] = sr * cp;
    q[2] = cr * sp;
    q[3] = -sr * sp;
}

static void correct_gyro(const float q[4], const float accel[IMU_AXIS_COUNT],
                         float accel_norm, float gyro[IMU_AXIS_COUNT])
{
    /* Cross product of measured and predicted gravity in sensor coordinates. */
    const float gx = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    const float gy = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    const float gz = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
    const float gain = IMU_GRAVITY_GAIN_PER_S / accel_norm;

    gyro[IMU_AXIS_X] += gain * (accel[IMU_AXIS_Y] * gz - accel[IMU_AXIS_Z] * gy);
    gyro[IMU_AXIS_Y] += gain * (accel[IMU_AXIS_Z] * gx - accel[IMU_AXIS_X] * gz);
    gyro[IMU_AXIS_Z] += gain * (accel[IMU_AXIS_X] * gy - accel[IMU_AXIS_Y] * gx);
}

static void integrate_gyro(float q[4], const float gyro[IMU_AXIS_COUNT], float dt_s)
{
    const float x = 0.5f * dt_s * gyro[IMU_AXIS_X];
    const float y = 0.5f * dt_s * gyro[IMU_AXIS_Y];
    const float z = 0.5f * dt_s * gyro[IMU_AXIS_Z];
    const float w_next = q[0] - q[1] * x - q[2] * y - q[3] * z;
    const float x_next = q[1] + q[0] * x + q[2] * z - q[3] * y;
    const float y_next = q[2] + q[0] * y + q[3] * x - q[1] * z;
    const float z_next = q[3] + q[0] * z + q[1] * y - q[2] * x;
    const float scale = 1.0f / sqrtf(w_next * w_next + x_next * x_next +
                                     y_next * y_next + z_next * z_next);

    q[0] = w_next * scale;
    q[1] = x_next * scale;
    q[2] = y_next * scale;
    q[3] = z_next * scale;
}

static void rotate_without_yaw(const float sensor[IMU_AXIS_COUNT], float sr, float cr,
                               float sp, float cp, float world[IMU_AXIS_COUNT])
{
    const float tilted_z = sr * sensor[IMU_AXIS_Y] + cr * sensor[IMU_AXIS_Z];

    world[IMU_AXIS_X] = cp * sensor[IMU_AXIS_X] + sp * tilted_z;
    world[IMU_AXIS_Y] = cr * sensor[IMU_AXIS_Y] - sr * sensor[IMU_AXIS_Z];
    world[IMU_AXIS_Z] = -sp * sensor[IMU_AXIS_X] + cp * tilted_z;
}

static void update_world_features(imu_attitude_filter_t *filter, imu_attitude_t *attitude)
{
    const float *a = attitude->world_accel_mps2;
    const float accel_norm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    const float world_y = fabsf(a[IMU_AXIS_Y]);
    const float gyro_z = attitude->world_gyro_rad_s[IMU_AXIS_Z];
    const uint8_t accel_index = filter->world_accel_index;
    const uint8_t y_index = filter->world_y_index;
    const uint8_t z_index = filter->gyro_z_index;

    filter->world_accel_sum += accel_norm - filter->world_accel_window[accel_index];
    filter->world_y_sum += world_y - filter->world_y_window[y_index];
    filter->gyro_z_sum += gyro_z - filter->gyro_z_window[z_index];
    filter->world_accel_window[accel_index] = accel_norm;
    filter->world_y_window[y_index] = world_y;
    filter->gyro_z_window[z_index] = gyro_z;
    filter->world_accel_index = (uint8_t)((accel_index + 1U) % IMU_WORLD_ACCEL_WINDOW);
    filter->world_y_index = (uint8_t)((y_index + 1U) % IMU_WORLD_Y_WINDOW);
    filter->gyro_z_index = (uint8_t)((z_index + 1U) % IMU_WORLD_GYRO_Z_WINDOW);
    attitude->world_velocity_abs_mps = filter->world_accel_sum * IMU_PERIOD_SECONDS;
    attitude->world_y_velocity_abs_mps = filter->world_y_sum * IMU_PERIOD_SECONDS;
    attitude->world_gyro_z_mean_rad_s = filter->gyro_z_sum / (float)IMU_WORLD_GYRO_Z_WINDOW;
}

static void output_attitude(imu_attitude_filter_t *filter, const imu_axes_t *axes,
                            imu_attitude_t *attitude)
{
    const float *q = filter->q;
    const float roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                              1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
    const float pitch_sin = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    const float pitch = asinf(fminf(1.0f, fmaxf(-1.0f, pitch_sin)));
    const float yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                             1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]));
    const float sr = sinf(roll);
    const float cr = cosf(roll);
    const float sp = sinf(pitch);
    const float cp = cosf(pitch);

    attitude->roll_deg = roll / IMU_RAD_PER_DEG;
    attitude->pitch_deg = pitch / IMU_RAD_PER_DEG;
    attitude->yaw_deg = yaw / IMU_RAD_PER_DEG;
    /* X1 removes roll and pitch from the sensor axes and leaves heading out. */
    rotate_without_yaw(axes->accel_mps2, sr, cr, sp, cp, attitude->world_accel_mps2);
    rotate_without_yaw(axes->gyro_rad_s, sr, cr, sp, cp, attitude->world_gyro_rad_s);
    attitude->world_accel_mps2[IMU_AXIS_Z] -= IMU_GRAVITY_MPS2;
    update_world_features(filter, attitude);
}

void ImuAttitude_Reset(imu_attitude_filter_t *filter)
{
    *filter = (imu_attitude_filter_t){0};
}

bool ImuAttitude_MapAxes(const int8_t mounting[IMU_AXIS_COUNT], const imu_axes_t *chip,
                         imu_axes_t *body)
{
    uint8_t indices[IMU_AXIS_COUNT];
    uint8_t reversals = 0U;
    imu_axes_t mapped = {0};

    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; ++axis)
    {
        const int32_t selection = mounting[axis];
        const int32_t magnitude = (selection < 0) ? -selection : selection;
        const float sign = (selection < 0) ? -1.0f : 1.0f;

        if ((magnitude == 0) || (magnitude > IMU_AXIS_COUNT))
        {
            return false;
        }
        const uint8_t index = (uint8_t)(magnitude - 1);
        indices[axis] = index;
        reversals += (uint8_t)(selection < 0);
        mapped.accel_mps2[axis] = sign * chip->accel_mps2[index];
        mapped.gyro_rad_s[axis] = sign * chip->gyro_rad_s[index];
    }
    const uint8_t x = indices[IMU_AXIS_X];
    const uint8_t y = indices[IMU_AXIS_Y];
    const uint8_t z = indices[IMU_AXIS_Z];
    const uint8_t inversions = (uint8_t)((x > y) + (x > z) + (y > z));
    if ((x == y) || (x == z) || (y == z) || ((inversions + reversals) % 2U != 0U))
    {
        return false;
    }
    *body = mapped;
    return true;
}

bool ImuAttitude_Update(imu_attitude_filter_t *filter, const imu_axes_t *axes,
                        float dt_s, imu_attitude_t *attitude)
{
    const float *a = axes->accel_mps2;
    const float accel_norm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    const bool accel_usable = (accel_norm >= IMU_ACCEL_MIN_MPS2) &&
                              (accel_norm <= IMU_ACCEL_MAX_MPS2);
    float gyro[IMU_AXIS_COUNT] = {axes->gyro_rad_s[0], axes->gyro_rad_s[1], axes->gyro_rad_s[2]};

    if (!filter->initialized)
    {
        if (!accel_usable)
        {
            return false;
        }
        initialize_orientation(filter->q, a);
        filter->initialized = true;
    }
    else
    {
        if (accel_usable)
        {
            correct_gyro(filter->q, a, accel_norm, gyro);
        }
        integrate_gyro(filter->q, gyro, dt_s);
    }
    output_attitude(filter, axes, attitude);
    return true;
}
