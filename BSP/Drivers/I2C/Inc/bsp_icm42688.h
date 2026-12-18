#ifndef BSP_ICM42688_H
#define BSP_ICM42688_H

#include <stdbool.h>
#include <stdint.h>

enum
{
    ICM42688_AXES = 3U
};

typedef struct
{
    int16_t accel[ICM42688_AXES];
    int16_t gyro[ICM42688_AXES];
} icm42688_sample_t;

#define ICM42688_ACCEL_LSB_PER_G (2048.0f)
#define ICM42688_GYRO_LSB_PER_DEG_S (16.4f)

/* Use both functions from the same dedicated task, with its default notification slot. */
bool ICM42688_Init(void);
bool ICM42688_ReadSample(icm42688_sample_t *sample);

#endif
