#ifndef IMU_TASK_H
#define IMU_TASK_H

#include "imu_attitude.h"

typedef struct
{
    imu_axes_t axes;
    imu_attitude_t attitude;
    uint32_t sample_ms;
    uint32_t sequence;
    uint32_t read_errors;
    bool valid;
} imu_task_sample_t;

bool Imu_TaskCreate(void);

/* Task context only. False indicates that the snapshot is unavailable or stale. */
bool Imu_TaskGetAttitude(imu_task_sample_t *sample);

#endif
