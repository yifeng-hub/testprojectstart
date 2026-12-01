#ifndef IMU_TASK_H
#define IMU_TASK_H

#include <stdbool.h>

/*
 * IMU 采集任务：负责 ICM-42688-P 的上电初始化、断线重连与周期采样。
 * 采样结果统一写入 imu.h 中的 g_imu，其他任务只读即可。
 */
bool IMU_TaskCreate(void);

#endif /* IMU_TASK_H */
