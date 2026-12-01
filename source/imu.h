#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

/*
 * ICM-42688-P (TDK-InvenSense) 驱动，走 LPI2C2。
 *
 * 硬件连接（S2_NXP_1114 原理图）：
 *   U6 pin14 AP_SDA  -> R39 10R -> I2C2_SDA_42688 -> P1_8
 *   U6 pin13 AP_SCL  -> R40 10R -> I2C2_SCL_42688 -> P1_9
 *   U6 pin12 AP_CS   -> R41 10k 上拉到 3V3（I2C 模式，禁止 SPI）
 *   U6 pin1  AP_AD0  -> R33 上拉 => 0x69 / R34 下拉 => 0x68（二选一贴片）
 *   INT1/INT2 未接主控，因此采用轮询 INT_STATUS 的方式取数。
 *
 * 驱动层不依赖 FreeRTOS 以外的模块；对外的唯一状态出口是 g_imu。
 */

/* 7 位 I2C 地址：AD0 由贴片电阻决定，初始化时两个地址都会探测。 */
#define IMU_I2C_ADDR_LOW   0x68U /* AD0 = 0 (R34 下拉) */
#define IMU_I2C_ADDR_HIGH  0x69U /* AD0 = 1 (R33 上拉) */

/* 配置量程（与 S2 已验证板卡一致），换算常量。 */
#define IMU_GYRO_FS_DPS    2000.0F
#define IMU_ACCEL_FS_G     16.0F
#define IMU_INT16_FULL     32768.0F
#define IMU_G_TO_MS2       9.80665F
#define IMU_DPS_TO_RAD     0.01745329251994329577F

typedef struct
{
    bool     valid;          /* 最近一次解算出的姿态是否有效 */
    bool     initialized;    /* 传感器探测与寄存器配置是否成功 */
    uint8_t  address;        /* 实际命中的 7 位 I2C 地址 */
    uint8_t  who_am_i;       /* WHO_AM_I 读回值，正常应为 0x47 */
    uint32_t samples;        /* 累计有效数据帧数 */
    uint32_t errors;         /* 累计 I2C / 数据异常次数 */
    uint32_t last_sample_ms; /* 最近一帧有效数据的时间戳(ms) */

    float accel[3];          /* 机体系加速度 m/s^2，X/Y/Z */
    float gyro[3];           /* 机体系角速度 rad/s，X/Y/Z */
    float temp_c;            /* 芯片内部温度 摄氏度 */
    float roll;              /* 横滚角 rad（互补滤波，重力加速度为参考） */
    float pitch;             /* 俯仰角 rad */
    float yaw_rate;          /* 偏航角速度 rad/s（无磁力计，不做航向积分） */
} imu_state_t;

extern imu_state_t g_imu; /* 由 IMU 任务独占更新，其余任务只读，便于 Keil Watch 观察 */

/* 初始化 LPI2C2、探测地址、软复位并配置量程/ODR/滤波器。成功返回 true。 */
bool IMU_Init(void);

/* 轮询 DRDY 并读取一帧数据，更新 g_imu。无新数据返回 false（不计为错误）。 */
bool IMU_Sample(void);

/* 清空状态与互补滤波历史，供断线重连或重新初始化前调用。 */
void IMU_Reset(void);

#endif /* IMU_H */
