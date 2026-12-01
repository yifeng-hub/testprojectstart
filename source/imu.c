/*
 * ICM-42688-P 驱动实现（LPI2C2，阻塞式传输）。
 *
 * 与 S2 参考工程的区别：
 *   - S2 用异步 BSP I2C + 任务通知；本工程沿用 battery_gauge 的同步风格，
 *     使用 SDK 标准 LPI2C_MasterTransferBlocking，逻辑更直观且无需中断回调。
 *   - S2 把姿态结果喂给 NN/CANFD；本工程只输出到 g_imu，业务解耦。
 *   - 增加 S2 未做的 I3C 关闭步骤（Bank1 INTF_CONFIG6），保证纯 I2C 行为。
 */
#include "imu.h"

#include <math.h>
#include <string.h>

#include "fsl_common.h"
#include "fsl_clock.h"
#include "fsl_lpi2c.h"
#include "FreeRTOS.h"
#include "task.h"

/* ---------------- 寄存器定义 ---------------- */
#define IMU_REG_WHO_AM_I           0x75U
#define IMU_REG_BANK_SEL           0x76U
#define IMU_REG_DEVICE_CONFIG      0x11U
#define IMU_REG_INT_STATUS         0x2DU
#define IMU_REG_PWR_MGMT0          0x4EU
#define IMU_REG_GYRO_CONFIG0       0x4FU
#define IMU_REG_ACCEL_CONFIG0      0x50U
#define IMU_REG_GYRO_ACCEL_CFG0    0x52U
#define IMU_REG_TEMP_DATA_X1       0x1DU /* 连续 14 字节: TEMP(2)+ACCEL(6)+GYRO(6) */
#define IMU_REG_INTF_CONFIG6       0x7CU /* Bank1 */

#define IMU_WHO_AM_I_VALUE         0x47U
#define IMU_INT_DATA_RDY           0x08U /* INT_STATUS bit3 DATA_RDY_INT */

/* ---------------- 配置常量 ---------------- */
/* 沿用 S2 已验证配置: GYRO/ACCEL ODR=100Hz(0x08), UI 滤波 0x77, 低功耗噪声模式 0x0F */
#define IMU_CFG_ODR_100HZ          0x08U
#define IMU_CFG_FILTER_UI          0x77U
#define IMU_CFG_POWER_LN           0x0FU
#define IMU_CFG_SOFT_RESET         0x01U
#define IMU_CFG_I3C_DISABLE        0x00U

#define IMU_I2C_BAUDRATE           400000U
#define IMU_NUM_CANDIDATES         2U
#define IMU_ACC_MAG_MIN            7.85F  /* 静止判据: |a| 接近 1g (m/s^2) */
#define IMU_ACC_MAG_MAX            11.77F
#define IMU_TWO_PI                 6.28318530718F
#define IMU_RAW_INVALID            (-32768) /* 0x8000: 传感器异常标志值，避免依赖 stdint 的 INT16_MIN */

imu_state_t g_imu;

static bool     s_filter_ready;
static uint32_t s_filter_last_ms;

/* ---------------- 内部工具 ---------------- */

static uint32_t imu_now_ms(void)
{
    return (uint32_t)((uint64_t)xTaskGetTickCount() * 1000U / configTICK_RATE_HZ);
}

static void imu_delay_ms(uint32_t ms)
{
    /* +1 保证至少跨过一个 tick，避免 pdMS_TO_TICKS 向下取整导致延时不足。 */
    vTaskDelay(pdMS_TO_TICKS(ms) + 1U);
}

/* 向指定 I2C 地址写一个寄存器（8 位寄存器号 + 数据）。 */
static status_t imu_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    lpi2c_master_transfer_t xfer;

    xfer.flags          = kLPI2C_TransferDefaultFlag;
    xfer.slaveAddress   = addr;
    xfer.direction      = kLPI2C_Write;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1U;
    xfer.data           = &value;
    xfer.dataSize       = 1U;

    return LPI2C_MasterTransferBlocking(LPI2C2, &xfer);
}

/* 从指定 I2C 地址连续读 length 个寄存器。 */
static status_t imu_read_regs(uint8_t addr, uint8_t reg, uint8_t *buffer, uint8_t length)
{
    lpi2c_master_transfer_t xfer;

    xfer.flags          = kLPI2C_TransferDefaultFlag;
    xfer.slaveAddress   = addr;
    xfer.direction      = kLPI2C_Read;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1U;
    xfer.data           = buffer;
    xfer.dataSize       = length;

    return LPI2C_MasterTransferBlocking(LPI2C2, &xfer);
}

/* 大端 16 位有符号数：数据寄存器 INTF_CONFIG0 保持复位值(MSB first)。 */
static int16_t imu_big_endian_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8U) | (uint16_t)p[1]);
}

/* ---------------- 姿态解算 ---------------- */

/*
 * 互补滤波：陀螺仪积分提供高频姿态，加速度计在接近静止时慢速修正漂移。
 * 坐标约定与 S2 参考工程一致（roll 绕 X、pitch 绕 Y，yaw 不做积分）。
 */
static void imu_update_attitude(float dt)
{
    const float ax = g_imu.accel[0];
    const float ay = g_imu.accel[1];
    const float az = g_imu.accel[2];
    const float gx = g_imu.gyro[0];
    const float gy = g_imu.gyro[1];
    const float gz = g_imu.gyro[2];
    const float magnitude = sqrtf(ax * ax + ay * ay + az * az);
    const bool accel_ok = (magnitude >= IMU_ACC_MAG_MIN) && (magnitude <= IMU_ACC_MAG_MAX);

    float roll  = g_imu.roll;
    float pitch = g_imu.pitch;
    const float roll_before = roll;

    if (!s_filter_ready || dt > 0.2F)
    {
        /* 首帧或长时间断流：直接用重力方向初始化姿态。 */
        if (accel_ok)
        {
            roll  = atan2f(ay, az);
            pitch = atan2f(-ax, hypotf(ay, az));
        }
        s_filter_ready = true;
    }
    else
    {
        /* 陀螺仪积分 */
        const float transverse = gy * sinf(roll_before) + gz * cosf(roll_before);
        const float cos_pitch  = cosf(pitch);
        if (fabsf(cos_pitch) > 0.1F)
        {
            roll += dt * (gx + transverse * sinf(pitch) / cos_pitch);
        }
        else
        {
            roll += dt * gx;
        }
        pitch += dt * (gy * cosf(roll_before) - gz * sinf(roll_before));

        /* 加速度计慢修正，抑制积分漂移；动态时(|a|偏离1g)不修正。 */
        if (accel_ok)
        {
            const float gain = dt / (0.5F + dt);
            roll  += gain * remainderf(atan2f(ay, az) - roll, IMU_TWO_PI);
            pitch += gain * (atan2f(-ax, hypotf(ay, az)) - pitch);
        }
    }

    g_imu.roll  = remainderf(roll, IMU_TWO_PI);
    g_imu.pitch = pitch;
}

/* ---------------- 对外接口 ---------------- */

void IMU_Reset(void)
{
    memset(&g_imu, 0, sizeof(g_imu));
    s_filter_ready    = false;
    s_filter_last_ms  = 0U;
}

bool IMU_Init(void)
{
    const uint8_t candidates[IMU_NUM_CANDIDATES] = {IMU_I2C_ADDR_HIGH, IMU_I2C_ADDR_LOW};
    lpi2c_master_config_t masterConfig;
    uint8_t id = 0U;
    uint8_t addr = 0U;
    uint8_t index;
    bool ok = true;

    IMU_Reset();

    /* LPI2C2 引脚在 pin_mux.c 已配为 P1_8(SDA)/P1_9(SCL) ALT3；
     * LPI2C_MasterInit 内部会自动开时钟门控并释放复位。
     * 注意 peripherals.c 只初始化了 LPI2C1，因此这里必须自行初始化 LPI2C2。 */
    LPI2C_MasterGetDefaultConfig(&masterConfig);
    masterConfig.baudRate_Hz = IMU_I2C_BAUDRATE;
    masterConfig.pinConfig   = kLPI2C_2PinOpenDrain;
    LPI2C_MasterInit(LPI2C2, &masterConfig, CLOCK_GetLpi2cClkFreq(2U));

    imu_delay_ms(20U); /* 等待传感器供电与 LPI2C2 稳定 */

    /* AD0 电平由贴片电阻决定，逐个探测并校验 WHO_AM_I=0x47。 */
    for (index = 0U; index < IMU_NUM_CANDIDATES; index++)
    {
        if (imu_read_regs(candidates[index], IMU_REG_WHO_AM_I, &id, 1U) != kStatus_Success)
        {
            continue;
        }
        g_imu.who_am_i = id;
        if (id == IMU_WHO_AM_I_VALUE)
        {
            addr = candidates[index];
            break;
        }
    }

    if (addr == 0U)
    {
        g_imu.errors++;
        return false;
    }
    g_imu.address = addr;

    /* ICM-42688-P 复位后 INTF_CONFIG6 默认开启 I3C；纯 I2C 应用需显式关闭。
     * 该寄存器在 Bank1，REG_BANK_SEL 在所有 Bank 均可访问。 */
    (void)imu_write_reg(addr, IMU_REG_BANK_SEL, 0x01U);
    (void)imu_write_reg(addr, IMU_REG_INTF_CONFIG6, IMU_CFG_I3C_DISABLE);
    (void)imu_write_reg(addr, IMU_REG_BANK_SEL, 0x00U);

    /* 软复位会清除全部配置，因此必须「先复位、再配置」，且复位后等 1ms 以上。 */
    if (imu_write_reg(addr, IMU_REG_DEVICE_CONFIG, IMU_CFG_SOFT_RESET) != kStatus_Success)
    {
        g_imu.errors++;
        return false;
    }
    imu_delay_ms(5U);

    /* 量程/ODR/滤波/电源：ODR=100Hz、±2000dps、±16g、UI 滤波、LN 模式+温度开。 */
    ok = ok && (imu_write_reg(addr, IMU_REG_GYRO_CONFIG0, IMU_CFG_ODR_100HZ) == kStatus_Success);
    ok = ok && (imu_write_reg(addr, IMU_REG_ACCEL_CONFIG0, IMU_CFG_ODR_100HZ) == kStatus_Success);
    ok = ok && (imu_write_reg(addr, IMU_REG_GYRO_ACCEL_CFG0, IMU_CFG_FILTER_UI) == kStatus_Success);
    ok = ok && (imu_write_reg(addr, IMU_REG_PWR_MGMT0, IMU_CFG_POWER_LN) == kStatus_Success);

    if (!ok)
    {
        g_imu.errors++;
        return false;
    }

    /* 切换到 LN 模式后 200us 内不要访问寄存器；再留时间让 ODR 稳定。 */
    imu_delay_ms(60U);

    g_imu.initialized = true;
    return true;
}

bool IMU_Sample(void)
{
    uint8_t status = 0U;
    uint8_t raw[14];
    int16_t temp, ax, ay, az, gx, gy, gz;
    uint32_t now;
    float dt;

    if (!g_imu.initialized)
    {
        return false;
    }

    /* 无硬件中断线，只能轮询数据就绪标志。 */
    if (imu_read_regs(g_imu.address, IMU_REG_INT_STATUS, &status, 1U) != kStatus_Success)
    {
        g_imu.errors++;
        return false;
    }
    if ((status & IMU_INT_DATA_RDY) == 0U)
    {
        return false; /* 无新数据，避免重复读旧值 */
    }

    if (imu_read_regs(g_imu.address, IMU_REG_TEMP_DATA_X1, raw, (uint8_t)sizeof(raw)) != kStatus_Success)
    {
        g_imu.errors++;
        return false;
    }

    temp = imu_big_endian_i16(&raw[0]);  /* 0x1D~0x1E */
    ax   = imu_big_endian_i16(&raw[2]);  /* 0x1F~0x20 */
    ay   = imu_big_endian_i16(&raw[4]);  /* 0x21~0x22 */
    az   = imu_big_endian_i16(&raw[6]);  /* 0x23~0x24 */
    gx   = imu_big_endian_i16(&raw[8]);  /* 0x25~0x26 */
    gy   = imu_big_endian_i16(&raw[10]); /* 0x27~0x28 */
    gz   = imu_big_endian_i16(&raw[12]); /* 0x29~0x2A */

    /* 0x8000 是传感器异常标志值，直接丢弃。 */
    if ((ax == IMU_RAW_INVALID) || (ay == IMU_RAW_INVALID) || (az == IMU_RAW_INVALID) ||
        (gx == IMU_RAW_INVALID) || (gy == IMU_RAW_INVALID) || (gz == IMU_RAW_INVALID))
    {
        g_imu.errors++;
        return false;
    }

    /* 物理量转换：accel -> m/s^2，gyro -> rad/s，温度按 25°C 时 0 LSB 换算。 */
    g_imu.accel[0] = (float)ax / IMU_INT16_FULL * IMU_ACCEL_FS_G * IMU_G_TO_MS2;
    g_imu.accel[1] = (float)ay / IMU_INT16_FULL * IMU_ACCEL_FS_G * IMU_G_TO_MS2;
    g_imu.accel[2] = (float)az / IMU_INT16_FULL * IMU_ACCEL_FS_G * IMU_G_TO_MS2;
    g_imu.gyro[0]  = (float)gx / IMU_INT16_FULL * IMU_GYRO_FS_DPS * IMU_DPS_TO_RAD;
    g_imu.gyro[1]  = (float)gy / IMU_INT16_FULL * IMU_GYRO_FS_DPS * IMU_DPS_TO_RAD;
    g_imu.gyro[2]  = (float)gz / IMU_INT16_FULL * IMU_GYRO_FS_DPS * IMU_DPS_TO_RAD;
    g_imu.temp_c   = 25.0F + (float)temp / 132.48F;
    g_imu.yaw_rate = g_imu.gyro[2];

    now = imu_now_ms();
    dt = s_filter_ready ? (float)(now - s_filter_last_ms) * 0.001F : 0.01F;
    if ((dt <= 0.0F) || (dt > 0.5F))
    {
        dt = 0.01F; /* 首帧或时间戳异常时用标称 100Hz 周期 */
    }
    s_filter_last_ms = now;
    imu_update_attitude(dt);

    g_imu.samples++;
    g_imu.last_sample_ms = now;
    g_imu.valid = true;
    return true;
}
