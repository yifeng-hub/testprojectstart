#include <stddef.h>

#include "FreeRTOS.h"
#include "task.h"
#include "bsp_i2c.h"
#include "bsp_i2c_cfg.h"
#include "bsp_icm42688.h"

enum
{
    ICM42688_ADDRESS = 0x69U,
    ICM42688_REG_DEVICE_CONFIG = 0x11U,
    ICM42688_REG_ACCEL_X_HIGH = 0x1FU,
    ICM42688_REG_INT_STATUS = 0x2DU,
    ICM42688_REG_PWR_MGMT0 = 0x4EU,
    ICM42688_REG_GYRO_CONFIG0 = 0x4FU,
    ICM42688_REG_ACCEL_CONFIG0 = 0x50U,
    ICM42688_REG_GYRO_ACCEL_CONFIG0 = 0x52U,
    ICM42688_REG_WHO_AM_I = 0x75U,
    ICM42688_DEVICE_ID = 0x47U,
    ICM42688_SOFT_RESET = (1U << 0U),
    ICM42688_DATA_READY = (1U << 3U),
    ICM42688_GYRO_LOW_NOISE = (3U << 2U),
    ICM42688_ACCEL_LOW_NOISE = (3U << 0U),
    ICM42688_ODR_100_HZ = 8U,
    ICM42688_ACCEL_FS_16_G = (0U << 5U),
    ICM42688_GYRO_FS_2000_DPS = (0U << 5U),
    ICM42688_UI_BW_10_HZ = 7U,
    ICM42688_ACCEL_UI_BW_SHIFT = 4U,
    ICM42688_WORD_BYTES = 2U,
    ICM42688_AXIS_BYTES = ICM42688_AXES * ICM42688_WORD_BYTES,
    ICM42688_SAMPLE_BYTES = 2U * ICM42688_AXIS_BYTES,
    ICM42688_TRANSFER_TIMEOUT_MS = 15U,
    ICM42688_POWER_SETTLE_MS = 20U,
    ICM42688_RESET_SETTLE_MS = 5U,
    ICM42688_GYRO_SETTLE_MS = 60U,
    ICM42688_TRANSFER_OK = 1U
};

static void transfer_complete(int32_t result, void *user_data)
{
    BaseType_t ready = pdFALSE;
    const uint32_t status = (result == BSP_I2C_OK) ? ICM42688_TRANSFER_OK : 0U;

    (void)xTaskNotifyFromISR((TaskHandle_t)user_data, status,
                             eSetValueWithOverwrite, &ready);
    portYIELD_FROM_ISR(ready);
}

static bool wait_transfer(int32_t started)
{
    uint32_t result;

    if (started != BSP_I2C_OK)
    {
        return false;
    }
    if (xTaskNotifyWait(0U, 0U, &result, pdMS_TO_TICKS(ICM42688_TRANSFER_TIMEOUT_MS)) != pdTRUE)
    {
        (void)bsp_i2c_abort();
        return false;
    }
    return result == ICM42688_TRANSFER_OK;
}

static bool read_registers(uint8_t reg, uint8_t *data, uint16_t length)
{
    (void)xTaskNotifyStateClear(NULL);
    return wait_transfer(bsp_i2c_read_reg_async(ICM42688_ADDRESS, reg, data, length,
                                                transfer_complete, xTaskGetCurrentTaskHandle()));
}

static bool write_register(uint8_t reg, uint8_t value)
{
    (void)xTaskNotifyStateClear(NULL);
    return wait_transfer(bsp_i2c_write_reg_async(ICM42688_ADDRESS, reg, &value, 1U,
                                                 transfer_complete, xTaskGetCurrentTaskHandle()));
}

static int16_t decode_word(const uint8_t *bytes)
{
    const uint16_t word = (uint16_t)(((uint16_t)bytes[0] << 8U) | bytes[1]);
    const int32_t signed_word = (word <= INT16_MAX) ? (int32_t)word :
                                (int32_t)word - ((int32_t)UINT16_MAX + 1);

    return (int16_t)signed_word;
}

bool ICM42688_Init(void)
{
    uint8_t device_id;

    NVIC_SetPriority(BSP_I2C_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 1U);
    if (bsp_i2c_init() != BSP_I2C_OK)
    {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(ICM42688_POWER_SETTLE_MS) + 1U);
    if (!read_registers(ICM42688_REG_WHO_AM_I, &device_id, 1U) ||
        (device_id != ICM42688_DEVICE_ID) ||
        !write_register(ICM42688_REG_DEVICE_CONFIG, ICM42688_SOFT_RESET))
    {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(ICM42688_RESET_SETTLE_MS) + 1U);
    if (!write_register(ICM42688_REG_GYRO_CONFIG0, ICM42688_GYRO_FS_2000_DPS | ICM42688_ODR_100_HZ) ||
        !write_register(ICM42688_REG_ACCEL_CONFIG0, ICM42688_ACCEL_FS_16_G | ICM42688_ODR_100_HZ) ||
        !write_register(ICM42688_REG_GYRO_ACCEL_CONFIG0,
                        (ICM42688_UI_BW_10_HZ << ICM42688_ACCEL_UI_BW_SHIFT) | ICM42688_UI_BW_10_HZ) ||
        !write_register(ICM42688_REG_PWR_MGMT0, ICM42688_GYRO_LOW_NOISE | ICM42688_ACCEL_LOW_NOISE))
    {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(ICM42688_GYRO_SETTLE_MS) + 1U);
    return true;
}

bool ICM42688_ReadSample(icm42688_sample_t *sample)
{
    uint8_t status;
    uint8_t data[ICM42688_SAMPLE_BYTES];

    if (!read_registers(ICM42688_REG_INT_STATUS, &status, 1U) ||
        ((status & ICM42688_DATA_READY) == 0U) ||
        !read_registers(ICM42688_REG_ACCEL_X_HIGH, data, sizeof(data)))
    {
        return false;
    }

    for (uint8_t axis = 0U; axis < ICM42688_AXES; ++axis)
    {
        const uint8_t offset = (uint8_t)(axis * ICM42688_WORD_BYTES);

        sample->accel[axis] = decode_word(&data[offset]);
        sample->gyro[axis] = decode_word(&data[ICM42688_AXIS_BYTES + offset]);
        if ((sample->accel[axis] == INT16_MIN) || (sample->gyro[axis] == INT16_MIN))
        {
            return false;
        }
    }
    return true;
}
