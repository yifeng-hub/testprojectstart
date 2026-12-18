/*============================================================================
 * File: BSP/Drivers/I2C/Inc/bsp_i2c.h
 * Description: This file implements the I2C peripheral driver and bus communication routines.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>

/** @brief I2C操作成功。 */
#define BSP_I2C_OK (0)

/** @brief I2C BSP错误码；接口失败时返回对应枚举值的负数。 */
typedef enum
{
  BSP_I2C_ERR_PARAM = 1,    /**< 地址、缓冲区、长度或回调不合法。 */
  BSP_I2C_ERR_NOT_INIT = 2, /**< I2C BSP尚未初始化。 */
  BSP_I2C_ERR_BUSY = 3,     /**< LPI2C当前存在未完成的事务。 */
  BSP_I2C_ERR_NACK = 4,     /**< 目标器件没有应答。 */
  BSP_I2C_ERR_TIMEOUT = 5,  /**< SDA或SCL拉低超时。 */
  BSP_I2C_ERR_DRIVER = 6    /**< 仲裁丢失、FIFO错误或其他底层错误。 */
} bsp_i2c_error_t;

/**
 * @brief I2C asynchronous transfer completion callback. / I2C 异步传输完成回调。
 * @param result BSP_I2C_OK表示传输完成；负数表示传输错误。
 * @param user_data 启动传输时传入的用户参数，允许为NULL。
 * @note 回调运行在LPI2C中断上下文。
 */
typedef void (*bsp_i2c_callback_t)(int32_t result, void *user_data);

/** @brief Initialize LPI2C master, fixed bus settings, and interrupt handle. / 初始化 LPI2C 主机、固定通信参数和中断传输句柄。 */
int32_t bsp_i2c_init(void);

/**
 * @brief Asynchronously read consecutive bytes starting at an 8-bit register. / 从 8 位寄存器地址开始异步连续读取数据。
 * @param device_addr 7-bit I2C target address. / 7 位 I2C 目标地址。
 * @param reg_addr Initial 8-bit register address. / 起始 8 位寄存器地址。
 * @param data Destination buffer. / 接收数据的目标缓冲区。
 * @param length Number of bytes to read. / 读取字节数。
 * @param callback Transfer completion callback. / 传输完成回调。
 * @param user_data Opaque callback context. / 回调的用户上下文。
 * @note 成功返回传输启动，callback通知传输结果。
 */
int32_t bsp_i2c_read_reg_async(uint8_t device_addr,
                               uint8_t reg_addr,
                               uint8_t *data,
                               uint16_t length,
                               bsp_i2c_callback_t callback,
                               void *user_data);

/**
 * @brief Asynchronously write consecutive bytes starting at an 8-bit register. / 从 8 位寄存器地址开始异步连续写入数据。
 * @param device_addr 7-bit I2C target address. / 7 位 I2C 目标地址。
 * @param reg_addr Initial 8-bit register address. / 起始 8 位寄存器地址。
 * @param data Source bytes to write. / 待写入的数据。
 * @param length Number of bytes to write. / 写入字节数。
 * @param callback Transfer completion callback. / 传输完成回调。
 * @param user_data Opaque callback context. / 回调的用户上下文。
 * @note 成功返回传输启动，callback通知传输结果。
 */
int32_t bsp_i2c_write_reg_async(uint8_t device_addr,
                                uint8_t reg_addr,
                                const uint8_t *data,
                                uint16_t length,
                                bsp_i2c_callback_t callback,
                                void *user_data);

/**
 * @brief Abort the current asynchronous transaction and restore the BSP idle state. / 中止当前异步事务并恢复 BSP 空闲状态。
 * @note 主动中止不会调用本次事务保存的应用层回调。
 */
int32_t bsp_i2c_abort(void);

#endif /* BSP_I2C_H */
