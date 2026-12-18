/*============================================================================
 * File: BSP/Drivers/I2C/Src/bsp_i2c.c
 * Description: This file implements the I2C peripheral driver and bus communication routines.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "bsp_i2c.h"

#include <stdbool.h>
#include <stddef.h>

#include "bsp_i2c_cfg.h"

/** @brief i2c初始化状态。 */
static bool s_i2c_initialized = false;

/** @brief i2c忙标志位。 */
static volatile bool s_i2c_busy = false;

/** @brief 中断传输Handle。 */
static lpi2c_master_handle_t s_i2c_master_handle;

/** @brief 当前异步事务回调完成标志位(应用层)。 */
static bsp_i2c_callback_t volatile s_i2c_user_callback = NULL;

/** @brief 当前异步事务的应用层参数。 */
static void *volatile s_i2c_user_data = NULL;

/** @brief Convert an NXP LPI2C status to a BSP result code. / 将 NXP LPI2C 状态转换为 BSP 统一返回值。 */
static int32_t i2c_convert_status(status_t status)
{
  if (status == kStatus_Success)
  {
    return BSP_I2C_OK;
  }

  if (status == kStatus_InvalidArgument)
  {
    return -(int32_t)BSP_I2C_ERR_PARAM;
  }

  if (status == kStatus_LPI2C_Busy)
  {
    return -(int32_t)BSP_I2C_ERR_BUSY;
  }

  if (status == kStatus_LPI2C_Nak)
  {
    return -(int32_t)BSP_I2C_ERR_NACK;
  }

  if ((status == kStatus_LPI2C_PinLowTimeout) ||
      (status == kStatus_LPI2C_Timeout))
  {
    return -(int32_t)BSP_I2C_ERR_TIMEOUT;
  }

  return -(int32_t)BSP_I2C_ERR_DRIVER;
}

/** @brief Validate common parameters for an asynchronous register transaction. / 校验异步寄存器事务的公共参数。 */
static int32_t i2c_validate_transfer(uint8_t device_addr,
                                     const void *data,
                                     uint16_t length,
                                     bsp_i2c_callback_t callback)
{
  /* 地址限制。 */
  if ((device_addr == 0U) || (device_addr > 0x7FU))
  {
    return -(int32_t)BSP_I2C_ERR_PARAM;
  }

  if ((data == NULL) || (length == 0U) || (callback == NULL))
  {
    return -(int32_t)BSP_I2C_ERR_PARAM;
  }

  return BSP_I2C_OK;
}

/** @brief Forward NXP transfer completion to the saved application callback. / 将 NXP 传输完成事件转发给已保存的应用回调。 */
static void i2c_master_callback(LPI2C_Type *base,
                                lpi2c_master_handle_t *handle,
                                status_t status,
                                void *user_data) //通用数据指针
{
  /* Snapshot of the callback registered for this transaction. / 本次事务注册回调的快照。 */
  bsp_i2c_callback_t callback;
  /* Snapshot of the user context paired with the registered callback. / 与注册回调关联的用户上下文快照。 */
  void *callback_user_data;
  /* BSP-normalized completion result delivered to the caller. / 传递给调用方的 BSP 统一完成结果。 */
  int32_t result;

  (void)base;
  (void)handle;
  (void)user_data;

  //保存本次应用回调
  callback = s_i2c_user_callback;
  callback_user_data = s_i2c_user_data;
  result = i2c_convert_status(status);

  //释放当前传输状态
  s_i2c_user_callback = NULL;
  s_i2c_user_data = NULL;
  s_i2c_busy = false;

  if (callback != NULL)
  {
    /* callback是函数指针变量，调用上层注册的异步完成回调。 */
    callback(result, callback_user_data);
  }
}

/** @brief Start a validated non-blocking LPI2C register transfer. / 启动经过校验的非阻塞 LPI2C 寄存器传输。 */
static int32_t i2c_start_transfer(uint8_t device_addr,
                                  uint8_t reg_addr,
                                  void *data,
                                  uint16_t length,
                                  lpi2c_direction_t direction,
                                  bsp_i2c_callback_t callback,
                                  void *user_data)
{
  /* SDK descriptor describing this register transaction. / 描述本次寄存器事务的 SDK 传输描述符。 */
  lpi2c_master_transfer_t transfer;
  /* Raw completion status returned by the NXP transfer API. / NXP 传输接口返回的原始状态。 */
  status_t status;
  /* BSP-normalized result, including any validation or start failure. / BSP 统一结果，包含校验或启动失败。 */
  int32_t result;

  if (!s_i2c_initialized)
  {
    return -(int32_t)BSP_I2C_ERR_NOT_INIT;
  }

  if (s_i2c_busy)
  {
    return -(int32_t)BSP_I2C_ERR_BUSY;
  }

  result = i2c_validate_transfer(device_addr, data, length, callback);

  if (result != BSP_I2C_OK)
  {
    return result;
  }

  transfer.flags = kLPI2C_TransferDefaultFlag;
  transfer.slaveAddress = device_addr;
  transfer.direction = direction;
  transfer.subaddress = reg_addr;
  transfer.subaddressSize = 1U;
  transfer.data = data;
  transfer.dataSize = length;

  /* 保存回调和Busy状态。 */
  s_i2c_user_callback = callback;
  s_i2c_user_data = user_data;
  s_i2c_busy = true;

  /* 非阻塞传输。*/
  status = LPI2C_MasterTransferNonBlocking(BSP_I2C_BASE,
                                           &s_i2c_master_handle,
                                           &transfer);

  if (status != kStatus_Success)
  {
    result = i2c_convert_status(status);
    s_i2c_user_callback = NULL;
    s_i2c_user_data = NULL;
    s_i2c_busy = false;
    return result;
  }

  return BSP_I2C_OK;
}

/** @brief Initialize LPI2C as the configured interrupt-driven master. / 按配置将 LPI2C 初始化为中断驱动主机。 */
int32_t bsp_i2c_init(void)
{
  /*主机设置和源时钟设置*/
  /* Master-mode timing and pin configuration passed to the SDK. / 传递给 SDK 的主机时序和引脚配置。 */
  lpi2c_master_config_t master_config;
  /* Clock rate supplied to the LPI2C master initialization routine. / 传给 LPI2C 主机初始化例程的时钟频率。 */
  uint32_t source_clock_hz;

  if (s_i2c_initialized)
  {
    return BSP_I2C_OK;
  }

  source_clock_hz = BSP_I2C_CLOCK_FREQ_HZ;

  if ((source_clock_hz == 0U) ||
      (BSP_I2C_BAUD_RATE_HZ == 0U) ||
      (BSP_I2C_BAUD_RATE_HZ > source_clock_hz))
  {
    return -(int32_t)BSP_I2C_ERR_PARAM;
  }

  LPI2C_MasterGetDefaultConfig(&master_config);
  master_config.baudRate_Hz = BSP_I2C_BAUD_RATE_HZ;
  master_config.pinConfig = kLPI2C_2PinOpenDrain;
  master_config.pinLowTimeout_ns = BSP_I2C_PIN_LOW_TIMEOUT_NS;

  (void)DisableIRQ(BSP_I2C_IRQn);
  (void)IRQ_ClearPendingIRQ(BSP_I2C_IRQn);

  /*NXPi2c主机模式初始化*/
  LPI2C_MasterInit(BSP_I2C_BASE, &master_config, source_clock_hz);

  if ((BSP_I2C_BASE->MCR & LPI2C_MCR_MEN_MASK) == 0U)
  {
    LPI2C_MasterDeinit(BSP_I2C_BASE);
    return -(int32_t)BSP_I2C_ERR_DRIVER;
  }

  /*中断传输建立*/
  LPI2C_MasterTransferCreateHandle(BSP_I2C_BASE,
                                   &s_i2c_master_handle,
                                   i2c_master_callback,
                                   NULL);

  s_i2c_user_callback = NULL;
  s_i2c_user_data = NULL;
  s_i2c_busy = false;
  s_i2c_initialized = true;

  return BSP_I2C_OK;
}

/** @brief Start a non-blocking read from an 8-bit device register. / 启动从 8 位设备寄存器读取数据的非阻塞传输。 */
int32_t bsp_i2c_read_reg_async(uint8_t device_addr,
                               uint8_t reg_addr,
                               uint8_t *data,
                               uint16_t length,
                               bsp_i2c_callback_t callback,
                               void *user_data)
{
  return i2c_start_transfer(device_addr,
                            reg_addr,
                            data,
                            length,
                            kLPI2C_Read,
                            callback,
                            user_data);
}

/** @brief Start a non-blocking write beginning at an 8-bit device register. / 启动从 8 位设备寄存器开始写入的非阻塞传输。 */
int32_t bsp_i2c_write_reg_async(uint8_t device_addr,
                                uint8_t reg_addr,
                                const uint8_t *data,
                                uint16_t length,
                                bsp_i2c_callback_t callback,
                                void *user_data)
{
  return i2c_start_transfer(device_addr,
                            reg_addr,
                            (void *)data,
                            length,
                            kLPI2C_Write,
                            callback,
                            user_data);
}

/** @brief Abort the active asynchronous transfer and clear its saved callback. / 中止当前异步传输并清除保存的回调信息。 */
int32_t bsp_i2c_abort(void)
{
  if (!s_i2c_initialized)
  {
    return -(int32_t)BSP_I2C_ERR_NOT_INIT;
  }

  if (!s_i2c_busy)
  {
    return BSP_I2C_OK;
  }

  (void)DisableIRQ(BSP_I2C_IRQn);
  LPI2C_MasterTransferAbort(BSP_I2C_BASE, &s_i2c_master_handle);
  (void)IRQ_ClearPendingIRQ(BSP_I2C_IRQn);

  s_i2c_user_callback = NULL;
  s_i2c_user_data = NULL;
  s_i2c_busy = false;

  (void)EnableIRQ(BSP_I2C_IRQn);

  return BSP_I2C_OK;
}
