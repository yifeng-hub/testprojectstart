/*============================================================================
 * File: BSP/Drivers/SPI/Src/bsp_spi.c
 * Description: This file implements the SPI peripheral driver and communication data transfer routines.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "bsp_spi.h"

#include <stdbool.h>
#include <stddef.h>

#include "bsp_spi_cfg.h"

/** @brief True after LPSPI1 has been successfully initialized. / 标记 LPSPI1 是否已成功初始化。 */
static bool s_spi_initialized = false;

/** @brief True while a synchronous or asynchronous transfer is active. / 标记同步或异步传输是否正在进行。 */
static volatile bool s_spi_busy = false;

/** @brief Distinguishes an active asynchronous transaction from a synchronous one. / 标记当前 Busy 事务是否为异步事务。 */
static volatile bool s_spi_async_active = false;

/** @brief Records whether the asynchronous transfer has an RX buffer. / 记录异步传输是否配置了接收缓冲区。 */
static volatile bool s_spi_async_has_rx = false;

/** @brief NXP SDK handle for interrupt-driven master transfers. / NXP SDK 中断驱动主机传输句柄。 */
static lpspi_master_handle_t s_spi_master_handle;

/** @brief Application completion callback for the current async transfer. / 当前异步传输的应用层完成回调。 */
static bsp_spi_callback_t s_spi_user_callback = NULL;

/** @brief User context saved for the current asynchronous transfer. / 当前异步传输保存的用户上下文。 */
static void *s_spi_user_data = NULL;

/**
 * @brief Convert an NXP SDK status to an SPI BSP result code. / 将 NXP SDK 状态码转换为 SPI BSP 错误码。
 *
 * @param status NXP LPSPI接口返回的状态码。
 *
 * @retval BSP_SPI_OK 底层操作成功。
 * @retval -BSP_SPI_ERR_PARAM 底层检测到参数不合法。
 * @retval -BSP_SPI_ERR_BUSY 底层Handle或LPSPI硬件仍处于忙状态。
 * @retval -BSP_SPI_ERR_DRIVER 底层报告超时或其他错误。
 */
static int32_t spi_convert_status(status_t status)
{
  /* kStatus_Success表示本次底层操作成功。 */
  if (status == kStatus_Success)
  {
    return BSP_SPI_OK;
  }

  /* SDK参数错误继续向上层归一化为BSP参数错误。 */
  if (status == kStatus_InvalidArgument)
  {
    return -(int32_t)BSP_SPI_ERR_PARAM;
  }

  /* 底层Handle或硬件忙统一返回BSP专用Busy错误。 */
  if (status == kStatus_LPSPI_Busy)
  {
    return -(int32_t)BSP_SPI_ERR_BUSY;
  }

  /* Timeout以及其他LPSPI错误统一归入底层驱动错误。 */
  return -(int32_t)BSP_SPI_ERR_DRIVER;
}

/**
 * @brief Validate buffer, length, and callback requirements for an SPI transfer. / 校验 SPI 传输的缓冲区、长度和回调要求。
 *
 * @param tx_data 发送缓冲区，允许为NULL。
 * @param rx_data 接收缓冲区，允许为NULL。
 * @param length 传输字节数。
 * @param callback 异步接口使用的回调；同步接口传入NULL。
 * @param callback_required 是否要求callback不能为空。
 *
 * @retval BSP_SPI_OK 参数合法。
 * @retval -BSP_SPI_ERR_PARAM 参数不合法。
 */
static int32_t spi_validate_transfer(const uint8_t *tx_data,
                                     uint8_t *rx_data,
                                     uint32_t length,
                                     bsp_spi_callback_t callback,
                                     bool callback_required)
{
  /* 传输字节长度为0。 */
  if (length == 0U)
  {
    return -(int32_t)BSP_SPI_ERR_PARAM;
  }

  /* 发送和接收指针同时为空时。 */
  if ((tx_data == NULL) && (rx_data == NULL))
  {
    return -(int32_t)BSP_SPI_ERR_PARAM;
  }

  /* 接收、发送缓冲区无效或同址。 */
  if ((tx_data != NULL) && (rx_data != NULL) && (tx_data == rx_data))
  {
    return -(int32_t)BSP_SPI_ERR_PARAM;
  }

  /* 异步接口必须提供完成回调，保证应用层可以得到结束通知。 */
  if (callback_required && (callback == NULL))
  {
    return -(int32_t)BSP_SPI_ERR_PARAM;
  }

  return BSP_SPI_OK;
}

/**
 * @brief Wait until PCS is released and the LPSPI module is idle. / 等待 PCS 释放且 LPSPI 模块进入空闲状态。
 *
 * NXP驱动在存在接收缓冲区时，RX FIFO读完后即可进入完成回调，但此时PCS
 * 未释放不能进行下一次传输，BSP在向应用层报告完成前增加一次有界确认。
 *
 * @param wait_transfer_complete true表示先等待Transfer Complete标志；
 *                               false表示该标志已由NXP驱动处理。
 *
 * @retval BSP_SPI_OK LPSPI已经完成硬件确认。
 * @retval -BSP_SPI_ERR_DRIVER 等待超过限定次数。
 */
static int32_t spi_wait_hardware_idle(bool wait_transfer_complete)
{
  /* Bounded polling counter for peripheral completion flags. / 轮询外设完成标志时使用的有界计数器。 */
  uint32_t wait_count;

  /* 带接收缓冲区时，先等待最后一个数据帧真正完成。 */
  if (wait_transfer_complete)
  {
    wait_count = BSP_SPI_COMPLETE_WAIT_COUNT;

    while ((LPSPI_GetStatusFlags(BSP_SPI_BASE) &
            (uint32_t)kLPSPI_TransferCompleteFlag) == 0U)
    {
      if (wait_count == 0U)
      {
        return -(int32_t)BSP_SPI_ERR_DRIVER;
      }

      wait_count--;
    }
  }

  /* 确认LPSPI内部状态机已经结束，PCS0也已完成释放。 */
  wait_count = BSP_SPI_COMPLETE_WAIT_COUNT;

  while ((LPSPI_GetStatusFlags(BSP_SPI_BASE) &
          (uint32_t)kLPSPI_ModuleBusyFlag) != 0U)
  {
    if (wait_count == 0U)
    {
      return -(int32_t)BSP_SPI_ERR_DRIVER;
    }

    wait_count--;
  }

  /* 在硬件已经空闲后统一清除。 */
  if ((LPSPI_GetStatusFlags(BSP_SPI_BASE) &
       (uint32_t)kLPSPI_TransferCompleteFlag) != 0U)
  {
    LPSPI_ClearStatusFlags(BSP_SPI_BASE,
                           (uint32_t)kLPSPI_TransferCompleteFlag);
  }

  return BSP_SPI_OK;
}

/**
 * @brief Handle completion of an NXP LPSPI asynchronous transfer. / 处理 NXP LPSPI 异步传输完成事件。
 *
 * 本函数运行在LPSPI1中断上下文中。它先完成硬件确认。
 * 再调用应用层回调，确保应用层收到通知时接收缓冲区已经可以安全处理。
 */
static void spi_master_callback(LPSPI_Type *base,
                                lpspi_master_handle_t *handle,
                                status_t status,
                                void *user_data)
{
  /* Saved application callback copied before transaction state is cleared. / 清理事务状态前暂存的应用回调。 */
  bsp_spi_callback_t callback;
  /* User context associated with the saved application callback. / 与暂存应用回调关联的用户上下文。 */
  void *callback_user_data;
  /* BSP-normalized result to deliver after hardware cleanup. / 硬件收尾后传递的 BSP 统一结果。 */
  int32_t result;
  /* Whether callback processing must poll the final RX transfer-complete flag. / 标记回调是否需要轮询最终接收完成标志。 */
  bool wait_transfer_complete;

  (void)base;
  (void)handle;
  (void)user_data;

  /* 在清除全局记录前保存应用层回调及其参数。 */
  callback = s_spi_user_callback;
  callback_user_data = s_spi_user_data;

  /* 记录发送事务处理完成标志。 */
  wait_transfer_complete = s_spi_async_has_rx;

  /* NXP状态转换为BSP错误码。 */
  result = spi_convert_status(status);

  /* 确认硬件收尾。 */
  if (result == BSP_SPI_OK)
  {
    result = spi_wait_hardware_idle(wait_transfer_complete);
  }

  /* 清除本次事务保存的信息，避免下一笔传输误用旧回调。 */
  s_spi_user_callback = NULL;
  s_spi_user_data = NULL;
  s_spi_async_has_rx = false;
  s_spi_async_active = false;

  /* 最后释放Busy，应用层收到完成通知时BSP状态已经一致。 */
  s_spi_busy = false;

  if (callback != NULL)
  {
    callback(result, callback_user_data);
  }
}

/** @brief Initialize LPSPI1 and create its asynchronous transfer handle. / 初始化 LPSPI1 并创建异步传输句柄。 */
int32_t bsp_spi_init(void)
{
  /* SPI master settings assembled from the fixed BSP configuration. / 根据 BSP 固定配置生成的 SPI 主机设置。 */
  lpspi_master_config_t master_config;
  /* Input clock supplied to LPSPI initialization. / 传给 LPSPI 初始化函数的输入时钟。 */
  uint32_t source_clock_hz;

  /* 重复初始化不重新配置正在使用的LPSPI1。 */
  if (s_spi_initialized)
  {
    return BSP_SPI_OK;
  }

  source_clock_hz = BSP_SPI_CLOCK_FREQ_HZ;

  /* 无时钟、零波特率或目标波特率超过输入时钟。 */
  if ((source_clock_hz == 0U) ||
      (BSP_SPI_BAUD_RATE_HZ == 0U) ||
      (BSP_SPI_BAUD_RATE_HZ > source_clock_hz))
  {
    return -(int32_t)BSP_SPI_ERR_PARAM;
  }

  /* 带入默认值，确保具有合法初始状态。 */
  LPSPI_MasterGetDefaultConfig(&master_config);

  /* 500 kbit/s通信速率。 */
  master_config.baudRate = BSP_SPI_BAUD_RATE_HZ;

  /* 一个SPI数据帧固定为8位，上层length按字节计数。 */
  master_config.bitsPerFrame = BSP_SPI_BITS_PER_FRAME;

  /* CPOL=0且CPHA=0，构成SPI Mode 0。 */
  master_config.cpol = BSP_SPI_CLOCK_POLARITY;
  master_config.cpha = BSP_SPI_CLOCK_PHASE;

  /* 最高有效位开始移出。 */
  master_config.direction = BSP_SPI_SHIFT_DIRECTION;

  /* 选接口J2上的LPSPI1_PCS0，并设置为低电平有效。 */
  master_config.whichPcs = BSP_SPI_INIT_PCS;
  master_config.pcsActiveHighOrLow = BSP_SPI_PCS_POLARITY;

  /* SDI作为输入，SDO作为输出。 */
  master_config.pinCfg = kLPSPI_SdiInSdoOut;

  /* PCS释放时保留最后一个数据输出状态。 */
  master_config.dataOutConfig = kLpspiDataOutRetained;

  /* 无额外延迟采样输入数据。 */
  master_config.enableInputDelay = false;

#if !(defined(FSL_FEATURE_LPSPI_HAS_NO_PCSCFG) && FSL_FEATURE_LPSPI_HAS_NO_PCSCFG)
  /* 设置PCS0作为普通片选信号。 */
  master_config.pcsFunc = kLPSPI_PcsAsCs;
#endif

  /* 三项延时均设置为半个SCK周期。 */
  master_config.pcsToSckDelayInNanoSec = BSP_SPI_SIGNAL_DELAY_NS;
  master_config.lastSckToPcsDelayInNanoSec = BSP_SPI_SIGNAL_DELAY_NS;
  master_config.betweenTransferDelayInNanoSec = BSP_SPI_SIGNAL_DELAY_NS;

  /* 初始化前关闭并清除LPSPI1 NVIC状态，避免旧的Pending中断进入新Handle。 */
  (void)DisableIRQ(LPSPI1_IRQn);
  (void)IRQ_ClearPendingIRQ(LPSPI1_IRQn);

  /* NXP初始化接口内部完成时钟门控、FIFO、波特率和TCR配置。 */
  LPSPI_MasterInit(BSP_SPI_BASE, &master_config, source_clock_hz);

  /* 只接收时tx_data为NULL，底层将持续发送该Dummy字节产生SCK。 */
  LPSPI_SetDummyData(BSP_SPI_BASE, BSP_SPI_DUMMY_DATA);

  /*
   * MasterInit()没有返回值，通过模块使能位做一次结果确认。
   * MEN未置位说明外设没有进入工作状态，不能把BSP标记为已初始化。
   */
  if ((BSP_SPI_BASE->CR & LPSPI_CR_MEN_MASK) == 0U)
  {
    LPSPI_Deinit(BSP_SPI_BASE);
    return -(int32_t)BSP_SPI_ERR_DRIVER;
  }

  /* 创建一次静态异步Handle，并将完成通知接入BSP内部回调。 */
  LPSPI_MasterTransferCreateHandle(BSP_SPI_BASE,
                                   &s_spi_master_handle,
                                   spi_master_callback,
                                   NULL);

  /* 初始化完成时清理所有事务状态。 */
  s_spi_user_callback = NULL;
  s_spi_user_data = NULL;
  s_spi_async_has_rx = false;
  s_spi_async_active = false;
  s_spi_busy = false;

  /* 所有固定参数、Handle和硬件检查均通过后，再更新初始化状态。 */
  s_spi_initialized = true;

  return BSP_SPI_OK;
}

/** @brief Deinitialize idle LPSPI1 and clear BSP transfer state. / 反初始化空闲的 LPSPI1 并清除 BSP 传输状态。 */
int32_t bsp_spi_deinit(void)
{
  /* 未初始化时不访问LPSPI寄存器，向调用者返回明确状态。 */
  if (!s_spi_initialized)
  {
    return -(int32_t)BSP_SPI_ERR_NOT_INIT;
  }

  /* 传输过程中不能关闭外设，防止破坏缓冲区和中断Handle状态。 */
  if (s_spi_busy)
  {
    return -(int32_t)BSP_SPI_ERR_BUSY;
  }

  /* 关闭并清除LPSPI1 NVIC状态，避免反初始化后的残留中断。 */
  (void)DisableIRQ(LPSPI1_IRQn);
  (void)IRQ_ClearPendingIRQ(LPSPI1_IRQn);

  /* SDK接口复位模块并关闭由驱动管理的LPSPI1外设时钟门。 */
  LPSPI_Deinit(BSP_SPI_BASE);

  /* 硬件关闭完成后清除软件状态。 */
  s_spi_user_callback = NULL;
  s_spi_user_data = NULL;
  s_spi_async_has_rx = false;
  s_spi_async_active = false;
  s_spi_busy = false;
  s_spi_initialized = false;

  return BSP_SPI_OK;
}

/**
 * @brief Perform a blocking SPI transfer. / 执行阻塞式 SPI 传输。
 * @param tx_data Optional transmit buffer. / 可选发送缓冲区。
 * @param rx_data Optional receive buffer. / 可选接收缓冲区。
 * @param length Number of bytes to transfer. / 传输字节数。
 */
int32_t bsp_spi_transfer(const uint8_t *tx_data,
                         uint8_t *rx_data,
                         uint32_t length)
{
  /* SDK descriptor for the blocking transaction. / 阻塞事务使用的 SDK 传输描述符。 */
  lpspi_transfer_t transfer;
  /* Raw status returned by the blocking NXP driver call. / NXP 阻塞传输调用返回的原始状态。 */
  status_t status;
  /* Normalized BSP result after transfer and idle checks. / 传输及空闲检查后的 BSP 统一结果。 */
  int32_t result;

  /* 未初始化时启动传输。 */
  if (!s_spi_initialized)
  {
    return -(int32_t)BSP_SPI_ERR_NOT_INIT;
  }

  /* 异步事务未完成时。 */
  if (s_spi_busy)
  {
    return -(int32_t)BSP_SPI_ERR_BUSY;
  }

  /* 同步接口不回调，其余缓冲区和长度规则与异步接口一致。 */
  result = spi_validate_transfer(tx_data,
                                 rx_data,
                                 length,
                                 NULL,
                                 false);

  if (result != BSP_SPI_OK)
  {
    return result;
  }

  /* txData为NULL时SDK发送0xFF Dummy；rxData为NULL时底层屏蔽接收。 */
  transfer.txData = tx_data;
  transfer.rxData = rx_data;
  transfer.dataSize = (size_t)length;

  /* Continuous保证一次多字节事务期间PCS0持续为有效低电平。 */
  transfer.configFlags = BSP_SPI_TRANSFER_FLAGS;

  /* 同步和异步共用一个Busy状态。 */
  s_spi_async_active = false;
  s_spi_busy = true;

  /* 阻塞接口等待本次数据搬运完成后才返回。 */
  status = LPSPI_MasterTransferBlocking(BSP_SPI_BASE, &transfer);

  result = spi_convert_status(status);

  if (result == BSP_SPI_OK)
  {
    /* 等待硬件确认。 */
    result = spi_wait_hardware_idle(rx_data != NULL);
  }

  /* 释放BSP Busy状态。 */
  s_spi_busy = false;

  return result;
}

/**
 * @brief Start an interrupt-driven, non-blocking SPI transfer. / 启动中断驱动的非阻塞 SPI 传输。
 * @param tx_data Optional transmit buffer. / 可选发送缓冲区。
 * @param rx_data Optional receive buffer. / 可选接收缓冲区。
 * @param length Number of bytes to transfer. / 传输字节数。
 * @param callback Completion callback. / 传输完成回调。
 * @param user_data Opaque value returned to the callback. / 传回回调的用户上下文。
 */
int32_t bsp_spi_transfer_async(const uint8_t *tx_data,
                               uint8_t *rx_data,
                               uint32_t length,
                               bsp_spi_callback_t callback,
                               void *user_data)
{
  /* SDK descriptor for the non-blocking transaction. / 非阻塞事务使用的 SDK 传输描述符。 */
  lpspi_transfer_t transfer;
  /* Raw result of attempting to start the asynchronous transfer. / 尝试启动异步传输时返回的原始状态。 */
  status_t status;
  /* BSP-normalized transfer-start result. / BSP 统一后的传输启动结果。 */
  int32_t result;
  /* Result of resetting and reinitializing after a start failure. / 启动失败后复位并重新初始化的结果。 */
  int32_t recovery_result;

  /* 未初始化时启动传输。 */
  if (!s_spi_initialized)
  {
    return -(int32_t)BSP_SPI_ERR_NOT_INIT;
  }

  /* SPI传输忙。 */
  if (s_spi_busy)
  {
    return -(int32_t)BSP_SPI_ERR_BUSY;
  }

  /* 异步接口要求有效回调，并复用同步接口的缓冲区和长度规则。 */
  result = spi_validate_transfer(tx_data,
                                 rx_data,
                                 length,
                                 callback,
                                 true);

  if (result != BSP_SPI_OK)
  {
    return result;
  }

  /* txData为NULL时SDK发送0xFF Dummy；rxData为NULL时底层屏蔽接收。 */
  transfer.txData = tx_data;
  transfer.rxData = rx_data;
  transfer.dataSize = (size_t)length;

  /* Continuous保证一次多字节事务期间PCS0持续为有效低电平。 */
  transfer.configFlags = BSP_SPI_TRANSFER_FLAGS;

  /* 启动底层传输前保存回调并置Busy。*/
  s_spi_user_callback = callback;
  s_spi_user_data = user_data;
  s_spi_async_has_rx = (rx_data != NULL);
  s_spi_async_active = true;
  s_spi_busy = true;

  /* 启动中断传输；接口成功时会立即返回，后续数据由LPSPI1 IRQ处理。 */
  status = LPSPI_MasterTransferNonBlocking(BSP_SPI_BASE,
                                           &s_spi_master_handle,
                                           &transfer);

  if (status != kStatus_Success)
  {
    /* 保存原始启动错误，恢复LPSPI后仍把本次启动失败返回给调用者。 */
    result = spi_convert_status(status);

    recovery_result = bsp_spi_abort();

    if (recovery_result != BSP_SPI_OK)
    {
      return recovery_result;
    }

    return result;
  }

  /* 成功表示异步事务已经启动，最终结果由完成回调通知应用层。 */
  return BSP_SPI_OK;
}

/** @brief Abort an asynchronous transfer and restore the LPSPI1 configuration. / 中止异步传输并恢复 LPSPI1 配置。 */
int32_t bsp_spi_abort(void)
{
  /* 未初始化时。 */
  if (!s_spi_initialized)
  {
    return -(int32_t)BSP_SPI_ERR_NOT_INIT;
  }

  /* 当前没有传输时直接返回成功。 */
  if (!s_spi_busy)
  {
    return BSP_SPI_OK;
  }

  /* Abort只服务异步事务，不能从其他上下文打断正在执行的阻塞接口。 */
  if (!s_spi_async_active)
  {
    return -(int32_t)BSP_SPI_ERR_BUSY;
  }

  /* 先关闭NVIC入口，避免Abort清理过程中再次进入LPSPI1中断。 */
  (void)DisableIRQ(LPSPI1_IRQn);

  /* NXP Abort会关闭传输中断、清空Handle计数并复位LPSPI寄存器。 */
  LPSPI_MasterTransferAbort(BSP_SPI_BASE, &s_spi_master_handle);

  /* 清除Abort前已经挂起但尚未执行的LPSPI1中断。 */
  (void)IRQ_ClearPendingIRQ(LPSPI1_IRQn);

  /* 主动中止不调用应用层完成回调，直接清除本次事务状态。 */
  s_spi_user_callback = NULL;
  s_spi_user_data = NULL;
  s_spi_async_has_rx = false;
  s_spi_async_active = false;
  s_spi_busy = false;

  s_spi_initialized = false;

  return bsp_spi_init();
}
