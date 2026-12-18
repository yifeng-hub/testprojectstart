/*============================================================================
 * File: BSP/Drivers/WDOG/Src/bsp_wdog.c
 * Description: This file implements the watchdog driver and supervision/reset logic.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "bsp_wdog.h"

#include <stddef.h>

#include "bsp_wdog_cfg.h"

/** @brief Records whether WWDT0 has been initialized by this BSP. / 记录 WWDT0 是否已由本 BSP 初始化。 */
static bool s_wdog_initialized = false;

/**
 * @brief 根据实际WWDT输入时钟计算超时寄存器计数值。
 * @brief Calculate the watchdog timeout register count from its actual input clock.
 *
 * WWDT计数器使用输入时钟四分频后的时钟递减，因此换算关系为：
 * timeout_count = clock_hz * timeout_ms / (4 * 1000)。
 * 中间计算使用64位整数，避免时钟频率与毫秒数相乘时发生32位溢出。
 *
 * @param clock_hz WWDT0实际输入时钟，单位Hz。
 * @param timeout_count 用于保存计算完成的24位超时计数值。
 *
 * @retval BSP_WDOG_OK 换算成功。
 * @retval -BSP_WDOG_ERR_PARAM 输入时钟为0、输出指针为空或结果超出范围。
 */
static int32_t wdog_calculate_timeout_count(uint32_t clock_hz,
                                            uint32_t *timeout_count)
{
  /* Numerator of the clock-rate × timeout conversion. / 时钟频率乘超时时间换算公式的分子。 */
  uint64_t numerator;
  /* Denominator accounts for the WWDT prescaler and milliseconds-to-seconds conversion. / 分母包含 WWDT 分频及毫秒到秒的换算。 */
  uint64_t denominator;
  /* Wide intermediate timeout count checked before narrowing to 32 bits. / 转换为 32 位前进行范围检查的宽位数中间计数值。 */
  uint64_t calculated_count;

  /* 输出指针无效时不能返回计算结果。 */
  if (timeout_count == NULL)
  {
    return -(int32_t)BSP_WDOG_ERR_PARAM;
  }

  /* BOARD_InitHardware()尚未完成或WWDT0分频处于停止状态。 */
  if (clock_hz == 0U)
  {
    return -(int32_t)BSP_WDOG_ERR_PARAM;
  }

  /* 超时时间为0不能形成有效的看门狗监控周期。 */
  if (BSP_WDOG_TIMEOUT_MS == 0U)
  {
    return -(int32_t)BSP_WDOG_ERR_PARAM;
  }

  numerator = (uint64_t)clock_hz * (uint64_t)BSP_WDOG_TIMEOUT_MS;

  denominator = (uint64_t)BSP_WDOG_INTERNAL_CLOCK_DIVIDER *
                (uint64_t)BSP_WDOG_MILLISECONDS_PER_SECOND;

  /* 写入WWDT TC寄存器的计数值。 */
  calculated_count = numerator / denominator;

  /* WWDT的TC寄存器有效范围为0x100到0xFFFFFF。 */
  if ((calculated_count < (uint64_t)BSP_WDOG_MIN_TIMEOUT_COUNT) ||
      (calculated_count > (uint64_t)BSP_WDOG_MAX_COUNT))
  {
    return -(int32_t)BSP_WDOG_ERR_PARAM;
  }

  /* 范围检查通过后再安全地转换为32位结果。 */
  *timeout_count = (uint32_t)calculated_count;

  return BSP_WDOG_OK;
}

/** @brief Configure and start WWDT0 using the configured timeout. / 按配置的超时时间配置并启动 WWDT0。 */
int32_t bsp_wdog_init(void)
{
  /* Configuration passed to the NXP WWDT initialization routine. / 传递给 NXP WWDT 初始化例程的配置。 */
  wwdt_config_t config;
  /* Actual WWDT input clock used for timeout conversion. / 用于换算超时的 WWDT 实际输入时钟。 */
  uint32_t clock_hz;
  /* Calculated hardware timeout count written into the driver configuration. / 写入驱动配置的硬件超时计数值。 */
  uint32_t timeout_count;
  /* BSP result returned by timeout validation. / 超时参数校验返回的 BSP 结果。 */
  int32_t result;
  /* Required WWDT mode bits checked after initialization. / 初始化后检查的 WWDT 必需模式位。 */
  uint32_t required_mode;

  /* 重复初始化不重新配置已经运行的WWDT0返回成功。 */
  if (s_wdog_initialized)
  {
    return BSP_WDOG_OK;
  }

  /* 读取WWDT0的实际输入时钟。 */
  clock_hz = BSP_WDOG_CLOCK_FREQ_HZ;

  /* 把2000 ms配置换算为当前时钟下的WWDT硬件计数值。 */
  result = wdog_calculate_timeout_count(clock_hz, &timeout_count);

  /* 时钟或超时范围不合法时，不启动看门狗。 */
  if (result != BSP_WDOG_OK)
  {
    return result;
  }

  WWDT_GetDefaultConfig(&config);

  /* 初始化完成后立即启动WWDT0。 */
  config.enableWwdt = true;

  /* 超时时复位芯片 */
  config.enableWatchdogReset = true;

  /* 不锁定超时寄存器，继续可以扩展。 */
  config.enableWatchdogProtect = false;

#if !(defined(FSL_FEATURE_WWDT_HAS_NO_OSCILLATOR_LOCK) && FSL_FEATURE_WWDT_HAS_NO_OSCILLATOR_LOCK)
  /* 第一版不锁定看门狗振荡器。 */
  config.enableLockOscillator = false;
#endif

  /* 最大窗口值等于关闭窗口限制，可以在超时前的任意时刻喂狗。 */
  config.windowValue = BSP_WDOG_WINDOW_VALUE;

  /* 使用按实际时钟和2000 ms计算得到的超时计数值。 */
  config.timeoutValue = timeout_count;

  /* Warning值为0，不产生预警中断，也不需要配置WWDT0_IRQn。 */
  config.warningValue = BSP_WDOG_WARNING_VALUE;

  /* 驱动在需要保护延时计算时使用该时钟值，同时保留完整配置信息。 */
  config.clockFreq_Hz = clock_hz;

  /* 底层完成时钟门控、寄存器配置、首次刷新和计数器启动。 */
  WWDT_Init(BSP_WDOG_BASE, &config);

  /* 看门狗同时处于使能和超时复位状态，初始化成功。 */
  required_mode = WWDT_MOD_WDEN_MASK | WWDT_MOD_WDRESET_MASK;

  if ((BSP_WDOG_BASE->MOD & required_mode) != required_mode)
  {
    return -(int32_t)BSP_WDOG_ERR_DRIVER;
  }

  /* 所有配置和硬件状态检查通过后，更新软件初始化标志。 */
  s_wdog_initialized = true;

  return BSP_WDOG_OK;
}

/** @brief Refresh the WWDT0 counter before it expires. / 在 WWDT0 计数器超时前刷新它。 */
int32_t bsp_wdog_feed(void)
{
  /* 初始化之前不能访问WWDT0刷新寄存器。 */
  if (!s_wdog_initialized)
  {
    return -(int32_t)BSP_WDOG_ERR_NOT_INIT;
  }

  /* 软件状态有效但硬件使能位异常时，不执行无效的刷新序列。 */
  if ((BSP_WDOG_BASE->MOD & WWDT_MOD_WDEN_MASK) == 0U)
  {
    return -(int32_t)BSP_WDOG_ERR_DRIVER;
  }

  /* 底层在全局中断保护下连续写入0xAA、0x55，完成一次安全喂狗。 */
  WWDT_Refresh(BSP_WDOG_BASE);

  return BSP_WDOG_OK;
}

/** @brief Check both BSP initialization state and the hardware enable bit. / 同时检查 BSP 初始化状态和硬件使能位。 */
bool bsp_wdog_is_running(void)
{
  /*
   * &&具有从左到右的短路特性。未初始化时不会读取尚未启用时钟的
   * WWDT0寄存器；初始化后还要确认硬件WDEN使能位仍然有效。
   */
  return s_wdog_initialized &&
         ((BSP_WDOG_BASE->MOD & WWDT_MOD_WDEN_MASK) != 0U);
}
