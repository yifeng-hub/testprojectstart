/*============================================================================
 * File: BSP/Drivers/WDOG/Inc/bsp_wdog_cfg.h
 * Description: This file implements the watchdog driver and supervision/reset logic.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_WDOG_CFG_H
#define BSP_WDOG_CFG_H

#include "fsl_clock.h"
#include "fsl_wwdt.h"

/**
 * @file bsp_wdog_cfg.h
 * @brief MCXA175 WWDT0固定工作参数。
 *
 */

/** @brief 固定使用MCXA175窗口看门狗实例WWDT0。 */
#define BSP_WDOG_BASE (WWDT0)

/** @brief 读取板级时钟初始化完成后的WWDT0实际输入时钟。 */
#define BSP_WDOG_CLOCK_FREQ_HZ (CLOCK_GetWwdtClkFreq())

/** @brief 超时时间为2000毫秒。 */
#define BSP_WDOG_TIMEOUT_MS (2000U)

/** @brief 一秒包含的毫秒数，用于将毫秒换算为WWDT计数值。 */
#define BSP_WDOG_MILLISECONDS_PER_SECOND (1000U)

/**
 * @brief WWDT硬件固定的内部时钟除数。
 *
 * WWDT计数时钟等于外设输入时钟除以4，因此2秒超时
 * 对应的计数值为：(WWDT输入频率 / 4) * 2。
 */
#define BSP_WDOG_INTERNAL_CLOCK_DIVIDER (4U)

/** @brief WWDT的24位最大计数值，同时用于关闭窗口模式。 */
#define BSP_WDOG_MAX_COUNT (0xFFFFFFU)

/** @brief WWDT硬件允许的最小有效超时计数值。 */
#define BSP_WDOG_MIN_TIMEOUT_COUNT (0x100U)

/** @brief 设置为最大值，使任意正常喂狗时刻都不会触发窗口错误。 */
#define BSP_WDOG_WINDOW_VALUE (BSP_WDOG_MAX_COUNT)

/** @brief 设置为0，关闭看门狗Warning中断。 */
#define BSP_WDOG_WARNING_VALUE (0U)

#endif /* BSP_WDOG_CFG_H */
