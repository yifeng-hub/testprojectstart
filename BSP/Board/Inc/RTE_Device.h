/*============================================================================
 * File: BSP/Board/Inc/RTE_Device.h
 * Description: This file contains the implementation or declarations for the rte_device module.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

/*
 * Copyright 2025 NXP
 *
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _RTE_DEVICE_H
#define _RTE_DEVICE_H

/** @brief Configure pins for LPUART1 operation. / 配置 LPUART1 工作所需的引脚。 */
extern void LPUART1_InitPins();
/** @brief Restore pins from the LPUART1 configuration. / 解除 LPUART1 引脚配置并恢复原状态。 */
extern void LPUART1_DeinitPins();

/* Driver name mapping. */
/* User needs to provide the implementation of LPUARTX_GetFreq/LPUARTX_InitPins/LPUARTX_DeinitPins for the enabled
 * LPUART instance. */
#define RTE_USART1        1
#define RTE_USART2_DMA_EN 0

/* UART configuration. */
#define RTE_USART1_PIN_INIT        LPUART1_InitPins
#define RTE_USART1_PIN_DEINIT      LPUART1_DeinitPins

#endif /* _RTE_DEVICE_H */
