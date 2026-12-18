/*============================================================================
 * File: Config/mcux_config.h
 * Description: This file defines hardware configuration settings and project-specific parameter macros.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

/*
 * Copyright 2025 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _MCUX_CONFIG_H_
#define _MCUX_CONFIG_H_

#define CONFIG_SOC_DRIVER_RETRY_TIMES 0
#define CONFIG_CPU_CORTEX_M 1
#define CONFIG_FLASH_BASE_ADDRESS 0x0
#if defined(BOOTLOADER_BUILD)
#define CONFIG_FLASH_DEFAULT_APP_OFFSET 0x0
#else
#define CONFIG_FLASH_DEFAULT_APP_OFFSET 0x10000
#endif
#define CONFIG_HAS_FLASH_LOAD_OFFSET 1
#define CONFIG_FLASH_LOAD_OFFSET CONFIG_FLASH_DEFAULT_APP_OFFSET
#define CONFIG_UART_RETRY_TIMES 0
// #define CONFIG_FLASH_DRIVER_EXECUTES_FROM_RAM 0
// #define CONFIG_ENABLE_QUICKACCESS_SECTION_IN_XSPI_DRIVER 0
// #define CONFIG_STREAM_FLASH 0
// #define LIB_JPEG_USE_HW_ACCEL 0
// #define USE_PNGDEC_DRIVER 0
// #define CONFIG_BOOT_CUSTOM_DEVICE_SETUP 0
#define CONFIG_MPP_OS_FREERTOS 1
#define CONFIG_MPP_OS_NAME freertos
#define CONFIG_MPP_RC_TASK_STACK_SIZE 1200
#define CONFIG_MPP_PR_TASK_STACK_SIZE 1200

#endif /* _MCUX_CONFIG_H_ */
