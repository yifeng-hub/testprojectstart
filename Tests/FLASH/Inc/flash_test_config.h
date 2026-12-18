/*============================================================================
 * File: Tests/FLASH/Inc/flash_test_config.h
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef FLASH_TEST_CONFIG_H
#define FLASH_TEST_CONFIG_H

/**
 * @file flash_test_config.h
 * @brief MCXA175内部Flash基础接口自动测试配置。
 */

/**
 * @brief Flash BSP自动测试总开关。
 *
 * 独立验证工程保持为1；合入CAN FD正式应用并完成验证后建议改为0。
 */
#ifndef FLASH_TEST_ENABLE
#define FLASH_TEST_ENABLE (0U)
#endif

/**
 * @brief 擦除和写入测试开关。
 *
 * 设为1时执行301、401和402，会擦除测试扇区并写入测试数据。
 * 设为0时只执行不改变Flash内容的基础参数测试。
 */
#ifndef FLASH_TEST_DESTRUCTIVE_ENABLE
#define FLASH_TEST_DESTRUCTIVE_ENABLE (0U)
#endif

#if ((FLASH_TEST_ENABLE != 0U) && (FLASH_TEST_ENABLE != 1U))
#error "FLASH_TEST_ENABLE must be 0 or 1"
#endif

#if ((FLASH_TEST_DESTRUCTIVE_ENABLE != 0U) && \
     (FLASH_TEST_DESTRUCTIVE_ENABLE != 1U))
#error "FLASH_TEST_DESTRUCTIVE_ENABLE must be 0 or 1"
#endif

/** @brief 当前配置下最多保存的自动测试结果数量。 */
#if FLASH_TEST_DESTRUCTIVE_ENABLE
#define FLASH_TEST_MAX_RESULTS (8U)
#else
#define FLASH_TEST_MAX_RESULTS (5U)
#endif

#endif /* FLASH_TEST_CONFIG_H */
