/*============================================================================
 * File: Tests/SPI/Inc/spi_test_config.h
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef SPI_TEST_CONFIG_H
#define SPI_TEST_CONFIG_H

/**
 * @file spi_test_config.h
 * @brief MCXA175 SPI BSP非阻塞回环测试配置。
 * SPI速率、模式、数据位宽和片选配置。外设参数仍由bsp_spi_cfg.h管理。
 */

/**
 * @brief SPI非阻塞测试总开关。
 */
#ifndef SPI_TEST_ENABLE
#define SPI_TEST_ENABLE (0U)
#endif

/** @brief 模拟编码器只读事务固定接收两个字节。 */
#define SPI_TEST_READ_LENGTH (2U)

/** @brief 等待一次异步传输完成回调的最大轮询次数。 */
#define SPI_TEST_ASYNC_WAIT_COUNT (1000000UL)

/** @brief Abort后观察是否出现异常迟到回调的短暂轮询次数。 */
#define SPI_TEST_ABORT_SETTLE_COUNT (10000UL)

/** @brief 精简测试固定保存六条用例结果。 */
#define SPI_TEST_MAX_RESULTS (6U)

#if ((SPI_TEST_ENABLE != 0U) && (SPI_TEST_ENABLE != 1U))
#error "SPI_TEST_ENABLE must be 0 or 1"
#endif

#endif /* SPI_TEST_CONFIG_H */
