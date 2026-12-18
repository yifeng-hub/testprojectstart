/*============================================================================
 * File: Tests/SPI/Inc/spi_test.h
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef SPI_TEST_H
#define SPI_TEST_H

#include <stdint.h>

#include "spi_test_config.h"

/** @brief 单条SPI测试用例的执行状态。 */
typedef enum
{
  SPI_TEST_NOT_RUN = 0, /**< 用例尚未执行。 */
  SPI_TEST_PASS,        /**< 返回值、回调和回环数据符合预期。 */
  SPI_TEST_FAIL         /**< 判据不符合预期。 */
} spi_test_status_t;

/** @brief 单条SPI测试结果。 */
typedef struct
{
  uint16_t case_id;         /**< 测试用例编号。 */
  spi_test_status_t status; /**< 当前用例通过或失败。 */
  int32_t actual;           /**< BSP实际返回值或测试内部错误值。 */
} spi_test_result_t;

/**
 * @brief SPI非阻塞精简测试汇总结果。
 *
 * 调试时g_spi_test_summary:finished为1、failed为0且
 * passed等于6，表示全部必要测试通过。
 */
typedef struct
{
  uint16_t total;                 /**< 已执行用例数量。 */
  uint16_t passed;                /**< 通过用例数量。 */
  uint16_t failed;                /**< 失败用例数量。 */
  uint16_t current_case;          /**< 最近执行的用例编号。 */
  uint8_t finished;               /**< 1表示整个测试流程已经结束。 */
  uint32_t first_mismatch_index;  /**< 首个错误字节下标；无错误为0xFFFFFFFF。 */
  uint8_t expected_byte;          /**< 首个错误位置的期望数据。 */
  uint8_t actual_byte;            /**< 首个错误位置的实际数据。 */
  spi_test_result_t results[SPI_TEST_MAX_RESULTS]; /**< 六条用例结果。 */
} spi_test_summary_t;

/** @brief 测试汇总变量。 */
extern volatile spi_test_summary_t g_spi_test_summary;

/** @brief 回环的期望数据，固定为FF FF。 */
extern uint8_t g_spi_test_expected[SPI_TEST_READ_LENGTH];

/** @brief 异步接收缓冲区。 */
extern uint8_t g_spi_test_rx[SPI_TEST_READ_LENGTH];

/** @brief 异步完成回调累计次数；全部通过时为2。 */
extern volatile uint32_t g_spi_test_callback_count;

/** @brief 最近一次异步完成回调报告的结果。 */
extern volatile int32_t g_spi_test_callback_result;

/** @brief 第二次提交的Busy返回值。 */
extern volatile int32_t g_spi_test_busy_result;

/** @brief Abort用例中bsp_spi_abort()的返回值。 */
extern volatile int32_t g_spi_test_abort_result;

/**
 * @brief 清空旧结果并执行一次六项SPI非阻塞自动测试。
 *
 * 调用前必须先执行BOARD_InitHardware()，并短接P3_8(MOSI)与P3_9(MISO)。
 *
 */
void spi_test_run_all(void);

#endif /* SPI_TEST_H */

