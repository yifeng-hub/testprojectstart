/*============================================================================
 * File: Tests/FLASH/Inc/flash_test.h
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef FLASH_TEST_H
#define FLASH_TEST_H

#include <stdint.h>

#include "flash_test_config.h"

/** @brief 单条Flash自动测试的执行状态。 */
typedef enum
{
  FLASH_TEST_NOT_RUN = 0, /**< 用例尚未执行。 */
  FLASH_TEST_PASS,        /**< 用例执行通过。 */
  FLASH_TEST_FAIL         /**< 用例执行失败。 */
} flash_test_status_t;

/** @brief 单条Flash测试结果。 */
typedef struct
{
  uint16_t case_id;           /**< 测试用例编号。 */
  flash_test_status_t status; /**< 测试用例执行结果。 */
  int32_t actual;             /**< 接口实际返回值或测试内部错误值。 */
} flash_test_result_t;

/** @brief Flash自动测试汇总结果，可直接在Keil Watch中观察。 */
typedef struct
{
  uint16_t total;        /**< 已经执行的测试数量。 */
  uint16_t passed;       /**< 通过的测试数量。 */
  uint16_t failed;       /**< 失败的测试数量。 */
  uint16_t current_case; /**< 最近执行的测试用例编号。 */
  uint8_t finished;      /**< 1表示全部测试已经结束。 */
  flash_test_result_t results[FLASH_TEST_MAX_RESULTS]; /**< 每条测试结果。 */
} flash_test_summary_t;

/** @brief Keil Watch中观察的Flash自动测试汇总变量。 */
extern volatile flash_test_summary_t g_flash_test_summary;

/**
 * @brief 清空旧结果并执行一次精简Flash自动测试。
 *
 * 实际执行的用例由flash_test_config.h中的宏控制。
 */
void flash_test_run_all(void);

#endif /* FLASH_TEST_H */
