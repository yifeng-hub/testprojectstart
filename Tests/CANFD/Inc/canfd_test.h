/*============================================================================
 * File: Tests/CANFD/Inc/canfd_test.h
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef CANFD_TEST_H
#define CANFD_TEST_H

#include <stdint.h>

#include "canfd_test_config.h"

/** @brief 单条自动测试用例的执行状态。 */
typedef enum
{
  CANFD_TEST_NOT_RUN = 0,
  CANFD_TEST_PASS,
  CANFD_TEST_FAIL
} canfd_test_status_t;

/** @brief 单条测试的编号、期望值、实际值和自动判定结果。 */
typedef struct
{
  uint16_t case_id;
  canfd_test_status_t status;
  int32_t expected;
  int32_t actual;
} canfd_test_result_t;

/** @brief 一次测试运行的汇总结果，可直接在 Keil Watch 中展开。 */
typedef struct
{
  uint32_t build_signature;
  uint16_t expected_total;
  uint16_t total;
  uint16_t passed;
  uint16_t failed;
  uint16_t current_case;
  uint8_t finished;
  canfd_test_result_t results[CANFD_TEST_MAX_RESULTS];
} canfd_test_summary_t;

/**
 * @brief 全局自动测试结果。
 *
 * build_signature 应为 0x56324644，expected_total 应为 64；两者用于排除
 * 调试器仍在运行旧目标文件。finished 为 1 表示所有启用组已结束。
 */
extern volatile canfd_test_summary_t g_canfd_test_summary;

/** @brief 清空旧结果，按组执行一次BSP 自动测试。 */
void canfd_test_run_selected(void);

#endif /* CANFD_TEST_H */
