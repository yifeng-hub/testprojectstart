/*============================================================================
 * File: Tests/SPI/Src/spi_test.c
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "spi_test.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bsp_spi.h"
#include "fsl_common.h"

/** @brief 发送接收数据不一致。 */
#define SPI_TEST_DATA_MISMATCH (-100)

/** @brief 测试时没有等到完成回调。 */
#define SPI_TEST_ASYNC_TIMEOUT (-101)

/** @brief 完成回调次数不符合预期。 */
#define SPI_TEST_CALLBACK_COUNT_ERROR (-102)

/** @brief 关闭全局中断期间完成回调。 */
#define SPI_TEST_CALLBACK_EARLY (-103)

/** @brief Abort后中止事务的完成回调。 */
#define SPI_TEST_ABORT_CALLBACK_ERROR (-104)

/** @brief 初始占位值。 */
#define SPI_TEST_NOT_EXECUTED (-999)

/** @brief 参数对比一致。 */
#define SPI_TEST_NO_MISMATCH_INDEX (0xFFFFFFFFUL)

volatile spi_test_summary_t g_spi_test_summary;

/** @brief 预期接收。 */
uint8_t g_spi_test_expected[SPI_TEST_READ_LENGTH] = {0xFFU, 0xFFU};

/** @brief 两字节接收缓冲区。 */
uint8_t g_spi_test_rx[SPI_TEST_READ_LENGTH];

volatile uint32_t g_spi_test_callback_count;

volatile int32_t g_spi_test_callback_result;

volatile int32_t g_spi_test_busy_result;

volatile int32_t g_spi_test_abort_result;

static volatile uint8_t s_callback_finished;

/**
 * @brief SPI BSP异步完成回调。
 */
static void spi_test_callback(int32_t result,
                              void *user_data)
{
  (void)user_data;

  g_spi_test_callback_result = result;
  g_spi_test_callback_count++;
  s_callback_finished = 1U;
}

/** @brief 清空两字节接收缓冲区。 */
static void clear_rx(void)
{
  uint32_t index;

  for (index = 0U; index < SPI_TEST_READ_LENGTH; index++)
  {
    g_spi_test_rx[index] = 0U;
  }
}

/** @brief 清空变量。 */
static void reset_test_data(void)
{
  uint32_t index;

  for (index = 0U;
       index < (uint32_t)sizeof(g_spi_test_summary);
       index++)
  {
    ((volatile uint8_t *)&g_spi_test_summary)[index] = 0U;
  }

  g_spi_test_summary.first_mismatch_index = SPI_TEST_NO_MISMATCH_INDEX;
  clear_rx();
  g_spi_test_callback_count = 0U;
  g_spi_test_callback_result = SPI_TEST_NOT_EXECUTED;
  g_spi_test_busy_result = SPI_TEST_NOT_EXECUTED;
  g_spi_test_abort_result = SPI_TEST_NOT_EXECUTED;
  s_callback_finished = 0U;
}

/** @brief 第二次异步传输初始化参数。 */
static void prepare_callback_observation(void)
{
  g_spi_test_callback_result = SPI_TEST_NOT_EXECUTED;
  s_callback_finished = 0U;
}

/** @brief 保存一条用例结果并更新汇总计数。 */
static void record_result(uint16_t case_id,
                          bool passed,
                          int32_t actual)
{
  uint16_t result_index;

  g_spi_test_summary.current_case = case_id;

  if (g_spi_test_summary.total >= SPI_TEST_MAX_RESULTS)
  {
    g_spi_test_summary.failed++;
    return;
  }

  result_index = g_spi_test_summary.total;
  g_spi_test_summary.results[result_index].case_id = case_id;
  g_spi_test_summary.results[result_index].actual = actual;

  if (passed)
  {
    g_spi_test_summary.results[result_index].status = SPI_TEST_PASS;
    g_spi_test_summary.passed++;
  }
  else
  {
    g_spi_test_summary.results[result_index].status = SPI_TEST_FAIL;
    g_spi_test_summary.failed++;
  }

  g_spi_test_summary.total++;
}

/** @brief 有限等待异步完成，避免硬件异常时自动测试永久停住。 */
static bool wait_for_callback(void)
{
  uint32_t wait_count;

  for (wait_count = 0U;
       (wait_count < SPI_TEST_ASYNC_WAIT_COUNT) &&
       (s_callback_finished == 0U);
       wait_count++)
  {
    __NOP();
  }

  return s_callback_finished != 0U;
}

/** @brief 比较两字节回环数据，并保存首个错误位置。 */
static bool rx_data_is_correct(void)
{
  uint32_t index;

  for (index = 0U; index < SPI_TEST_READ_LENGTH; index++)
  {
    if (g_spi_test_rx[index] != g_spi_test_expected[index])
    {
      if (g_spi_test_summary.first_mismatch_index ==
          SPI_TEST_NO_MISMATCH_INDEX)
      {
        g_spi_test_summary.first_mismatch_index = index;
        g_spi_test_summary.expected_byte = g_spi_test_expected[index];
        g_spi_test_summary.actual_byte = g_spi_test_rx[index];
      }
      return false;
    }
  }

  return true;
}

/** @brief 用例201：零长度和空回调两项必要参数保护。 */
static void test_required_parameters(void)
{
  int32_t result;
  int32_t actual;
  uint32_t callback_count_before;
  bool passed;

  actual = BSP_SPI_OK;
  passed = true;
  callback_count_before = g_spi_test_callback_count;

  //传输长度为0
  result = bsp_spi_transfer_async(NULL,
                                  g_spi_test_rx,
                                  0U,
                                  spi_test_callback,
                                  NULL);
  if (result != -(int32_t)BSP_SPI_ERR_PARAM)
  {
    actual = result;
    passed = false;
  }

  //回调函数为空
  result = bsp_spi_transfer_async(NULL,
                                  g_spi_test_rx,
                                  SPI_TEST_READ_LENGTH,
                                  NULL,
                                  NULL);
  if ((result != -(int32_t)BSP_SPI_ERR_PARAM) && passed)
  {
    actual = result;
    passed = false;
  }

  if (g_spi_test_callback_count != callback_count_before)
  {
    actual = SPI_TEST_CALLBACK_COUNT_ERROR;
    passed = false;
  }

  record_result(201U, passed, actual);
}

/**
 * @brief 用例301：两字节非阻塞读取。
 * 测试异步接口是否正常返回
 * 传输过程中是否有Busy保护
 * 完成后只回调一次
 * 接收数据为FF FF
 */
static void test_core_nonblocking_read(void)
{
  uint32_t interrupt_mask;
  uint32_t callback_count_before;
  int32_t start_result;
  int32_t actual;
  bool passed;

  clear_rx();
  prepare_callback_observation();
  callback_count_before = g_spi_test_callback_count;
  actual = BSP_SPI_OK;
  passed = true;

  /* 关全局中断。 */
  interrupt_mask = DisableGlobalIRQ();
  start_result = bsp_spi_transfer_async(NULL,
                                        g_spi_test_rx,
                                        SPI_TEST_READ_LENGTH,
                                        spi_test_callback,
                                        NULL);

  if (start_result != BSP_SPI_OK)
  {
    actual = start_result;
    passed = false;
  }
  else if ((s_callback_finished != 0U) ||             //中断关闭，回调不应该发生
           (g_spi_test_callback_count != callback_count_before))
  {
    actual = SPI_TEST_CALLBACK_EARLY;
    passed = false;
  }

  /* 第一传输未完成时，第二次启动返回Busy。 */
  g_spi_test_busy_result = bsp_spi_transfer_async(NULL,
                                                  g_spi_test_rx,
                                                  SPI_TEST_READ_LENGTH,
                                                  spi_test_callback,
                                                  NULL);
  if ((g_spi_test_busy_result != -(int32_t)BSP_SPI_ERR_BUSY) && passed)
  {
    actual = g_spi_test_busy_result;
    passed = false;
  }

  EnableGlobalIRQ(interrupt_mask);

  if (!wait_for_callback())
  {
    actual = SPI_TEST_ASYNC_TIMEOUT;
    passed = false;
  }
  else if (g_spi_test_callback_result != BSP_SPI_OK)
  {
    actual = g_spi_test_callback_result;
    passed = false;
  }
  else if (g_spi_test_callback_count != (callback_count_before + 1U))
  {
    actual = SPI_TEST_CALLBACK_COUNT_ERROR;
    passed = false;
  }
  else if (!rx_data_is_correct())
  {
    actual = SPI_TEST_DATA_MISMATCH;
    passed = false;
  }

  record_result(301U, passed, actual);
}

/** @brief 用例401：中止一次传输，并验证下一次可以恢复。 */
static void test_abort_and_recovery(void)
{
  uint32_t interrupt_mask;
  uint32_t callback_count_before;
  uint32_t settle_count;
  int32_t start_result;
  int32_t actual;
  bool passed;

  clear_rx();
  prepare_callback_observation();
  callback_count_before = g_spi_test_callback_count;
  actual = BSP_SPI_OK;
  passed = true;

  interrupt_mask = DisableGlobalIRQ();
  start_result = bsp_spi_transfer_async(NULL,
                                        g_spi_test_rx,
                                        SPI_TEST_READ_LENGTH,
                                        spi_test_callback,
                                        NULL);
  g_spi_test_abort_result = bsp_spi_abort();

  if (start_result != BSP_SPI_OK)
  {
    actual = start_result;
    passed = false;
  }
  else if (g_spi_test_abort_result != BSP_SPI_OK)
  {
    actual = g_spi_test_abort_result;
    passed = false;
  }
  else if ((s_callback_finished != 0U) ||
           (g_spi_test_callback_count != callback_count_before))
  {
    actual = SPI_TEST_ABORT_CALLBACK_ERROR;
    passed = false;
  }

  EnableGlobalIRQ(interrupt_mask);

  for (settle_count = 0U;
       settle_count < SPI_TEST_ABORT_SETTLE_COUNT;
       settle_count++)
  {
    __NOP();
  }

  if (g_spi_test_callback_count != callback_count_before)
  {
    actual = SPI_TEST_ABORT_CALLBACK_ERROR;
    passed = false;
  }

  /* Abort恢复后立即执行非阻塞传输。 */
  clear_rx();
  prepare_callback_observation();
  callback_count_before = g_spi_test_callback_count;
  start_result = bsp_spi_transfer_async(NULL,
                                        g_spi_test_rx,
                                        SPI_TEST_READ_LENGTH,
                                        spi_test_callback,
                                        NULL);

  if ((start_result != BSP_SPI_OK) && passed)
  {
    actual = start_result;
    passed = false;
  }

  if (!wait_for_callback())
  {
    actual = SPI_TEST_ASYNC_TIMEOUT;
    passed = false;
  }
  else if (g_spi_test_callback_result != BSP_SPI_OK)
  {
    actual = g_spi_test_callback_result;
    passed = false;
  }
  else if (g_spi_test_callback_count != (callback_count_before + 1U))
  {
    actual = SPI_TEST_CALLBACK_COUNT_ERROR;
    passed = false;
  }
  else if (!rx_data_is_correct())
  {
    actual = SPI_TEST_DATA_MISMATCH;
    passed = false;
  }

  record_result(401U, passed, actual);
}

/** @brief 执行六项SPI BSP非阻塞测试。 */
void spi_test_run_all(void)
{
  int32_t result;
  int32_t deinit_result;
  uint32_t callback_count_before;
  bool passed;

  reset_test_data();

  /* 101：未初始化保护。 */
  result = bsp_spi_transfer_async(NULL,
                                  g_spi_test_rx,
                                  SPI_TEST_READ_LENGTH,
                                  spi_test_callback,
                                  NULL);
  record_result(101U,
                result == -(int32_t)BSP_SPI_ERR_NOT_INIT,
                result);

  /* 102：初始化SPI。 */
  result = bsp_spi_init();
  record_result(102U, result == BSP_SPI_OK, result);

  /* 201：非法参数保护。 */
  test_required_parameters();

  /* 301：正常异步读取+Busy。 */
  test_core_nonblocking_read();

  /* 401：Abort中止+恢复读取。 */
  test_abort_and_recovery();

  /* 501：反初始化+关闭后保护。 */
  prepare_callback_observation();
  callback_count_before = g_spi_test_callback_count;
  deinit_result = bsp_spi_deinit();
  result = bsp_spi_transfer_async(NULL,
                                  g_spi_test_rx,
                                  SPI_TEST_READ_LENGTH,
                                  spi_test_callback,
                                  NULL);
  passed = (deinit_result == BSP_SPI_OK) &&
           (result == -(int32_t)BSP_SPI_ERR_NOT_INIT) &&
           (g_spi_test_callback_count == callback_count_before);
  record_result(501U,
                passed,
                (deinit_result != BSP_SPI_OK) ? deinit_result : result);

  g_spi_test_summary.finished = 1U;
}

