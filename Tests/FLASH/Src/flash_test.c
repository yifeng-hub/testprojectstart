/*============================================================================
 * File: Tests/FLASH/Src/flash_test.c
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "flash_test.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bsp_flash.h"
#include "bsp_flash_cfg.h"
#include "fsl_common.h"

/** @brief Keil Watch中观察的Flash自动测试汇总变量。 */
volatile flash_test_summary_t g_flash_test_summary;

/** @brief Phrase写入测试使用的16字节数据。 */
SDK_ALIGN(static uint8_t s_phrase_write_data[BSP_FLASH_WRITE_SIZE], 4U);

/** @brief Phrase读回测试使用的16字节缓冲区。 */
SDK_ALIGN(static uint8_t s_phrase_read_data[BSP_FLASH_WRITE_SIZE], 4U);

#if FLASH_TEST_DESTRUCTIVE_ENABLE

/** @brief Page写入测试地址，与Phrase测试数据不重叠。 */
#define FLASH_TEST_PAGE_ADDRESS \
  (BSP_FLASH_WRITE_REGION_START + 0x00000100UL)

/** @brief 测试内部用于表示读回数据不一致的错误值。 */
#define FLASH_TEST_DATA_MISMATCH (-100)

/** @brief Page写入测试使用的128字节数据。 */
SDK_ALIGN(static uint8_t s_page_write_data[128U], 4U);

/** @brief Page读回测试使用的128字节缓冲区。 */
SDK_ALIGN(static uint8_t s_page_read_data[128U], 4U);

/** @brief 擦除状态检查使用的128字节分块读取缓冲区。 */
SDK_ALIGN(static uint8_t s_erase_check_data[128U], 4U);

#endif /* FLASH_TEST_DESTRUCTIVE_ENABLE */

/**
 * @brief 清空测试汇总结构。
 */
static void reset_summary(void)
{
  uint32_t index;

  /* 逐字节清零，避免额外依赖标准库memset。 */
  for (index = 0U;
       index < (uint32_t)sizeof(g_flash_test_summary);
       index++)
  {
    ((volatile uint8_t *)&g_flash_test_summary)[index] = 0U;
  }
}

/**
 * @brief 保存一条测试结果并更新汇总计数。
 */
static void record_result(uint16_t case_id,
                          bool passed,
                          int32_t actual)
{
  uint16_t result_index;

  /* 保存最近执行的测试编号。 */
  g_flash_test_summary.current_case = case_id;

  /* 防止结果数组容量配置错误导致越界写入。 */
  if (g_flash_test_summary.total >= FLASH_TEST_MAX_RESULTS)
  {
    g_flash_test_summary.failed++;
    return;
  }

  /* 当前已执行数量同时作为结果数组下标。 */
  result_index = g_flash_test_summary.total;

  /* 保存当前用例编号和实际结果。 */
  g_flash_test_summary.results[result_index].case_id = case_id;
  g_flash_test_summary.results[result_index].actual = actual;

  if (passed)
  {
    g_flash_test_summary.results[result_index].status = FLASH_TEST_PASS;
    g_flash_test_summary.passed++;
  }
  else
  {
    g_flash_test_summary.results[result_index].status = FLASH_TEST_FAIL;
    g_flash_test_summary.failed++;
  }

  g_flash_test_summary.total++;
}

/**
 * @brief 使用递增规律填充测试数据。
 */
#if FLASH_TEST_DESTRUCTIVE_ENABLE

static void fill_pattern(uint8_t *buffer,
                         uint32_t length,
                         uint8_t seed)
{
  uint32_t index;

  for (index = 0U; index < length; index++)
  {
    buffer[index] = (uint8_t)(seed + (uint8_t)index);
  }
}

/**
 * @brief 比较两个缓冲区是否完全一致。
 */
static bool buffers_are_equal(const uint8_t *first,
                              const uint8_t *second,
                              uint32_t length)
{
  uint32_t index;

  for (index = 0U; index < length; index++)
  {
    if (first[index] != second[index])
    {
      return false;
    }
  }

  return true;
}

/**
 * @brief 分块读取整个测试扇区并确认全部字节均为0xFF。
 */
static int32_t check_test_sector_erased(void)
{
  int32_t result;
  uint32_t offset;
  uint32_t index;

  /* 使用128字节缓冲区循环检查整个8KB扇区。 */
  for (offset = 0U;
       offset < BSP_FLASH_WRITE_REGION_SIZE;
       offset += (uint32_t)sizeof(s_erase_check_data))
  {
    result = bsp_flash_read(BSP_FLASH_WRITE_REGION_START + offset,
                            s_erase_check_data,
                            (uint32_t)sizeof(s_erase_check_data));

    if (result != BSP_FLASH_OK)
    {
      return result;
    }

    for (index = 0U;
         index < (uint32_t)sizeof(s_erase_check_data);
         index++)
    {
      if (s_erase_check_data[index] != BSP_FLASH_ERASED_VALUE)
      {
        return FLASH_TEST_DATA_MISMATCH;
      }
    }
  }

  return BSP_FLASH_OK;
}

#endif /* FLASH_TEST_DESTRUCTIVE_ENABLE */

/**
 * @brief 集中检查基础接口的空指针、零长度和对齐保护。
 */
static bool invalid_parameters_are_rejected(int32_t *actual)
{
  int32_t result;

  /* 写入数据指针为空时必须返回参数错误。 */
  result = bsp_flash_write(BSP_FLASH_WRITE_REGION_START,
                           NULL,
                           BSP_FLASH_WRITE_SIZE);

  if (result != -(int32_t)BSP_FLASH_ERR_PARAM)
  {
    *actual = result;
    return false;
  }

  /* 读取目标指针为空时必须返回参数错误。 */
  result = bsp_flash_read(BSP_FLASH_WRITE_REGION_START,
                          NULL,
                          BSP_FLASH_WRITE_SIZE);

  if (result != -(int32_t)BSP_FLASH_ERR_PARAM)
  {
    *actual = result;
    return false;
  }

  /* 零长度读取必须返回参数错误。 */
  result = bsp_flash_read(BSP_FLASH_WRITE_REGION_START,
                          s_phrase_read_data,
                          0U);

  if (result != -(int32_t)BSP_FLASH_ERR_PARAM)
  {
    *actual = result;
    return false;
  }

  /* 写入长度不是16字节整数倍时必须返回参数错误。 */
  result = bsp_flash_write(BSP_FLASH_WRITE_REGION_START,
                           s_phrase_write_data,
                           BSP_FLASH_WRITE_SIZE - 1U);

  if (result != -(int32_t)BSP_FLASH_ERR_PARAM)
  {
    *actual = result;
    return false;
  }

  /* 擦除起始地址未按8KB扇区对齐时必须返回参数错误。 */
  result = bsp_flash_erase(BSP_FLASH_WRITE_REGION_START + 1U,
                           BSP_FLASH_ERASE_SIZE);

  if (result != -(int32_t)BSP_FLASH_ERR_PARAM)
  {
    *actual = result;
    return false;
  }

  *actual = BSP_FLASH_OK;
  return true;
}

/**
 * @brief 检查当前程序区不能被Flash BSP擦除或写入。
 */
static bool program_region_is_protected(int32_t *actual)
{
  int32_t result;

  /* 尝试擦除程序起始扇区，必须被BSP拒绝。 */
  result = bsp_flash_erase(0x00000000UL,
                           BSP_FLASH_ERASE_SIZE);

  if (result != -(int32_t)BSP_FLASH_ERR_PARAM)
  {
    *actual = result;
    return false;
  }

  /* 尝试向程序起始地址写入数据，也必须被BSP拒绝。 */
  result = bsp_flash_write(0x00000000UL,
                           s_phrase_write_data,
                           BSP_FLASH_WRITE_SIZE);

  if (result != -(int32_t)BSP_FLASH_ERR_PARAM)
  {
    *actual = result;
    return false;
  }

  *actual = BSP_FLASH_OK;
  return true;
}

void flash_test_run_all(void)
{
  int32_t result;
  bool passed;

  /* 每次上电测试前清除旧结果。 */
  reset_summary();

  /* 101：初始化前读取Flash，应返回未初始化错误。 */
  result = bsp_flash_read(BSP_FLASH_WRITE_REGION_START,
                          s_phrase_read_data,
                          BSP_FLASH_WRITE_SIZE);
  record_result(101U,
                result == -(int32_t)BSP_FLASH_ERR_NOT_INIT,
                result);

  /* 102：初始化ROM Flash驱动并检查内部Flash参数。 */
  result = bsp_flash_init();
  record_result(102U, result == BSP_FLASH_OK, result);

  /* 初始化失败后不能安全执行擦写测试，立即结束。 */
  if (result != BSP_FLASH_OK)
  {
    g_flash_test_summary.finished = 1U;
    return;
  }

  /* 201：集中检查空指针、零长度和操作粒度对齐保护。 */
  passed = invalid_parameters_are_rejected(&result);
  record_result(201U, passed, result);

  /* 202：检查程序区不能被Flash BSP擦除或写入。 */
  passed = program_region_is_protected(&result);
  record_result(202U, passed, result);

#if FLASH_TEST_DESTRUCTIVE_ENABLE

  /* 301：擦除测试扇区，并检查整个8KB区域均为0xFF。 */
  result = bsp_flash_erase(BSP_FLASH_WRITE_REGION_START,
                           BSP_FLASH_ERASE_SIZE);

  if (result == BSP_FLASH_OK)
  {
    result = check_test_sector_erased();
  }

  record_result(301U, result == BSP_FLASH_OK, result);

  /* 为Phrase写入测试生成从0x31开始的16字节递增数据。 */
  fill_pattern(s_phrase_write_data,
               (uint32_t)sizeof(s_phrase_write_data),
               0x31U);

  /* 401：写入并读回一个16字节Phrase，然后逐字节比较。 */
  result = bsp_flash_write(BSP_FLASH_WRITE_REGION_START,
                           s_phrase_write_data,
                           (uint32_t)sizeof(s_phrase_write_data));

  if (result == BSP_FLASH_OK)
  {
    result = bsp_flash_read(BSP_FLASH_WRITE_REGION_START,
                            s_phrase_read_data,
                            (uint32_t)sizeof(s_phrase_read_data));
  }

  if ((result == BSP_FLASH_OK) &&
      !buffers_are_equal(s_phrase_write_data,
                         s_phrase_read_data,
                         (uint32_t)sizeof(s_phrase_write_data)))
  {
    result = FLASH_TEST_DATA_MISMATCH;
  }

  record_result(401U, result == BSP_FLASH_OK, result);

  /* 为Page写入测试生成从0x80开始的128字节递增数据。 */
  fill_pattern(s_page_write_data,
               (uint32_t)sizeof(s_page_write_data),
               0x80U);

  /* 402：在另一个空白地址写入并读回完整128字节Page。 */
  result = bsp_flash_write(FLASH_TEST_PAGE_ADDRESS,
                           s_page_write_data,
                           (uint32_t)sizeof(s_page_write_data));

  if (result == BSP_FLASH_OK)
  {
    result = bsp_flash_read(FLASH_TEST_PAGE_ADDRESS,
                            s_page_read_data,
                            (uint32_t)sizeof(s_page_read_data));
  }

  if ((result == BSP_FLASH_OK) &&
      !buffers_are_equal(s_page_write_data,
                         s_page_read_data,
                         (uint32_t)sizeof(s_page_write_data)))
  {
    result = FLASH_TEST_DATA_MISMATCH;
  }

  record_result(402U, result == BSP_FLASH_OK, result);

#endif /* FLASH_TEST_DESTRUCTIVE_ENABLE */

  /* 501：地址加长度发生溢出时，读取接口必须返回参数错误。 */
  result = bsp_flash_read(UINT32_MAX - 7U,
                          s_phrase_read_data,
                          BSP_FLASH_WRITE_SIZE);
  record_result(501U,
                result == -(int32_t)BSP_FLASH_ERR_PARAM,
                result);

  /* 当前宏配置下的全部精简测试已经执行结束。 */
  g_flash_test_summary.finished = 1U;
}
