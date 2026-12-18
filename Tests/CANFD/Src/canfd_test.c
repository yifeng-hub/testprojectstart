/*============================================================================
 * File: Tests/CANFD/Src/canfd_test.c
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "canfd_test.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "bsp_canfd.h"
#include "bsp_canfd_cfg.h"
#include "fsl_common.h"

#define CANFD_TEST_INSTANCE 0U
#define CANFD_TEST_BAD_INSTANCE 1U
#define CANFD_TEST_QUEUE_FRAMES 8U
#define CANFD_TEST_FLTCONF_BUS_OFF CAN_ESR1_FLTCONF(2U)

/** @brief Keil Watch 中查看的测试汇总变量。 */
volatile canfd_test_summary_t g_canfd_test_summary;

/** @brief 只记录测试所需的四类中断事件计数，不在回调中执行耗时操作。 */
typedef struct
{
  volatile uint32_t rx_count;
  volatile uint32_t tx_count;
  volatile uint32_t bus_off_count;
  volatile uint32_t error_count;
} canfd_test_event_counter_t;

static canfd_test_event_counter_t s_events;

/** @brief 测试回调仅累加事件计数，用于验证异步中断路径确实执行。 */
static void test_callback(uint8_t instance_id, bsp_canfd_event_t event, void *arg)
{
  canfd_test_event_counter_t *counter = (canfd_test_event_counter_t *)arg;

  (void)instance_id;
  if (counter == NULL)
  {
    return;
  }

  switch (event)
  {
    case BSP_CANFD_EVENT_RX_IND:
      counter->rx_count++;
      break;
    case BSP_CANFD_EVENT_TX_COMPLETE:
      counter->tx_count++;
      break;
    case BSP_CANFD_EVENT_BUS_OFF:
      counter->bus_off_count++;
      break;
    default:
      counter->error_count++;
      break;
  }
}

/** @brief 全部闭环测试统一使用 500 kbit/s + 2 Mbit/s 内部回环配置。 */
static const bsp_canfd_config_t s_loopback_cfg = {
    BSP_CANFD_NOMINAL_BIT_RATE,
    BSP_CANFD_DATA_BIT_RATE,
    BSP_CANFD_MODE_NORMAL,
    test_callback,
    &s_events,
    NULL};

/** @brief 记录一个接口返回值或比较值，并自动累计 PASS/FAIL。 */
static void record_result(uint16_t case_id, int32_t expected, int32_t actual)
{
  uint16_t index = g_canfd_test_summary.total;

  if (index >= CANFD_TEST_MAX_RESULTS)
  {
    return;
  }

  g_canfd_test_summary.current_case = case_id;
  g_canfd_test_summary.results[index].case_id = case_id;
  g_canfd_test_summary.results[index].expected = expected;
  g_canfd_test_summary.results[index].actual = actual;
  g_canfd_test_summary.results[index].status =
      (expected == actual) ? CANFD_TEST_PASS : CANFD_TEST_FAIL;
  g_canfd_test_summary.total++;

  if (expected == actual)
  {
    g_canfd_test_summary.passed++;
  }
  else
  {
    g_canfd_test_summary.failed++;
  }
}

/** @brief 将布尔判断统一记录为 expected=1、actual=0/1。 */
static void record_true(uint16_t case_id, bool condition)
{
  record_result(case_id, 1, condition ? 1 : 0);
}

/** @brief 构造一帧内容可预测的测试报文。 */
static bsp_canfd_frame_t make_frame(uint32_t id,
                                    bool fd_format,
                                    uint8_t dlc,
                                    uint8_t data_len,
                                    uint8_t seed)
{
  bsp_canfd_frame_t frame;
  uint8_t index;

  memset(&frame, 0, sizeof(frame));
  frame.id = id;
  frame.fd_format = fd_format;
  frame.brs_enable = false;        
  frame.dlc = dlc;
  frame.data_len = data_len;

  for (index = 0U; index < data_len; index++)
  {
    frame.data[index] = (uint8_t)(seed + index);
  }
  return frame;
}

/** @brief 比较总线属性、长度和有效载荷，未使用的数据区不参与比较。 */
static bool frames_equal(const bsp_canfd_frame_t *expected,
                         const bsp_canfd_frame_t *actual)
{
  return (expected->id == actual->id) &&
         (expected->is_extended_id == actual->is_extended_id) &&
         (expected->is_remote_frame == actual->is_remote_frame) &&
         (expected->brs_enable == actual->brs_enable) &&
         (expected->fd_format == actual->fd_format) &&
         (expected->dlc == actual->dlc) &&
         (expected->data_len == actual->data_len) &&
         (memcmp(expected->data, actual->data, expected->data_len) == 0);
}

/** @brief 清空中断事件计数。 */
static void clear_events(void)
{
  memset(&s_events, 0, sizeof(s_events));
}

/** @brief 强制回到未初始化状态，使各测试组互不依赖。 */
static void reset_driver(void)
{
  (void)bsp_canfd_deinit(CANFD_TEST_INSTANCE);
  clear_events();
}

/** @brief 从干净状态进入内部回环模式。 */
static int32_t init_loopback(void)
{
  reset_driver();
  return bsp_canfd_init(CANFD_TEST_INSTANCE, &s_loopback_cfg);
}

/** @brief 最多等待指定毫秒数，供异步事件计数完成后再判定。 */
static bool wait_for_tx_events(uint32_t expected_count, uint32_t timeout_ms)
{
  while ((s_events.tx_count < expected_count) && (timeout_ms > 0U))
  {
    SDK_DelayAtLeastUs(1000U, SystemCoreClock);
    timeout_ms--;
  }
  return s_events.tx_count == expected_count;
}

/** @brief 判断 ESR1 状态是否不处于 Bus-Off。 */
static bool state_is_not_bus_off(uint32_t state)
{
  return ((state & (uint32_t)kFLEXCAN_BusOffIntFlag) == 0U) &&
         ((state & CAN_ESR1_FLTCONF_MASK) != CANFD_TEST_FLTCONF_BUS_OFF);
}

#if CANFD_TEST_CASE_INIT
/** @brief 101～108：初始化参数、模式和重复初始化保护。 */
static void test_init(void)
{
  bsp_canfd_config_t cfg = s_loopback_cfg;

  reset_driver();
  record_result(101U, -(int32_t)BSP_CANFD_ERR_INSTANCE,
                bsp_canfd_init(CANFD_TEST_BAD_INSTANCE, &cfg));
  record_result(102U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_init(CANFD_TEST_INSTANCE, NULL));
  cfg.nominal_bitrate = 0U;
  record_result(103U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_init(CANFD_TEST_INSTANCE, &cfg));
  cfg = s_loopback_cfg;
  cfg.data_bitrate = 0U;
  record_result(104U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_init(CANFD_TEST_INSTANCE, &cfg));
  cfg = s_loopback_cfg;
  cfg.mode = (bsp_canfd_mode_t)4;
  record_result(105U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_init(CANFD_TEST_INSTANCE, &cfg));
  cfg.mode = BSP_CANFD_MODE_SLEEP;
  record_result(106U, -(int32_t)BSP_CANFD_ERR_UNSUPPORTED,
                bsp_canfd_init(CANFD_TEST_INSTANCE, &cfg));
  record_result(107U, BSP_CANFD_OK,
                bsp_canfd_init(CANFD_TEST_INSTANCE, &s_loopback_cfg));
  record_result(108U, -(int32_t)BSP_CANFD_ERR_BUSY,
                bsp_canfd_init(CANFD_TEST_INSTANCE, &s_loopback_cfg));
  reset_driver();
}
#endif

#if CANFD_TEST_CASE_DEINIT
/** @brief 201～204：反初始化的实例检查、幂等行为和正常释放。 */
static void test_deinit(void)
{
  reset_driver();
  record_result(201U, -(int32_t)BSP_CANFD_ERR_INSTANCE,
                bsp_canfd_deinit(CANFD_TEST_BAD_INSTANCE));
  record_result(202U, BSP_CANFD_OK,
                bsp_canfd_deinit(CANFD_TEST_INSTANCE));
  record_result(203U, BSP_CANFD_OK, init_loopback());
  record_result(204U, BSP_CANFD_OK,
                bsp_canfd_deinit(CANFD_TEST_INSTANCE));
}
#endif

#if CANFD_TEST_CASE_FILTER
/** @brief 301～308：过滤器参数边界及标准/扩展帧配置路径。 */
static void test_filter(void)
{
  bsp_canfd_filter_config_t filter = {0x123U, 0x7FFU, false, 0U};

  reset_driver();
  record_result(301U, -(int32_t)BSP_CANFD_ERR_NOT_INIT,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, &filter));
  record_result(302U, BSP_CANFD_OK, init_loopback());
  record_result(303U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, NULL));
  filter.filter_id = 0x800U;
  record_result(304U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, &filter));
  filter.filter_id = 0x123U;
  filter.filter_mask = 0x800U;
  record_result(305U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, &filter));
  filter.filter_mask = 0x7FFU;
  filter.fifo_assignment = 1U;
  record_result(306U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, &filter));
  filter.fifo_assignment = 0U;
  record_result(307U, BSP_CANFD_OK,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, &filter));
  filter.filter_id = 0x1ABCDE0U;
  filter.filter_mask = 0x1FFFFFFFU;
  filter.is_extended_id = true;
  record_result(308U, BSP_CANFD_OK,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, &filter));
  reset_driver();
}
#endif

#if CANFD_TEST_CASE_MODE
/** @brief 401～411：模式参数、Normal/Loopback 切换和过滤器保持。 */
static void test_mode(void)
{
  bsp_canfd_filter_config_t filter = {0x456U, 0x7FFU, false, 0U};
  bsp_canfd_frame_t tx = make_frame(0x456U, true, 8U, 8U, 0x40U);
  bsp_canfd_frame_t rx;
  int32_t receive_result;

  reset_driver();
  record_result(401U, -(int32_t)BSP_CANFD_ERR_NOT_INIT,
                bsp_canfd_set_mode(CANFD_TEST_INSTANCE, BSP_CANFD_MODE_NORMAL));
  record_result(402U, BSP_CANFD_OK, init_loopback());
  record_result(403U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_set_mode(CANFD_TEST_INSTANCE, (bsp_canfd_mode_t)4));
  record_result(404U, -(int32_t)BSP_CANFD_ERR_UNSUPPORTED,
                bsp_canfd_set_mode(CANFD_TEST_INSTANCE, BSP_CANFD_MODE_SLEEP));
  record_result(405U, BSP_CANFD_OK,
                bsp_canfd_set_mode(CANFD_TEST_INSTANCE, BSP_CANFD_MODE_LOOPBACK));
  record_result(406U, BSP_CANFD_OK,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, &filter));
  record_result(407U, BSP_CANFD_OK,
                bsp_canfd_set_mode(CANFD_TEST_INSTANCE, BSP_CANFD_MODE_NORMAL));
  record_result(408U, BSP_CANFD_OK,
                bsp_canfd_set_mode(CANFD_TEST_INSTANCE, BSP_CANFD_MODE_LOOPBACK));
  record_result(409U, BSP_CANFD_OK,
                bsp_canfd_send_sync(CANFD_TEST_INSTANCE, &tx, CANFD_TEST_TIMEOUT_MS));
  receive_result = bsp_canfd_receive_sync(CANFD_TEST_INSTANCE, &rx, CANFD_TEST_TIMEOUT_MS);
  record_result(410U, BSP_CANFD_OK, receive_result);
  record_true(411U, (receive_result == BSP_CANFD_OK) && frames_equal(&tx, &rx));
  reset_driver();
}
#endif

#if CANFD_TEST_CASE_ASYNC_IO
/** @brief 501～510：异步参数校验、真实回环和 RX/TX 事件回调。 */
static void test_async_io(void)
{
  bsp_canfd_frame_t tx = make_frame(0x123U, true, 8U, 8U, 0x10U);
  bsp_canfd_frame_t invalid;
  bsp_canfd_frame_t rx;
  int32_t receive_result;

  reset_driver();
  record_result(501U, -(int32_t)BSP_CANFD_ERR_NOT_INIT,
                bsp_canfd_send_async(CANFD_TEST_INSTANCE, &tx));
  record_result(502U, BSP_CANFD_OK, init_loopback());
  record_result(503U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_send_async(CANFD_TEST_INSTANCE, NULL));
  invalid = tx;
  invalid.id = 0x800U;
  record_result(504U, -(int32_t)BSP_CANFD_ERR_INVALID_ARG,
                bsp_canfd_send_async(CANFD_TEST_INSTANCE, &invalid));
  invalid = tx;
  invalid.is_remote_frame = true;
  record_result(505U, -(int32_t)BSP_CANFD_ERR_UNSUPPORTED,
                bsp_canfd_send_async(CANFD_TEST_INSTANCE, &invalid));
  invalid = make_frame(0x123U, false, 8U, 8U, 0x20U);
  invalid.brs_enable = true;
  record_result(506U, -(int32_t)BSP_CANFD_ERR_UNSUPPORTED,
                bsp_canfd_send_async(CANFD_TEST_INSTANCE, &invalid));
  record_result(507U, BSP_CANFD_OK,
                bsp_canfd_send_async(CANFD_TEST_INSTANCE, &tx));
  receive_result = bsp_canfd_receive_sync(CANFD_TEST_INSTANCE, &rx, CANFD_TEST_TIMEOUT_MS);
  record_result(508U, BSP_CANFD_OK, receive_result);
  record_true(509U, (receive_result == BSP_CANFD_OK) && frames_equal(&tx, &rx));
  record_true(510U, wait_for_tx_events(1U, CANFD_TEST_TIMEOUT_MS) &&
                         (s_events.rx_count == 1U));
  reset_driver();
}
#endif

#if CANFD_TEST_CASE_SYNC_IO
/** @brief 601～608：同步收发 64 字节 FD、Classic CAN 和空队列语义。 */
static void test_sync_io(void)
{
  bsp_canfd_frame_t fd_tx = make_frame(0x123U, true, 15U, 64U, 0x30U);
  bsp_canfd_frame_t classic_tx = make_frame(0x123U, false, 8U, 8U, 0x80U);
  bsp_canfd_frame_t rx;
  int32_t receive_result;

  reset_driver();
  record_result(601U, BSP_CANFD_OK, init_loopback());
  record_result(602U, BSP_CANFD_OK,
                bsp_canfd_send_sync(CANFD_TEST_INSTANCE, &fd_tx, CANFD_TEST_TIMEOUT_MS));
  receive_result = bsp_canfd_receive_sync(CANFD_TEST_INSTANCE, &rx, CANFD_TEST_TIMEOUT_MS);
  record_result(603U, BSP_CANFD_OK, receive_result);
  record_true(604U, (receive_result == BSP_CANFD_OK) && frames_equal(&fd_tx, &rx));
  record_result(605U, BSP_CANFD_OK,
                bsp_canfd_send_sync(CANFD_TEST_INSTANCE, &classic_tx, CANFD_TEST_TIMEOUT_MS));
  receive_result = bsp_canfd_receive_sync(CANFD_TEST_INSTANCE, &rx, CANFD_TEST_TIMEOUT_MS);
  record_result(606U, BSP_CANFD_OK, receive_result);
  record_true(607U, (receive_result == BSP_CANFD_OK) && frames_equal(&classic_tx, &rx));
  record_result(608U, -(int32_t)BSP_CANFD_ERR_EMPTY,
                bsp_canfd_receive_sync(CANFD_TEST_INSTANCE, &rx, 0U));
  reset_driver();
}
#endif

#if CANFD_TEST_CASE_SOFTWARE_QUEUE
/** @brief 701～705：连续提交 8 帧并验证自动续发、接收顺序和回调数量。 */
static void test_software_queue(void)
{
  bsp_canfd_frame_t tx[CANFD_TEST_QUEUE_FRAMES];
  bsp_canfd_frame_t rx;
  int32_t submit_result = BSP_CANFD_OK;
  int32_t receive_result = BSP_CANFD_OK;
  bool order_ok = true;
  uint8_t index;

  reset_driver();
  record_result(701U, BSP_CANFD_OK, init_loopback());

  for (index = 0U; index < CANFD_TEST_QUEUE_FRAMES; index++)
  {
    tx[index] = make_frame(0x123U, true, 8U, 8U, (uint8_t)(0xA0U + index));
    if (bsp_canfd_send_async(CANFD_TEST_INSTANCE, &tx[index]) != BSP_CANFD_OK)
    {
      submit_result = -(int32_t)BSP_CANFD_ERR_IO;
      break;
    }
  }
  record_result(702U, BSP_CANFD_OK, submit_result);

  for (index = 0U; index < CANFD_TEST_QUEUE_FRAMES; index++)
  {
    receive_result = bsp_canfd_receive_sync(CANFD_TEST_INSTANCE,
                                             &rx,
                                             CANFD_TEST_TIMEOUT_MS);
    if (receive_result != BSP_CANFD_OK)
    {
      break;
    }
    if (!frames_equal(&tx[index], &rx))
    {
      order_ok = false;
    }
  }
  record_result(703U, BSP_CANFD_OK, receive_result);
  record_true(704U, order_ok && (index == CANFD_TEST_QUEUE_FRAMES));
  record_true(705U, wait_for_tx_events(CANFD_TEST_QUEUE_FRAMES,
                                       CANFD_TEST_TIMEOUT_MS) &&
                         (s_events.rx_count == CANFD_TEST_QUEUE_FRAMES));
  reset_driver();
}
#endif

#if CANFD_TEST_CASE_ERROR_AND_RECOVERY
/** @brief 801～810：错误状态基本语义、恢复路径及过滤器恢复后的闭环收发。 */
static void test_error_and_recovery(void)
{
  bsp_canfd_filter_config_t filter = {0x456U, 0x7FFU, false, 0U};
  bsp_canfd_frame_t tx = make_frame(0x456U, true, 8U, 8U, 0xD0U);
  bsp_canfd_frame_t rx;
  int32_t receive_result;

  reset_driver();
  record_result(801U, 0, (int32_t)bsp_canfd_get_error_state(CANFD_TEST_BAD_INSTANCE));
  record_result(802U, 0, (int32_t)bsp_canfd_get_error_state(CANFD_TEST_INSTANCE));
  record_result(803U, -(int32_t)BSP_CANFD_ERR_NOT_INIT,
                bsp_canfd_recover_bus_off(CANFD_TEST_INSTANCE));
  record_result(804U, BSP_CANFD_OK, init_loopback());
  record_true(805U, state_is_not_bus_off(
                         bsp_canfd_get_error_state(CANFD_TEST_INSTANCE)));
  record_result(806U, BSP_CANFD_OK,
                bsp_canfd_config_filter(CANFD_TEST_INSTANCE, &filter));
  record_result(807U, BSP_CANFD_OK,
                bsp_canfd_recover_bus_off(CANFD_TEST_INSTANCE));
  record_result(808U, BSP_CANFD_OK,
                bsp_canfd_send_sync(CANFD_TEST_INSTANCE, &tx, CANFD_TEST_TIMEOUT_MS));
  receive_result = bsp_canfd_receive_sync(CANFD_TEST_INSTANCE, &rx, CANFD_TEST_TIMEOUT_MS);
  record_result(809U, BSP_CANFD_OK, receive_result);
  record_true(810U, (receive_result == BSP_CANFD_OK) && frames_equal(&tx, &rx));
  reset_driver();
}
#endif

void canfd_test_run_selected(void)
{
  memset((void *)&g_canfd_test_summary, 0, sizeof(g_canfd_test_summary));
  g_canfd_test_summary.build_signature = CANFD_TEST_BUILD_SIGNATURE;
  g_canfd_test_summary.expected_total = CANFD_TEST_EXPECTED_TOTAL;

#if CANFD_TEST_CASE_INIT
  test_init();
#endif
#if CANFD_TEST_CASE_DEINIT
  test_deinit();
#endif
#if CANFD_TEST_CASE_FILTER
  test_filter();
#endif
#if CANFD_TEST_CASE_MODE
  test_mode();
#endif
#if CANFD_TEST_CASE_ASYNC_IO
  test_async_io();
#endif
#if CANFD_TEST_CASE_SYNC_IO
  test_sync_io();
#endif
#if CANFD_TEST_CASE_SOFTWARE_QUEUE
  test_software_queue();
#endif
#if CANFD_TEST_CASE_ERROR_AND_RECOVERY
  test_error_and_recovery();
#endif

  reset_driver();
  g_canfd_test_summary.current_case = 0U;
  g_canfd_test_summary.finished = 1U;
}
