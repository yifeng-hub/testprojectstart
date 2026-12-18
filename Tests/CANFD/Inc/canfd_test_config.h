/*============================================================================
 * File: Tests/CANFD/Inc/canfd_test_config.h
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef CANFD_TEST_CONFIG_H
#define CANFD_TEST_CONFIG_H

/**
 * @file canfd_test_config.h
 * @brief MCXA175裸机CAN FD BSP自动测试开关。
 *
 * CANFD_TEST_ENABLE 为 1 时，main() 上电后只运行一次 BSP 自动测试；
 * 为 0 时，不编译测试调用路径，程序运行最小 0x123 -> 0x321 Echo。
 */
#define CANFD_TEST_ENABLE 0

/* 各测试组可以独立关闭，可定位某一类接口问题。 */
#define CANFD_TEST_CASE_INIT 1
#define CANFD_TEST_CASE_DEINIT 1
#define CANFD_TEST_CASE_FILTER 1
#define CANFD_TEST_CASE_MODE 1
#define CANFD_TEST_CASE_ASYNC_IO 1
#define CANFD_TEST_CASE_SYNC_IO 1
#define CANFD_TEST_CASE_SOFTWARE_QUEUE 1
#define CANFD_TEST_CASE_ERROR_AND_RECOVERY 1

/* 当前版本固定执行 64 条；数组容量与实际用例数一致，避免预留项显示 NOT_RUN。 */
#define CANFD_TEST_MAX_RESULTS 64U
#define CANFD_TEST_EXPECTED_TOTAL 64U

/* Keil Watch 中用来确认板上运行的是本次 FD Abort 修正版。 */
#define CANFD_TEST_BUILD_SIGNATURE 0x56324644UL

/* 内部 Loopback 同步收发和事件等待的统一超时时间。 */
#define CANFD_TEST_TIMEOUT_MS 100U

#endif /* CANFD_TEST_CONFIG_H */
