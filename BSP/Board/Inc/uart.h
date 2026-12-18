/*============================================================================
 * File: BSP/Board/Inc/uart.h
 * Description: This file provides UART initialization and serial communication utility implementations.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef UART_H
#define UART_H
#include "fsl_lpuart_cmsis.h"
#include "fsl_common.h"
#include "fsl_flexio_uart.h"
#define GYRO_UART          UART1
#define GYRO_UART_CLK_FREQ CLOCK_GetIpFreq(kCLOCK_Uart1)
#define GYRO_UART_IRQn     UART1_IRQn
#define GYRO_UART_IRQHandler UART1_IRQHandler

#define GYRO_EN_GPIO       GPIO1
#define GYRO_EN_PORT       PORT1
#define GYRO_EN_PIN        1U   // EN_6050 连接到 P1_1

#define BOARD_DEBUG_UART_INSTANCE   1U
#define BOARD_DEBUG_UART_BAUDRATE 115200U
#define BOARD_DEBUG_UART_TYPE     kSerialPort_Uart
#define BOARD_DEBUG_UART_CLK_FREQ 12000000U
#define DEMO_LPUART_CLK_FREQ   CLOCK_GetLpuartClkFreq(2u)

#define ARM_USART_EVENT_SEND_COMPLETE       (1UL << 0)  ///< Send completed; however USART may still transmit data
#define ARM_USART_EVENT_RECEIVE_COMPLETE    (1UL << 1)  ///< Receive completed

#define FLEXIO_CLOCK_FREQUENCY CLOCK_GetFlexioClkFreq()



/** @brief Configure the gyro power-enable pin. / 配置陀螺仪电源使能引脚。 */
void BOARD_InitGyroPower(void);
/** @brief Initialize the board's gyro UART interface. / 初始化开发板陀螺仪 UART 接口。 */
void BOARD_InitGyroUART(void);
/** @brief Enable gyro power in the screen-side board setup. / 在屏幕侧板级初始化中使能陀螺仪电源。 */
void screen_InitGyroPower(void);
/** @brief Initialize FLEXIO UART and start buffered reception. / 初始化 FLEXIO UART 并启动缓冲接收。 */
uint8_t flexio_uart_Init(void);

#endif