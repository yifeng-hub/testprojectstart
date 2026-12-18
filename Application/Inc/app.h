/*============================================================================
 * File: Application/Inc/app.h
 * Description: This file contains the implementation or declarations for the app module.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef APP_H
#define APP_H

/**
 * @file app.h
 * @brief 初始化声明。
 */
 
#define DEMO_USART             Driver_USART1
#define DEMO_LPUART_CLK_FREQ   CLOCK_GetLpuartClkFreq(2u)

/**
 * @brief Initialize system clocks, LED, SysTick, and WWDT0 clocking.
 * @brief 初始化系统时钟、LED、SysTick和WWDT0时钟。
 */
void BOARD_InitHardware(void);

#endif /* APP_H */
