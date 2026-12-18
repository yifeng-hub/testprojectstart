/*============================================================================
 * File: BSP/Drivers/ADC/Inc/bsp_adc_cfg.h
 * Description: This file implements the ADC peripheral driver and conversion helper functions.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_ADC_CFG_H
#define BSP_ADC_CFG_H

#include "fsl_clock.h"
#include "fsl_inputmux_connections.h"
#include "fsl_lpadc.h"

/** @brief 固定使用ADC0。 */
#define BSP_ADC_BASE (ADC0)
#define BSP_ADC_IRQN (ADC0_IRQn)

/** @brief ADC0使用12MHz FRO低频分频时钟。 */
#define BSP_ADC_CLOCK_DIVIDER (1U)
#define BSP_ADC_CLOCK_ATTACH (kFRO_LF_DIV_to_ADC)

/** @brief ADC0 Trigger 0由FLEXPWM1 SM0 OUT_TRIG0驱动。 */
#define BSP_ADC_TRIGGER_ID (0U)
#define BSP_ADC_TRIGGER_CONNECTION \
  (kINPUTMUX_Pwm1Sm0OutTrig0ToAdc0Trigger)

/** @brief U、V、W三路ADC Command及自制板实际输入通道。 */
#define BSP_ADC_U_COMMAND_ID (1U)
#define BSP_ADC_V_COMMAND_ID (2U)
#define BSP_ADC_W_COMMAND_ID (3U)
#define BSP_ADC_U_CHANNEL (20U) /* IA_OUT：P1_4/ADC0_A20。 */
#define BSP_ADC_V_CHANNEL (21U) /* IB_OUT：P1_5/ADC0_A21。 */
#define BSP_ADC_W_CHANNEL (22U) /* IC_OUT：P1_6/ADC0_A22。 */

#endif /* BSP_ADC_CFG_H */
