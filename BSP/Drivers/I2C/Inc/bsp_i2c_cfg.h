/*============================================================================
 * File: BSP/Drivers/I2C/Inc/bsp_i2c_cfg.h
 * Description: This file implements the I2C peripheral driver and bus communication routines.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_I2C_CFG_H
#define BSP_I2C_CFG_H

#include "fsl_clock.h"
#include "fsl_lpi2c.h"

/* X1_NXP_1114 routes LPI2C2 to the onboard ICM-42688-P. */
#define BSP_I2C_BASE (LPI2C2)
#define BSP_I2C_INSTANCE_ID (2U)
#define BSP_I2C_IRQn (LPI2C2_IRQn)
#define BSP_I2C_CLOCK_FREQ_HZ (CLOCK_GetLpi2cClkFreq(BSP_I2C_INSTANCE_ID))

/* Standard-mode timing for the board's 4.7 kOhm pull-ups. */
#define BSP_I2C_BAUD_RATE_HZ (100000U)
#define BSP_I2C_PIN_LOW_TIMEOUT_NS (10000000UL)

#endif /* BSP_I2C_CFG_H */
