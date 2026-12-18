/*============================================================================
 * File: BSP/Drivers/SPI/Inc/bsp_spi_cfg.h
 * Description: This file implements the SPI peripheral driver and communication data transfer routines.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_SPI_CFG_H
#define BSP_SPI_CFG_H

#include "fsl_clock.h"
#include "fsl_lpspi.h"

/**
 * @file bsp_spi_cfg.h
 * @brief MCXA175自制板LPSPI1硬件资源和固定通信参数。
 *
 * - P3_11：LPSPI1_PCS0；
 * -  P3_8：LPSPI1_SDO/MOSI；
 * -  P3_9：LPSPI1_SDI/MISO；
 * - P3_10：LPSPI1_SCK；
 *
 * 以上引脚连接到原理图的外部SPI编码器接口，当前阶段只编译驱动，
 * 不在正常程序中初始化LPSPI1。
 */

/** @brief 固定使用LPSPI1。 */
#define BSP_SPI_BASE (LPSPI1)

/** @brief CLOCK_GetLpspiClkFreq()使用的LPSPI实例编号。 */
#define BSP_SPI_INSTANCE_ID (1U)

/** @brief 读取板级初始化完成后的LPSPI1实际输入时钟。 */
#define BSP_SPI_CLOCK_FREQ_HZ (CLOCK_GetLpspiClkFreq(BSP_SPI_INSTANCE_ID))

/** @brief 500 kbit/s。 */
#define BSP_SPI_BAUD_RATE_HZ (500000U)

/** @brief 第一版固定使用8位数据帧。 */
#define BSP_SPI_BITS_PER_FRAME (8U)

/** @brief 主机初始化阶段选择硬件PCS0。 */
#define BSP_SPI_INIT_PCS (kLPSPI_Pcs0)

/** @brief 每次同步传输阶段选择硬件PCS0。 */
#define BSP_SPI_TRANSFER_PCS (kLPSPI_MasterPcs0)

/** @brief PCS0有效电平为低电平。 */
#define BSP_SPI_PCS_POLARITY (kLPSPI_PcsActiveLow)

/** @brief Mode 0的时钟极性：SCK空闲时保持低电平。 */
#define BSP_SPI_CLOCK_POLARITY (kLPSPI_ClockPolarityActiveHigh)

/** @brief Mode 0的时钟相位：在第一个有效边沿采样数据。 */
#define BSP_SPI_CLOCK_PHASE (kLPSPI_ClockPhaseFirstEdge)

/** @brief 第一版固定最高有效位先发送。 */
#define BSP_SPI_SHIFT_DIRECTION (kLPSPI_MsbFirst)

/** @brief 只接收时由主机发送的占位字节。 */
#define BSP_SPI_DUMMY_DATA (0xFFU)

/** @brief 一秒包含的纳秒数，用于计算PCS和SCK之间的安全延时。 */
#define BSP_SPI_NANOSECONDS_PER_SECOND (1000000000UL)

//** @brief 等待LPSPI传输完成时的最大轮询次数。 **//
#define BSP_SPI_COMPLETE_WAIT_COUNT (1000000UL)

/**
 * @brief PCS到SCK、最后一个SCK到PCS以及字节间的统一延时。
 *
 * 延时设置为一个SCK周期的一半，与NXP polling_b2b_transfer主机示例一致。
 */
#define BSP_SPI_SIGNAL_DELAY_NS \
  (BSP_SPI_NANOSECONDS_PER_SECOND / (BSP_SPI_BAUD_RATE_HZ * 2UL))

/**
 * @brief 同步传输控制标志。
 *
 * kLPSPI_MasterPcsContinuous保证一次多字节调用期间PCS0连续有效，避免
 * 从设备把每个字节误认为独立命令。
 */
#define BSP_SPI_TRANSFER_FLAGS \
  ((uint32_t)BSP_SPI_TRANSFER_PCS | (uint32_t)kLPSPI_MasterPcsContinuous)

#endif /* BSP_SPI_CFG_H */

