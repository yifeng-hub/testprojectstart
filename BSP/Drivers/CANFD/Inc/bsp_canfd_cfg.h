/*============================================================================
 * File: BSP/Drivers/CANFD/Inc/bsp_canfd_cfg.h
 * Description: This file implements the CAN FD peripheral driver and driver configuration interfaces.
 * Description (Chinese): 该文件实现 CAN FD 外设驱动及配置接口。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_CANFD_CFG_H
#define BSP_CANFD_CFG_H

#include "fsl_clock.h"
#include "fsl_flexcan.h"

/**
 * @file bsp_canfd_cfg.h
 * @brief CAN FD 硬件资源和默认参数。
 *
 */

/* MCXA175自制板使用CAN0：P1_2为TX，P1_3为RX。 */
#define BSP_CANFD_BASE CAN0
#define BSP_CANFD_IRQn CAN0_IRQn
#define BSP_CANFD_INSTANCE_ID 0U
#define BSP_CANFD_CLOCK_FREQ CLOCK_GetFlexcanClkFreq(BSP_CANFD_INSTANCE_ID)

/* CAN FD默认通信参数。 */
#define BSP_CANFD_NOMINAL_BIT_RATE 1000000U
#define BSP_CANFD_DATA_BIT_RATE 5000000U
#define BSP_CANFD_BRS_ENABLE 1U                  //初始化控制器时，允许CAN FD使用BRS
#define BSP_CANFD_CONTROLLER_BRS_ENABLE true     //构造具体报文时，决定该帧是否设置BRS字段

/* Mailbox 0 接收，Mailbox 1 发送；每个 Mailbox 支持最大 64 字节载荷。 */
#define BSP_CANFD_MB_PAYLOAD_SIZE kFLEXCAN_64BperMB
#define BSP_CANFD_RX_MB_INDEX 0U
#define BSP_CANFD_TX_MB_INDEX 1U

/* 主控接收全部 ID，按协议解析电机反馈与本机升级服务。 */
#define BSP_CANFD_RX_ID 0x123U
/* 零掩码，不在硬件执行 ID 滤波。 */
#define BSP_CANFD_RX_ACCEPT_ALL_MASK 0U
#define BSP_CANFD_STANDARD_ID_MASK FLEXCAN_RX_MB_STD_MASK(0x7FFU, 0U, 0U)

/* RX 队列最多保存 8 帧，满时丢弃新到帧；第三步再进行压力与溢出测试。 */
#define BSP_CANFD_RX_QUEUE_LENGTH 32U

/* TX 软件等待队列最多保存 8 帧，不包含当前已经交给硬件的那一帧。 */
#define BSP_CANFD_TX_QUEUE_LENGTH 32U

#endif /* BSP_CANFD_CFG_H */
