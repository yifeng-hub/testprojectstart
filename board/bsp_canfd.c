#include "bsp_canfd.h"

#include <string.h>

#include "peripherals.h"
#include "pin_mux.h"
#include "fsl_flexcan.h"
#include "fsl_gpio.h"

#include "FreeRTOS.h"
#include "task.h"

#define CANFD_MB_FLAG_MASK(mb)   ((uint64_t)1U << (mb))

void BSP_CanFd_SetEnable(bool enable)
{
    /* P1_10 (CAN0_SET): 0 = 正常使能, 1 = 待机/关闭 */
    GPIO_PinWrite(BOARD_INITDEBUG_UARTPINS_CAN0_SET_GPIO,
                  BOARD_INITDEBUG_UARTPINS_CAN0_SET_PIN,
                  enable ? 0U : 1U);
}

void BSP_CanFd_Init(void)
{
    /* 使能外部 CAN 收发器 */
    BSP_CanFd_SetEnable(true);

    /* 全局掩码清零：接收任意 11 位标准帧 ID（默认掩码仅匹配 0x000） */
    FLEXCAN_SetRxMbGlobalMask(CAN0_PERIPHERAL, 0U);

    /* 清理可能残留的邮箱中断标志并确保收发邮箱就绪 */
    FLEXCAN_ClearMbStatusFlags(CAN0_PERIPHERAL, CANFD_MB_FLAG_MASK(CANFD_TX_MB_IDX));
    FLEXCAN_ClearMbStatusFlags(CAN0_PERIPHERAL, CANFD_MB_FLAG_MASK(CANFD_RX_MB_IDX));
    FLEXCAN_SetFDTxMbConfig(CAN0_PERIPHERAL, CANFD_TX_MB_IDX, true);
}

uint8_t BSP_CanFd_LenToDlc(uint8_t len)
{
    if (len <= 8U)
    {
        return len;
    }
    if (len <= 12U)
    {
        return (uint8_t)kFLEXCAN_12BperFrame;
    }
    if (len <= 16U)
    {
        return (uint8_t)kFLEXCAN_16BperFrame;
    }
    if (len <= 20U)
    {
        return (uint8_t)kFLEXCAN_20BperFrame;
    }
    if (len <= 24U)
    {
        return (uint8_t)kFLEXCAN_24BperFrame;
    }
    if (len <= 32U)
    {
        return (uint8_t)kFLEXCAN_32BperFrame;
    }
    if (len <= 48U)
    {
        return (uint8_t)kFLEXCAN_48BperFrame;
    }
    return (uint8_t)kFLEXCAN_64BperFrame;
}

uint8_t BSP_CanFd_DlcToLen(uint8_t dlc)
{
    static const uint8_t kDlcToBytes[16] = {
        0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U,
        8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
    };

    return (dlc < 16U) ? kDlcToBytes[dlc] : 64U;
}

/**
 * @brief  通过 CAN0 的发送邮箱阻塞发送一帧 CAN FD 报文
 *
 * 发送流程：
 *   1. 校验参数：长度不能超过 CAN FD 最大 64 字节，且长度非 0 时 data 不能为空；
 *   2. 组装 flexcan_fd_frame_t：
 *        - id：根据 is_ext 选择 29 位扩展帧 ID 或 11 位标准帧 ID；
 *        - edl = 1 表示 CAN FD 帧，brs 控制数据段是否使用更高波特率；
 *        - len（字节数）通过 BSP_CanFd_LenToDlc() 转换为 CAN FD 的 DLC 编码；
 *   3. 按硬件大端字节序填充 dataW：
 *        byte[0] 放在 dataWord[0][31:24]，byte[3] 放在 dataWord[0][7:0]，
 *        不足一个 DLC 长度的部分补 0；
 *   4. 清除发送邮箱 TX MB 的旧中断标志后写入帧数据；
 *   5. 等待发送完成：
 *        - timeout_ms == 0：仅把帧放入邮箱后立即返回，不等待总线发送成功；
 *        - 调度器已运行时：以 1 tick 为单位轮询 TX MB 标志，超时后复位发送邮箱
 *          并返回 kStatus_Timeout，避免后续发送误判为忙；
 *        - 调度器未运行时：用 SDK_DelayAtLeastUs(1000) 做 1ms 级轮询等待；
 *   6. 发送成功后清除 TX MB 标志并返回 kStatus_Success。
 *
 * @param  id          报文标识符（标准帧 11 位 / 扩展帧 29 位）
 * @param  is_ext      true = 扩展帧，false = 标准帧
 * @param  data        待发送数据缓冲区，len 为 0 时可为 NULL
 * @param  len         待发送数据长度（字节），最大 CANFD_MAX_PAYLOAD_LEN(64)
 * @param  brs         true = 数据段启用位速率切换（BRS），false = 不启用
 * @param  timeout_ms  等待发送完成的超时时间（ms）；0 表示不等待
 *
 * @return kStatus_Success          发送成功或已写入邮箱（timeout_ms == 0）
 *         kStatus_InvalidArgument  长度超限或 data 为空但 len > 0
 *         kStatus_FLEXCAN_...      写入发送邮箱失败，错误码透传
 *         kStatus_Timeout          等待发送完成超时
 */
status_t BSP_CanFd_Send(uint32_t id,
                        bool is_ext,
                        const uint8_t *data,
                        uint8_t len,
                        bool brs,
                        uint32_t timeout_ms)
{
    if ((len > CANFD_MAX_PAYLOAD_LEN) || ((len > 0U) && (data == NULL)))
    {
        return kStatus_InvalidArgument;
    }

    flexcan_fd_frame_t frame;
    (void)memset(&frame, 0, sizeof(frame));

    frame.id     = is_ext ? FLEXCAN_ID_EXT(id) : FLEXCAN_ID_STD(id);
    frame.format = is_ext ? (uint32_t)kFLEXCAN_FrameFormatExtend : (uint32_t)kFLEXCAN_FrameFormatStandard;
    frame.type   = (uint32_t)kFLEXCAN_FrameTypeData;
    frame.edl    = 1U;
    frame.brs    = brs ? 1U : 0U;
    frame.length = BSP_CanFd_LenToDlc(len);

    /*
     * peripherals.c 中 CAN0_config.payloadEndianness = kFLEXCAN_bigEndian：
     * FlexCAN 硬件按大端字节序从每个 32-bit dataWord 的高字节向低字节发送，
     * 即 byte[0] 位于 dataWord[0][31:24]，byte[3] 位于 dataWord[0][7:0]。
     */
    uint8_t padded[CANFD_MAX_PAYLOAD_LEN];
    (void)memset(padded, 0, sizeof(padded));
    if (len > 0U)
    {
        (void)memcpy(padded, data, len);
    }

    uint8_t wire_len = BSP_CanFd_DlcToLen((uint8_t)frame.length);
    uint8_t word_cnt = (uint8_t)((wire_len + 3U) / 4U);
    for (uint8_t w = 0U; w < word_cnt; w++)
    {
        uint8_t base = (uint8_t)(w * 4U);
        frame.dataWord[w] = ((uint32_t)padded[base + 0U] << 24U) |
                            ((uint32_t)padded[base + 1U] << 16U) |
                            ((uint32_t)padded[base + 2U] << 8U)  |
                            ((uint32_t)padded[base + 3U]);
    }

    uint64_t tx_mask = CANFD_MB_FLAG_MASK(CANFD_TX_MB_IDX);
    FLEXCAN_ClearMbStatusFlags(CAN0_PERIPHERAL, tx_mask);

    status_t status = FLEXCAN_WriteFDTxMb(CAN0_PERIPHERAL, CANFD_TX_MB_IDX, &frame);
    if (status != kStatus_Success)
    {
        return status;
    }

    if (timeout_ms == 0U)
    {
        return kStatus_Success;
    }

    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        TickType_t start_tick   = xTaskGetTickCount();
        TickType_t timeout_tick = pdMS_TO_TICKS(timeout_ms);
        if (timeout_tick == 0U)
        {
            timeout_tick = 1U;
        }

        while (FLEXCAN_GetMbStatusFlags(CAN0_PERIPHERAL, tx_mask) == 0U)
        {
            if ((xTaskGetTickCount() - start_tick) >= timeout_tick)
            {
                /* 总线无应答超时：复位发送邮箱，避免后续发送一直报忙 */
                FLEXCAN_SetFDTxMbConfig(CAN0_PERIPHERAL, CANFD_TX_MB_IDX, true);
                FLEXCAN_ClearMbStatusFlags(CAN0_PERIPHERAL, tx_mask);
                return kStatus_Timeout;
            }
            vTaskDelay(1U);
        }
    }
    else
    {
        uint32_t elapsed_ms = 0U;
        while (FLEXCAN_GetMbStatusFlags(CAN0_PERIPHERAL, tx_mask) == 0U)
        {
            if (elapsed_ms >= timeout_ms)
            {
                FLEXCAN_SetFDTxMbConfig(CAN0_PERIPHERAL, CANFD_TX_MB_IDX, true);
                FLEXCAN_ClearMbStatusFlags(CAN0_PERIPHERAL, tx_mask);
                return kStatus_Timeout;
            }
            SDK_DelayAtLeastUs(1000U, SystemCoreClock);
            elapsed_ms++;
        }
    }

    FLEXCAN_ClearMbStatusFlags(CAN0_PERIPHERAL, tx_mask);
    return kStatus_Success;
}

bool BSP_CanFd_Receive(uint32_t *id, bool *is_ext, uint8_t *data, uint8_t *len)
{
    uint64_t rx_mask = CANFD_MB_FLAG_MASK(CANFD_RX_MB_IDX);
    if (FLEXCAN_GetMbStatusFlags(CAN0_PERIPHERAL, rx_mask) == 0U)
    {
        return false;
    }

    flexcan_fd_frame_t frame;
    status_t status = FLEXCAN_ReadFDRxMb(CAN0_PERIPHERAL, CANFD_RX_MB_IDX, &frame);
    FLEXCAN_ClearMbStatusFlags(CAN0_PERIPHERAL, rx_mask);

    if ((status != kStatus_Success) && (status != kStatus_FLEXCAN_RxOverflow))
    {
        return false;
    }

    bool ext = (frame.format == (uint32_t)kFLEXCAN_FrameFormatExtend);
    uint8_t byte_len = BSP_CanFd_DlcToLen((uint8_t)frame.length);

    if (is_ext != NULL)
    {
        *is_ext = ext;
    }
    if (id != NULL)
    {
        *id = ext ? (frame.id & 0x1FFFFFFFU) : ((frame.id >> CAN_ID_STD_SHIFT) & 0x7FFU);
    }
    if (len != NULL)
    {
        *len = byte_len;
    }
    if (data != NULL)
    {
        for (uint8_t i = 0U; i < byte_len; i++)
        {
            uint32_t word = frame.dataWord[i / 4U];
            uint8_t shift = (uint8_t)(24U - ((i % 4U) * 8U));
            data[i] = (uint8_t)((word >> shift) & 0xFFU);
        }
    }

    return true;
}
