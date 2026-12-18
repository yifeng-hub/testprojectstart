/*============================================================================
 * File: Application/Src/canfd_local_update.c
 * Description: This file implements local firmware update handling, verification logic, and flash update state transitions.
 * Description (Chinese): 该文件实现本地固件更新、版本校验和 Flash 更新状态管理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "canfd_local_update.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "ota_storage.h"
#include "bsp_flash.h"
#include "fsl_common.h"

#define FLAG_ACK (1U << 0U)
#define LOCAL_BLOCK_SIZE 48U
#define LOCAL_REPLY_LENGTH 16U

typedef struct
{
    bool active;
    bool erased;
    bool verified;
    bool activation_pending;
    bool cache_valid;
    bool reply_pending;
    uint32_t session;
    uint32_t size;
    uint32_t crc;
    uint32_t version;
    uint32_t next_block;
    bsp_canfd_frame_t last_request;
    bsp_canfd_frame_t last_reply;
    bsp_canfd_frame_t reply;
    canfd_master_send_t send;
    void *user;
} local_update_t;

static local_update_t s_local;

/* Decode one little-endian 16-bit value / 解码一个小端 16 位数值 */
static uint16_t get_u16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}
/* Decode one little-endian 32-bit value / 解码一个小端 32 位数值 */
static uint32_t get_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) | ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}
/* Encode one 32-bit value in little-endian order / 按小端序编码一个 32 位数值 */
static void put_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}
/* Check that all bytes in a reserved or padding range are zero / 检查保留区或填充区中的字节是否全为零 */
static bool zero_bytes(const uint8_t *data, uint32_t length)
{
    uint32_t index; /* Current byte offset in the range / 当前检查的字节偏移 */
    for (index = 0U; index < length; index++)
    {
        if (data[index] != 0U)
        {
            return false;
        }
    }
    return true;
}

/* Validate OTA metadata and initialize a new local update session / 校验 OTA 元数据并初始化新的本地升级会话 */
static uint8_t validate_start(const bsp_canfd_frame_t *frame, bool may_start)
{
    ota_boot_record_t record; /* Current boot metadata and active image version / 当前启动记录及已生效镜像版本 */
    uint32_t size; /* Requested image size in bytes / 请求升级镜像的字节数 */
    uint32_t version; /* Requested image semantic version / 请求升级镜像的版本号 */
    if ((frame->data_len != 32U) || (frame->data[1] != FLAG_ACK) ||
        (get_u16(&frame->data[16]) != LOCAL_BLOCK_SIZE) || !zero_bytes(&frame->data[23], 9U))
    {
        return 9U;
    }
    if (!may_start || s_local.active || s_local.activation_pending || !OTA_RecordLoad(&record) ||
        (record.state != OTA_BOOT_CLEAN))
    {
        return 10U;
    }
    size = get_u32(&frame->data[8]);
    version =
        ((uint32_t)frame->data[20] << 16U) | ((uint32_t)frame->data[21] << 8U) | frame->data[22];
    if ((get_u32(&frame->data[4]) == 0U) || (size < 8U) || (size > OTA_SLOT_SIZE) ||
        (get_u16(&frame->data[18]) != (size + LOCAL_BLOCK_SIZE - 1U) / LOCAL_BLOCK_SIZE))
    {
        return 9U;
    }
    return (version <= record.active_version) ? 7U : 0U;
}

bool CANFD_LocalUpdateCanPrepare(const bsp_canfd_frame_t *frame)
{
    return (frame != NULL) && (frame->id == CANFD_LOCAL_UPDATE_REQUEST_ID) &&
           !frame->is_extended_id && !frame->is_remote_frame && frame->fd_format && frame->brs_enable &&
           (frame->dlc == 13U) && (frame->data[0] == CANFD_CMD_OTA_START) &&
           !s_local.reply_pending && (validate_start(frame, true) == 0U);
}

static uint8_t begin_update(const bsp_canfd_frame_t *frame, bool may_start)
{
    const uint8_t result = validate_start(frame, may_start);
    if (result != 0U)
    {
        return result;
    }
    s_local.session = get_u32(&frame->data[4]);
    s_local.size = get_u32(&frame->data[8]);
    s_local.crc = get_u32(&frame->data[12]);
    s_local.version = ((uint32_t)frame->data[20] << 16U) |
                      ((uint32_t)frame->data[21] << 8U) | frame->data[22];
    s_local.next_block = 0U;
    s_local.active = true;
    s_local.erased = false;
    s_local.verified = false;
    return 0U;
}

/* Erase the inactive update slot before writing its first block / 写入首个数据块前擦除非活动升级槽 */
static uint8_t erase_update(void)
{
    uint32_t offset; /* Offset of the flash sector currently being erased / 当前擦除 Flash 扇区的偏移 */
    if (s_local.verified || (s_local.next_block != 0U))
    {
        return 10U;
    }
    if (s_local.erased)
    {
        return 0U;
    }
    /* 逐扇区擦除，绝不触及 App、Bootloader 或升级记录。 */
    for (offset = 0U; offset < OTA_SLOT_SIZE; offset += OTA_SECTOR_SIZE)
    {
        if (bsp_flash_erase(OTA_UPDATE_BASE + offset, OTA_SECTOR_SIZE) != BSP_FLASH_OK)
        {
            return 4U;
        }
    }
    s_local.erased = true;
    return 0U;
}

/* Validate, write, and read back one sequential OTA data block / 校验、写入并回读校验一个顺序 OTA 数据块 */
static uint8_t write_block(const bsp_canfd_frame_t *frame)
{
    uint8_t buffer[LOCAL_BLOCK_SIZE]; /* Flash-aligned staging buffer for the block / 用于数据块 Flash 对齐写入的暂存缓冲区 */
    uint32_t index; /* Block number received in the frame / 帧中携带的数据块序号 */
    uint32_t offset; /* Byte offset of this block in the image / 当前数据块在镜像中的字节偏移 */
    uint32_t expected; /* Required payload length for this block / 当前数据块应包含的有效长度 */
    uint32_t write_length; /* Flash write length rounded up to write granularity / 按 Flash 写粒度向上取整后的写入长度 */
    uint16_t length; /* Actual payload length reported by the frame / 帧报告的实际数据长度 */
    if ((frame->data_len != 64U) || (frame->data[1] != 0U))
    {
        return 9U;
    }
    if (!s_local.erased || s_local.verified)
    {
        return 10U;
    }
    index = get_u32(&frame->data[8]);
    length = get_u16(&frame->data[12]);
    if ((index != s_local.next_block) ||
        (index >= (s_local.size + LOCAL_BLOCK_SIZE - 1U) / LOCAL_BLOCK_SIZE))
    {
        return 2U;
    }
    offset = index * LOCAL_BLOCK_SIZE;
    expected = s_local.size - offset;
    if (expected > LOCAL_BLOCK_SIZE)
    {
        expected = LOCAL_BLOCK_SIZE;
    }
    if ((length != expected) || !zero_bytes(&frame->data[14U + length], LOCAL_BLOCK_SIZE - length))
    {
        return 9U;
    }
    if (CANFD_ProtocolCRC16(&frame->data[4], 58U) != get_u16(&frame->data[62]))
    {
        return 3U;
    }
    write_length = ((uint32_t)length + BSP_FLASH_WRITE_SIZE - 1U) / BSP_FLASH_WRITE_SIZE *
                   BSP_FLASH_WRITE_SIZE;
    memset(buffer, BSP_FLASH_ERASED_VALUE, sizeof(buffer));
    memcpy(buffer, &frame->data[14], length);
    if (bsp_flash_write(OTA_UPDATE_BASE + offset, buffer, write_length) != BSP_FLASH_OK)
    {
        return 5U;
    }
    if ((bsp_flash_read(OTA_UPDATE_BASE + offset, buffer, length) != BSP_FLASH_OK) ||
        (memcmp(buffer, &frame->data[14], length) != 0))
    {
        return 5U;
    }
    s_local.next_block++;
    return 0U;
}

/* Validate transfer completion, image vector table, and image CRC / 校验传输完整性、镜像向量表及镜像 CRC */
static uint8_t verify_update(const bsp_canfd_frame_t *frame)
{
    uint32_t actual_crc; /* CRC recomputed from the image stored in flash / 从 Flash 镜像重新计算得到的 CRC */
    if ((frame->data_len != 16U) || (frame->data[1] != FLAG_ACK) ||
        (get_u32(&frame->data[8]) != s_local.size) || (get_u32(&frame->data[12]) != s_local.crc))
    {
        return 9U;
    }
    if (!s_local.erased ||
        (s_local.next_block != (s_local.size + LOCAL_BLOCK_SIZE - 1U) / LOCAL_BLOCK_SIZE))
    {
        return 2U;
    }
    /* 从 Flash 重新读取，校验仅覆盖 ImageSize 个字节，不含末包填充。 */
    if (!OTA_VectorValid(OTA_UPDATE_BASE, s_local.size))
    {
        return 9U;
    }
    if (!OTA_ImageCRC(OTA_UPDATE_BASE, s_local.size, &actual_crc))
    {
        return 5U;
    }
    s_local.verified = (actual_crc == s_local.crc);
    return s_local.verified ? 0U : 6U;
}

/* Dispatch one validated local-update command to its operation handler / 将一条已校验的本地升级命令分派给对应处理函数 */
static uint8_t dispatch_update(const bsp_canfd_frame_t *frame, bool may_start)
{
    uint8_t command = frame->data[0]; /* OTA command identifier / OTA 命令标识 */
    if (command == CANFD_CMD_OTA_START)
    {
        return begin_update(frame, may_start);
    }
    if ((frame->data_len < 8U) || !s_local.active || (get_u32(&frame->data[4]) != s_local.session))
    {
        return 1U;
    }
    if (s_local.activation_pending)
    {
        return 10U;
    }
    if (command == CANFD_CMD_OTA_DATA)
    {
        return write_block(frame);
    }
    if (command == CANFD_CMD_OTA_VERIFY)
    {
        return verify_update(frame);
    }
    if ((frame->data_len != 8U) || (frame->data[1] != FLAG_ACK))
    {
        return 9U;
    }
    switch (command)
    {
    case CANFD_CMD_OTA_ERASE:
        return erase_update();
    case CANFD_CMD_OTA_QUERY:
        return 0U;
    case CANFD_CMD_OTA_ABORT:
        s_local.active = false;
        return 0U;
    case CANFD_CMD_OTA_ACTIVATE:
        if (!s_local.verified)
        {
            return 10U;
        }
        if (!OTA_StageImage(s_local.size, s_local.crc, s_local.version, s_local.session))
        {
            return 5U;
        }
        s_local.activation_pending = true;
        return 0U;
    default:
        return 12U;
    }
}

/* Reset local-update state and install the response sender / 重置本地升级状态并设置响应发送回调 */
void CANFD_LocalUpdateInit(canfd_master_send_t send, void *user)
{
    memset(&s_local, 0, sizeof(s_local));
    s_local.send = send;
    s_local.user = user;
}

/* Validate requests, handle duplicates, and build a cached OTA reply / 校验请求、处理重复帧并生成缓存的 OTA 响应 */
void CANFD_LocalUpdateReceive(const bsp_canfd_frame_t *frame, bool may_start)
{
    uint8_t result; /* Command result encoded in the OTA response / 写入 OTA 响应的命令处理结果 */
    uint16_t delta; /* Sequence distance from the last accepted request / 与上一条已接受请求之间的序号差 */
    static const uint8_t lengths[16] = {0U, 1U,  2U,  3U,  4U,  5U,  6U,  7U,
                                        8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U}; /* Payload size represented by each DLC / 各 DLC 对应的数据长度 */
    if ((frame == NULL) || (frame->id != CANFD_LOCAL_UPDATE_REQUEST_ID) || frame->is_extended_id ||
        frame->is_remote_frame || !frame->fd_format || !frame->brs_enable || (frame->dlc > 15U) ||
        (frame->data_len != lengths[frame->dlc]) || (frame->data_len < 4U))
    {
        return;
    }
    /* 上一条响应仍未进入 BSP 发送队列时，不执行新请求，发送端会有界重试。 */
    if (s_local.reply_pending)
    {
        return;
    }
    if ((frame->data[0] == CANFD_CMD_OTA_START) && !s_local.active)
    {
        s_local.cache_valid = false;
    }
    result = 0U;
    if (s_local.cache_valid)
    {
        delta = (uint16_t)(get_u16(&frame->data[2]) - get_u16(&s_local.last_request.data[2]));
        if ((delta == 0U) && (frame->data_len == s_local.last_request.data_len) &&
            (memcmp(frame->data, s_local.last_request.data, frame->data_len) == 0))
        {
            s_local.reply = s_local.last_reply;
            s_local.reply_pending = true;
            return;
        }
        if ((delta == 0U) || (delta >= 0x8000U))
        {
            result = 2U;
        }
    }
    if (result == 0U)
    {
        result = dispatch_update(frame, may_start);
    }
    memset(&s_local.reply, 0, sizeof(s_local.reply));
    s_local.reply.id = CANFD_LOCAL_UPDATE_RESPONSE_ID;
    s_local.reply.fd_format = true;
    s_local.reply.brs_enable = true;
    s_local.reply.dlc = 10U;
    s_local.reply.data_len = LOCAL_REPLY_LENGTH;
    s_local.reply.data[0] = (result == 0U) ? CANFD_CMD_OTA_ACK : CANFD_CMD_OTA_NACK;
    s_local.reply.data[1] = frame->data[0];
    memcpy(&s_local.reply.data[2], &frame->data[2], 2U);
    if (frame->data_len >= 8U)
    {
        memcpy(&s_local.reply.data[4], &frame->data[4], 4U);
    }
    if ((frame->data[0] == CANFD_CMD_OTA_DATA) && (frame->data_len >= 12U))
    {
        memcpy(&s_local.reply.data[8], &frame->data[8], 4U);
    }
    if (frame->data[0] == CANFD_CMD_OTA_QUERY)
    {
        put_u32(&s_local.reply.data[8], s_local.next_block);
    }
    s_local.reply.data[12] = result;
    if (result == 0U)
    {
        s_local.cache_valid = true;
        s_local.last_request = *frame;
        s_local.last_reply = s_local.reply;
    }
    s_local.reply_pending = true;
}

/* Submit the pending reply and complete activation when the bus is idle / 提交待发送响应，并在总线空闲时完成激活流程 */
void CANFD_LocalUpdateProcess(bool bus_tx_idle)
{
    if (s_local.reply_pending)
    {
        if ((s_local.send != NULL) && s_local.send(&s_local.reply, s_local.user))
        {
            s_local.reply_pending = false;
        }
        return;
    }
    if (s_local.activation_pending && bus_tx_idle)
    {
        /* ACK 的硬件发送完成后再复位，保证升级发送方能收到激活结果。 */
        NVIC_SystemReset();
    }
}

/* Report whether local update blocks other application traffic / 判断本地升级是否正在阻止其他应用流量 */
bool CANFD_LocalUpdateBusy(void)
{
    return s_local.active || s_local.activation_pending;
}

/* Requeue the cached activation response after bus-off recovery / Bus-Off 恢复后重新排队缓存的激活响应 */
void CANFD_LocalUpdateRetryReply(void)
{
    /* Bus-Off 恢复会清空 BSP 队列，激活响应必须重新提交后才允许复位。 */
    if (s_local.activation_pending && s_local.cache_valid)
    {
        s_local.reply = s_local.last_reply;
        s_local.reply_pending = true;
    }
}
