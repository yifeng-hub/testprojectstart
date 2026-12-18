/*============================================================================
 * File: Bootloader/Common/ota_storage.c
 * Description: This file manages OTA storage layout, metadata, and image persistence logic.
 * Description (Chinese): 该文件管理 OTA 存储布局、元数据和固件镜像保存逻辑。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "ota_storage.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "bsp_flash.h"

#define RECORD_SIZE 128U
#define RECORD_MAGIC 0x4F544131UL
#define RECORD_SCHEMA 2U
#define RECORD_COMMIT 0x434F4D54UL
#define RECORD_CRC_OFFSET 108U
#define RECORD_COMMIT_OFFSET 112U
#define CRC_INITIAL 0xFFFFFFFFUL
#define CRC_POLYNOMIAL 0xEDB88320UL
#define COPY_BUFFER_SIZE 256U

static uint32_t get_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) | ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

static void put_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}

uint32_t OTA_CRC32Update(uint32_t crc, const uint8_t *data, uint32_t length)
{
    uint32_t index;
    uint8_t bit;
    for (index = 0U; index < length; index++)
    {
        crc ^= data[index];
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 1U) != 0U) ? (crc >> 1U) ^ CRC_POLYNOMIAL : crc >> 1U;
        }
    }
    return crc;
}

uint32_t OTA_CRC32(const uint8_t *data, uint32_t length)
{
    return OTA_CRC32Update(CRC_INITIAL, data, length) ^ CRC_INITIAL;
}

static bool newer(uint32_t left, uint32_t right)
{
    uint32_t difference = left - right;
    return (difference != 0U) && (difference < 0x80000000UL);
}

static bool valid_sizes(const ota_boot_record_t *record)
{
    if (((uint32_t)record->state > (uint32_t)OTA_BOOT_COPYING) || (record->active_size < 8U) ||
        (record->active_size > OTA_SLOT_SIZE) || (record->attempts != 0U))
    {
        return false;
    }
    if ((record->state != OTA_BOOT_CLEAN) &&
        ((record->candidate_size < 8U) || (record->candidate_size > OTA_SLOT_SIZE)))
    {
        return false;
    }
    return true;
}

static bool decode_record(uint32_t address, ota_boot_record_t *record)
{
    uint8_t data[RECORD_SIZE];
    if (bsp_flash_read(address, data, sizeof(data)) != BSP_FLASH_OK)
    {
        return false;
    }
    if ((get_u32(&data[0]) != RECORD_MAGIC) || (get_u32(&data[4]) != RECORD_SCHEMA) ||
        (get_u32(&data[RECORD_COMMIT_OFFSET]) != RECORD_COMMIT) ||
        (get_u32(&data[RECORD_COMMIT_OFFSET + 4U]) != ~RECORD_COMMIT) ||
        (OTA_CRC32(data, RECORD_CRC_OFFSET) != get_u32(&data[RECORD_CRC_OFFSET])))
    {
        return false;
    }
    record->sequence = get_u32(&data[8]);
    record->state = (ota_boot_state_t)get_u32(&data[12]);
    record->active_size = get_u32(&data[16]);
    record->active_crc = get_u32(&data[20]);
    record->active_version = get_u32(&data[24]);
    record->candidate_size = get_u32(&data[28]);
    record->candidate_crc = get_u32(&data[32]);
    record->candidate_version = get_u32(&data[36]);
    record->session = get_u32(&data[40]);
    record->attempts = get_u32(&data[44]);
    return valid_sizes(record);
}

static uint32_t load_record(ota_boot_record_t *record)
{
    ota_boot_record_t left;
    ota_boot_record_t right;
    bool left_valid = decode_record(OTA_RECORD_A, &left);
    bool right_valid = decode_record(OTA_RECORD_B, &right);
    if (right_valid && (!left_valid || newer(right.sequence, left.sequence)))
    {
        *record = right;
        return OTA_RECORD_B;
    }
    if (left_valid)
    {
        *record = left;
        return OTA_RECORD_A;
    }
    return 0U;
}

bool OTA_RecordLoad(ota_boot_record_t *record)
{
    return (record != NULL) && (load_record(record) != 0U);
}

/* 先写并读回记录正文，最后独立提交 16 字节标志；上一扇区始终保持完整。 */
static bool atomic_write(uint32_t address, const uint8_t *data, uint32_t size,
                         uint32_t commit_offset)
{
    uint8_t readback[RECORD_SIZE];
    if (bsp_flash_erase(address, OTA_SECTOR_SIZE) != BSP_FLASH_OK)
    {
        return false;
    }
    if (bsp_flash_write(address, data, commit_offset) != BSP_FLASH_OK)
    {
        return false;
    }
    if (bsp_flash_read(address, readback, commit_offset) != BSP_FLASH_OK)
    {
        return false;
    }
    if (memcmp(data, readback, commit_offset) != 0)
    {
        return false;
    }
    if (bsp_flash_write(address + commit_offset, &data[commit_offset], size - commit_offset) !=
        BSP_FLASH_OK)
    {
        return false;
    }
    if (bsp_flash_read(address, readback, size) != BSP_FLASH_OK)
    {
        return false;
    }
    return memcmp(data, readback, size) == 0;
}

bool OTA_RecordSave(const ota_boot_record_t *record)
{
    uint8_t data[RECORD_SIZE] = {0};
    ota_boot_record_t previous;
    uint32_t current;
    uint32_t destination;
    if ((record == NULL) || !valid_sizes(record))
    {
        return false;
    }
    current = load_record(&previous);
    destination = (current == OTA_RECORD_A) ? OTA_RECORD_B : OTA_RECORD_A;
    put_u32(&data[0], RECORD_MAGIC);
    put_u32(&data[4], RECORD_SCHEMA);
    put_u32(&data[8], (current == 0U) ? 1U : previous.sequence + 1U);
    put_u32(&data[12], (uint32_t)record->state);
    put_u32(&data[16], record->active_size);
    put_u32(&data[20], record->active_crc);
    put_u32(&data[24], record->active_version);
    put_u32(&data[28], record->candidate_size);
    put_u32(&data[32], record->candidate_crc);
    put_u32(&data[36], record->candidate_version);
    put_u32(&data[40], record->session);
    put_u32(&data[44], record->attempts);
    put_u32(&data[RECORD_CRC_OFFSET], OTA_CRC32(data, RECORD_CRC_OFFSET));
    put_u32(&data[RECORD_COMMIT_OFFSET], RECORD_COMMIT);
    put_u32(&data[RECORD_COMMIT_OFFSET + 4U], ~RECORD_COMMIT);
    return atomic_write(destination, data, sizeof(data), RECORD_COMMIT_OFFSET);
}

bool OTA_ImageCRC(uint32_t base, uint32_t size, uint32_t *crc)
{
    uint8_t buffer[COPY_BUFFER_SIZE];
    uint32_t offset;
    uint32_t length;
    uint32_t accumulator = CRC_INITIAL;
    if ((crc == NULL) || (size < 8U) || (size > OTA_SLOT_SIZE) ||
        ((base != OTA_APP_BASE) && (base != OTA_UPDATE_BASE)))
    {
        return false;
    }
    for (offset = 0U; offset < size; offset += length)
    {
        length = size - offset;
        if (length > sizeof(buffer))
        {
            length = sizeof(buffer);
        }
        if (bsp_flash_read(base + offset, buffer, length) != BSP_FLASH_OK)
        {
            return false;
        }
        accumulator = OTA_CRC32Update(accumulator, buffer, length);
    }
    *crc = accumulator ^ CRC_INITIAL;
    return true;
}

bool OTA_VectorValid(uint32_t storage_base, uint32_t size)
{
    uint8_t vectors[8];
    uint32_t stack;
    uint32_t entry;
    if (((storage_base != OTA_APP_BASE) && (storage_base != OTA_UPDATE_BASE)) ||
        (size < sizeof(vectors)) || (size > OTA_SLOT_SIZE))
    {
        return false;
    }
    if (bsp_flash_read(storage_base, vectors, sizeof(vectors)) != BSP_FLASH_OK)
    {
        return false;
    }
    stack = get_u32(&vectors[0]);
    entry = get_u32(&vectors[4]);
    return (stack > OTA_SRAM_BASE) && (stack <= OTA_SRAM_END) && ((stack % 8U) == 0U) &&
           ((entry & 1U) != 0U) && ((entry & ~1UL) >= OTA_APP_BASE) &&
           ((entry & ~1UL) < OTA_APP_BASE + size);
}

bool OTA_ImageValid(uint32_t base, uint32_t size, uint32_t crc)
{
    uint32_t actual;
    return OTA_VectorValid(base, size) && OTA_ImageCRC(base, size, &actual) && (actual == crc);
}

/* 拷贝前复核 Update 的向量和 CRC；断电重启后从完整 Update 重新拷贝。 */
bool OTA_CopyImage(uint32_t source, uint32_t destination, uint32_t size, uint32_t crc)
{
    uint8_t buffer[COPY_BUFFER_SIZE];
    uint32_t offset;
    uint32_t length;
    uint32_t aligned;
    if ((source != OTA_UPDATE_BASE) || (destination != OTA_APP_BASE) || (source == destination) ||
        !OTA_ImageValid(source, size, crc))
    {
        return false;
    }
    for (offset = 0U; offset < OTA_SLOT_SIZE; offset += OTA_SECTOR_SIZE)
    {
        if (bsp_flash_erase(destination + offset, OTA_SECTOR_SIZE) != BSP_FLASH_OK)
        {
            return false;
        }
    }
    for (offset = 0U; offset < size; offset += length)
    {
        length = size - offset;
        if (length > sizeof(buffer))
        {
            length = sizeof(buffer);
        }
        aligned =
            (length + BSP_FLASH_WRITE_SIZE - 1U) / BSP_FLASH_WRITE_SIZE * BSP_FLASH_WRITE_SIZE;
        memset(buffer, BSP_FLASH_ERASED_VALUE, sizeof(buffer));
        if (bsp_flash_read(source + offset, buffer, length) != BSP_FLASH_OK)
        {
            return false;
        }
        if (bsp_flash_write(destination + offset, buffer, aligned) != BSP_FLASH_OK)
        {
            return false;
        }
    }
    return OTA_ImageValid(destination, size, crc);
}

bool OTA_StageImage(uint32_t size, uint32_t crc, uint32_t version, uint32_t session)
{
    ota_boot_record_t record;
    if (!OTA_RecordLoad(&record) || (record.state != OTA_BOOT_CLEAN) || (session == 0U) ||
        (version <= record.active_version) ||
        !OTA_ImageValid(OTA_APP_BASE, record.active_size, record.active_crc) ||
        !OTA_ImageValid(OTA_UPDATE_BASE, size, crc))
    {
        return false;
    }
    record.state = OTA_BOOT_STAGED;
    record.candidate_size = size;
    record.candidate_crc = crc;
    record.candidate_version = version;
    record.session = session;
    record.attempts = 0U;
    return OTA_RecordSave(&record);
}
