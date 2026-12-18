/*============================================================================
 * File: Bootloader/Common/ota_storage.h
 * Description: This file manages OTA storage layout, metadata, and image persistence logic.
 * Description (Chinese): 该文件管理 OTA 存储布局、元数据和固件镜像保存逻辑。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef OTA_STORAGE_H
#define OTA_STORAGE_H
#include <stdint.h>
#include <stdbool.h>

/* MCXA175VLH 可用程序 Flash 为 504KiB；不设置旧镜像备份分区。 */
#define OTA_BOOT_BASE 0x00000000UL
#define OTA_BOOT_SIZE 0x00010000UL
#define OTA_APP_BASE 0x00010000UL
#define OTA_UPDATE_BASE 0x00040000UL
#define OTA_SLOT_SIZE 0x00030000UL
#define OTA_RECORD_A 0x00070000UL
#define OTA_RECORD_B 0x00072000UL
#define OTA_SECTOR_SIZE 0x00002000UL
#define OTA_SRAM_BASE 0x20000000UL
#define OTA_SRAM_END 0x2001E000UL
#define OTA_FIRMWARE_VERSION 0x00010014UL

typedef enum
{
    OTA_BOOT_CLEAN = 0,
    OTA_BOOT_STAGED = 1,
    OTA_BOOT_COPYING = 2
} ota_boot_state_t;

/* 记录以显式小端字段存储，C 结构体填充不参与 Flash 格式。 */
typedef struct
{
    uint32_t sequence;
    ota_boot_state_t state;
    uint32_t active_size;
    uint32_t active_crc;
    uint32_t active_version;
    uint32_t candidate_size;
    uint32_t candidate_crc;
    uint32_t candidate_version;
    uint32_t session;
    uint32_t attempts; /* 格式保留字段，必须为零。 */
} ota_boot_record_t;

uint32_t OTA_CRC32Update(uint32_t crc, const uint8_t *data, uint32_t length);
uint32_t OTA_CRC32(const uint8_t *data, uint32_t length);
bool OTA_RecordLoad(ota_boot_record_t *record);
bool OTA_RecordSave(const ota_boot_record_t *record);
bool OTA_ImageCRC(uint32_t base, uint32_t size, uint32_t *crc);
bool OTA_ImageValid(uint32_t base, uint32_t size, uint32_t crc);
bool OTA_VectorValid(uint32_t storage_base, uint32_t size);
bool OTA_CopyImage(uint32_t source, uint32_t destination, uint32_t size, uint32_t crc);
bool OTA_StageImage(uint32_t size, uint32_t crc, uint32_t version, uint32_t session);
bool OTA_BootPrepare(void);

#endif
