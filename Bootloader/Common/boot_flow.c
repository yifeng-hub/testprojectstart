/*============================================================================
 * File: Bootloader/Common/boot_flow.c
 * Description: This file defines the bootloader state machine and firmware execution flow.
 * Description (Chinese): 该文件定义 Bootloader 状态机和固件启动流程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "ota_storage.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* 首次工厂烧录没有升级记录，以整个 App 分区建立基准 CRC。 */
static bool initialize_record(ota_boot_record_t *record)
{
    if (OTA_RecordLoad(record))
    {
        return true;
    }
    if (!OTA_VectorValid(OTA_APP_BASE, OTA_SLOT_SIZE))
    {
        return false;
    }
    memset(record, 0, sizeof(*record));
    record->state = OTA_BOOT_CLEAN;
    record->active_size = OTA_SLOT_SIZE;
    record->active_version = OTA_FIRMWARE_VERSION;
    if (!OTA_ImageCRC(OTA_APP_BASE, record->active_size, &record->active_crc))
    {
        return false;
    }
    return OTA_RecordSave(record);
}

static bool install_image(ota_boot_record_t *record)
{
    if (!OTA_ImageValid(OTA_UPDATE_BASE, record->candidate_size, record->candidate_crc))
    {
        /* 尚未开始擦除 App 时可以继续旧程序；已拷贝中则只能等待恢复。 */
        if ((record->state == OTA_BOOT_STAGED) &&
            OTA_ImageValid(OTA_APP_BASE, record->active_size, record->active_crc))
        {
            record->state = OTA_BOOT_CLEAN;
            return OTA_RecordSave(record);
        }
        return false;
    }
    record->state = OTA_BOOT_COPYING;
    if (!OTA_RecordSave(record))
    {
        return false;
    }
    if (!OTA_CopyImage(OTA_UPDATE_BASE, OTA_APP_BASE, record->candidate_size,
                       record->candidate_crc))
    {
        return false;
    }
    record->active_size = record->candidate_size;
    record->active_crc = record->candidate_crc;
    record->active_version = record->candidate_version;
    record->state = OTA_BOOT_CLEAN;
    /* 只有 App CRC 复核成功，才提交安装完成记录。Update 保留至下次上传。 */
    return OTA_RecordSave(record);
}

bool OTA_BootPrepare(void)
{
    ota_boot_record_t record;
    if (!initialize_record(&record))
    {
        return false;
    }
    if (record.state != OTA_BOOT_CLEAN)
    {
        if (!install_image(&record))
        {
            return false;
        }
    }
    if (OTA_ImageValid(OTA_APP_BASE, record.active_size, record.active_crc))
    {
        return true;
    }
    /* 已安装的 App 后续损坏时，可从仍保留且 CRC 相同的 Update 重新安装。 */
    if ((record.candidate_size != record.active_size) ||
        (record.candidate_crc != record.active_crc))
    {
        return false;
    }
    record.state = OTA_BOOT_COPYING;
    return install_image(&record);
}
