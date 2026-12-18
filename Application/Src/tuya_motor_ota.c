#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "tuya_motor_ota.h"
#include "bsp_flash.h"
#include "canfd_app.h"
#include "ota_storage.h"

enum
{
    PACKAGE_HEADER_BYTES = 32U,
    PACKAGE_FORMAT_OFFSET = 4U,
    PACKAGE_NODE_OFFSET = 5U,
    PACKAGE_SIZE_OFFSET = 8U,
    PACKAGE_VERSION_OFFSET = 12U,
    PACKAGE_CRC_OFFSET = 16U,
    PACKAGE_RESERVED_OFFSET = 20U,
    PACKAGE_HEADER_CRC_OFFSET = 28U,
    PACKAGE_FORMAT = 1U,
    PACKAGE_MIN_IMAGE_BYTES = 8U,
    PACKAGE_MOTOR_APP_BASE = 0x8000U,
    PACKAGE_VERSION_MAX = 0x00FFFFFFU,
    OTA_MIN_BATTERY_PERCENT = 20U,
    OTA_UPLOAD_TIMEOUT_MS = 20000U,
    OTA_MOTOR_READY_TIMEOUT_MS = 3000U,
    OTA_START_CHANNEL_BYTES = 8U,
    SWD_UPGRADE_MAGIC = 0x53325550U,
    SWD_UPGRADE_ABI = 2U,
    SWD_UPGRADE_PREPARE_MS = 3000U,
    SWD_UPGRADE_HOLD_MS = 10000U
};

typedef enum
{
    OTA_IDLE = 0U,
    OTA_RECEIVING,
    OTA_TRANSFERRING,
    OTA_COMPLETE,
    OTA_FAILED,
    OTA_PARTIAL
} ota_state_t;

typedef struct
{
    ota_state_t state;
    uint32_t total;
    uint32_t received;
    uint32_t crc;
    uint32_t update_ms;
    uint32_t session;
    uint32_t expected_crc;
    uint32_t version;
    uint8_t requested;
    uint8_t targets;
    uint8_t completed;
    uint8_t failed;
    uint8_t active;
    bool package_verified;
} ota_context_t;

static ota_context_t s_ota;
static uint8_t s_flash_buffer[TUYA_MOTOR_OTA_CHUNK];
static uint8_t s_readback[TUYA_MOTOR_OTA_CHUNK];

typedef enum
{
    SWD_UPGRADE_HOLD = 1U,
    SWD_UPGRADE_START,
    SWD_UPGRADE_RELEASE
} swd_upgrade_command_t;

typedef enum
{
    SWD_UPGRADE_IDLE = 0U,
    SWD_UPGRADE_HELD,
    SWD_UPGRADE_RUNNING,
    SWD_UPGRADE_COMPLETE,
    SWD_UPGRADE_FAILED,
    SWD_UPGRADE_PARTIAL,
    SWD_UPGRADE_REJECTED
} swd_upgrade_state_t;

typedef enum
{
    SWD_UPGRADE_OK = 0U,
    SWD_UPGRADE_NOT_READY,
    SWD_UPGRADE_BAD_IMAGE,
    SWD_UPGRADE_HOLD_EXPIRED,
    SWD_UPGRADE_BAD_COMMAND,
    SWD_UPGRADE_OUTPUT_NOT_CONFIRMED
} swd_upgrade_result_t;

/* Host writes arguments before publishing request. The App owns the reply. */
typedef struct
{
    uint32_t magic;
    uint32_t abi;
    uint32_t request;
    uint32_t command;
    uint32_t size;
    uint32_t crc;
    uint32_t version;
    uint32_t targets;
    uint32_t reply;
    uint32_t state;
    uint32_t result;
    uint32_t completed;
    uint32_t failed;
    uint32_t left_bytes;
    uint32_t right_bytes;
    uint32_t left_result;
    uint32_t right_result;
} swd_upgrade_mailbox_t;

#if defined(__ARMCC_VERSION)
__attribute__((section(".bss.s2_swd_upgrade"), used))
#endif
static volatile swd_upgrade_mailbox_t s_swd_upgrade;
static uint32_t s_swd_hold_ms;
static bool s_swd_hold;
static bool s_swd_preparing;
static bool s_swd_running;

_Static_assert(sizeof(swd_upgrade_mailbox_t) == 17U * sizeof(uint32_t), "SWD upgrade mailbox ABI");
_Static_assert(offsetof(swd_upgrade_mailbox_t, reply) == 8U * sizeof(uint32_t), "SWD upgrade reply offset");
_Static_assert((TUYA_MOTOR_OTA_CHUNK % BSP_FLASH_WRITE_SIZE) == 0U, "OTA Flash write alignment");
_Static_assert((OTA_SECTOR_SIZE % TUYA_MOTOR_OTA_CHUNK) == 0U, "OTA Flash erase alignment");

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
}

static uint32_t read_u32_be(const uint8_t *data)
{
    return ((uint32_t)data[0] << 24U) | ((uint32_t)data[1] << 16U) |
           ((uint32_t)data[2] << 8U) | (uint32_t)data[3];
}

static bool battery_ready(void)
{
    canfd_panel_state_t panel;
    return CANFD_AppGetPanelState(&panel) && panel.battery_valid &&
           (panel.battery_percent >= OTA_MIN_BATTERY_PERCENT);
}

static void finish(ota_state_t state)
{
    s_ota.state = state;
    CANFD_AppReleaseMotorUpdate();
}

static bool begin(const uint8_t *data, uint16_t length, uint32_t now)
{
    uint8_t requested = CANFD_MOTOR_UPDATE_BOTH;
    if (length == OTA_START_CHANNEL_BYTES)
    {
        if ((data[5] != 0U) || (data[6] != 0U) || (data[7] != 0U))
        {
            return false;
        }
        switch (data[4])
        {
        case TUYA_MOTOR_OTA_LEFT_CHANNEL:
            requested = CANFD_MOTOR_UPDATE_LEFT;
            break;
        case TUYA_MOTOR_OTA_RIGHT_CHANNEL:
            requested = CANFD_MOTOR_UPDATE_RIGHT;
            break;
        default:
            return false;
        }
    }
    else if (length != TUYA_MOTOR_OTA_OFFSET_BYTES)
    {
        return false;
    }

    const uint32_t size = read_u32_be(data);
    if (s_ota.state == OTA_RECEIVING)
    {
        /* A lost start ACK may cause an identical request before the first block. */
        const bool replay = (s_ota.received == 0U) && (s_ota.total == size) && (s_ota.requested == requested);
        if (replay)
        {
            s_ota.update_ms = now;
        }
        return replay;
    }
    if ((s_ota.state == OTA_TRANSFERRING) || s_swd_hold ||
        (size < (PACKAGE_HEADER_BYTES + PACKAGE_MIN_IMAGE_BYTES)) || (size > OTA_SLOT_SIZE) ||
        !CANFD_AppReservePriorityUpdate())
    {
        return false;
    }
    if (!battery_ready())
    {
        CANFD_AppReleaseMotorUpdate();
        return false;
    }

    s_ota = (ota_context_t){.state = OTA_RECEIVING, .total = size, .requested = requested,
                            .crc = UINT32_MAX, .update_ms = now, .session = (now == 0U) ? UINT32_MAX : now};
    return true;
}

static bool read_header(const uint8_t *data, uint32_t length)
{
    static const uint8_t magic[] = {'S', '2', 'M', 'O'};
    if ((length < (PACKAGE_HEADER_BYTES + PACKAGE_MIN_IMAGE_BYTES)) ||
        (memcmp(data, magic, sizeof(magic)) != 0) || (data[PACKAGE_FORMAT_OFFSET] != PACKAGE_FORMAT) ||
        (data[6] != 0U) || (data[7] != 0U) || (read_u32_le(&data[PACKAGE_RESERVED_OFFSET]) != 0U) ||
        (read_u32_le(&data[PACKAGE_RESERVED_OFFSET + 4U]) != 0U) ||
        (OTA_CRC32(data, PACKAGE_HEADER_CRC_OFFSET) != read_u32_le(&data[PACKAGE_HEADER_CRC_OFFSET])))
    {
        return false;
    }

    const uint8_t targets = data[PACKAGE_NODE_OFFSET];
    const uint32_t image_size = read_u32_le(&data[PACKAGE_SIZE_OFFSET]);
    const uint32_t version = read_u32_le(&data[PACKAGE_VERSION_OFFSET]);
    const uint32_t stack = read_u32_le(&data[PACKAGE_HEADER_BYTES]);
    const uint32_t reset = read_u32_le(&data[PACKAGE_HEADER_BYTES + 4U]);
    const uint32_t entry = reset & ~1U;
    if ((targets == 0U) || ((targets & s_ota.requested) != targets) ||
        (image_size != (s_ota.total - PACKAGE_HEADER_BYTES)) || (version == 0U) ||
        (version > PACKAGE_VERSION_MAX) || (stack <= OTA_SRAM_BASE) || (stack > OTA_SRAM_END) ||
        ((stack % 8U) != 0U) || ((reset & 1U) == 0U) || (entry < PACKAGE_MOTOR_APP_BASE) ||
        (entry >= (PACKAGE_MOTOR_APP_BASE + image_size)))
    {
        return false;
    }
    s_ota.targets = targets;
    s_ota.version = version;
    s_ota.expected_crc = read_u32_le(&data[PACKAGE_CRC_OFFSET]);
    return true;
}

static bool readback_matches(uint32_t offset, const uint8_t *data, uint32_t length)
{
    return (bsp_flash_read(OTA_UPDATE_BASE + offset, s_readback, length) == BSP_FLASH_OK) &&
           (memcmp(data, s_readback, length) == 0);
}

static bool write_chunk(uint32_t offset, const uint8_t *data, uint32_t length)
{
    const uint32_t address = OTA_UPDATE_BASE + offset;
    const uint32_t padded = ((length + BSP_FLASH_WRITE_SIZE - 1U) / BSP_FLASH_WRITE_SIZE) * BSP_FLASH_WRITE_SIZE;
    if (((offset % OTA_SECTOR_SIZE) == 0U) && (bsp_flash_erase(address, OTA_SECTOR_SIZE) != BSP_FLASH_OK))
    {
        return false;
    }
    (void)memset(s_flash_buffer, BSP_FLASH_ERASED_VALUE, padded);
    (void)memcpy(s_flash_buffer, data, length);
    return (bsp_flash_write(address, s_flash_buffer, padded) == BSP_FLASH_OK) &&
           readback_matches(offset, data, length);
}

static bool end_upload(uint32_t offset, uint32_t now)
{
    if (s_ota.package_verified)
    {
        return offset == s_ota.total;
    }
    if ((s_ota.state != OTA_RECEIVING) || (offset != s_ota.total) || (s_ota.received != offset))
    {
        return false;
    }
    if (((s_ota.crc ^ UINT32_MAX) != s_ota.expected_crc) || !battery_ready())
    {
        finish(OTA_FAILED);
        return false;
    }
    s_ota.state = OTA_TRANSFERRING;
    s_ota.package_verified = true;
    s_ota.update_ms = now;
    return true;
}

static bool cached_crc(uint32_t size, uint32_t *crc)
{
    uint32_t accumulator = UINT32_MAX;
    uint32_t offset = 0U;
    while (offset < size)
    {
        const uint32_t remaining = size - offset;
        const uint32_t length = (remaining < sizeof(s_readback)) ? remaining : sizeof(s_readback);
        if (bsp_flash_read(OTA_UPDATE_BASE + PACKAGE_HEADER_BYTES + offset, s_readback, length) != BSP_FLASH_OK)
        {
            return false;
        }
        accumulator = OTA_CRC32Update(accumulator, s_readback, length);
        offset += length;
    }
    *crc = accumulator;
    return true;
}

static swd_upgrade_result_t start_cached_image(uint32_t now, uint32_t request)
{
    const uint32_t size = s_swd_upgrade.size;
    const uint32_t crc = s_swd_upgrade.crc;
    const uint32_t version = s_swd_upgrade.version;
    const uint32_t targets = s_swd_upgrade.targets;
    uint8_t header[PACKAGE_HEADER_BYTES + PACKAGE_MIN_IMAGE_BYTES];
    uint32_t accumulator;

    if (s_swd_hold || (s_ota.state == OTA_RECEIVING) || (s_ota.state == OTA_TRANSFERRING) ||
        (size < sizeof(header)) || (size > OTA_SLOT_SIZE) || !CANFD_AppReservePriorityUpdate())
    {
        return SWD_UPGRADE_NOT_READY;
    }
    if (!battery_ready())
    {
        CANFD_AppReleaseMotorUpdate();
        return SWD_UPGRADE_NOT_READY;
    }

    s_ota = (ota_context_t){.state = OTA_RECEIVING, .total = size,
                            .requested = CANFD_MOTOR_UPDATE_BOTH, .session = request};
    if ((bsp_flash_read(OTA_UPDATE_BASE, header, sizeof(header)) != BSP_FLASH_OK) ||
        !read_header(header, sizeof(header)) || (s_ota.expected_crc != crc) ||
        (s_ota.version != version) || (s_ota.targets != targets) ||
        !cached_crc(size - PACKAGE_HEADER_BYTES, &accumulator) || ((accumulator ^ UINT32_MAX) != crc))
    {
        finish(OTA_FAILED);
        return SWD_UPGRADE_BAD_IMAGE;
    }
    s_ota.received = size;
    s_ota.crc = accumulator;
    if (!end_upload(size, now))
    {
        return SWD_UPGRADE_NOT_READY;
    }
    return SWD_UPGRADE_OK;
}

static bool receive_data(const uint8_t *data, uint16_t length, uint32_t now)
{
    if (length < TUYA_MOTOR_OTA_OFFSET_BYTES)
    {
        return false;
    }
    const uint32_t offset = read_u32_be(data);
    const uint32_t chunk = (uint32_t)length - TUYA_MOTOR_OTA_OFFSET_BYTES;
    if ((s_ota.state == OTA_RECEIVING) && !CANFD_AppPriorityUpdateReady())
    {
        return false;
    }
    const uint8_t *const bytes = &data[TUYA_MOTOR_OTA_OFFSET_BYTES];
    if (chunk == 0U)
    {
        return end_upload(offset, now);
    }
    if ((s_ota.state != OTA_RECEIVING) || (offset > s_ota.received) || (offset >= s_ota.total) ||
        ((offset % TUYA_MOTOR_OTA_CHUNK) != 0U))
    {
        return false;
    }
    const uint32_t left = s_ota.total - offset;
    if (chunk != ((left < TUYA_MOTOR_OTA_CHUNK) ? left : TUYA_MOTOR_OTA_CHUNK))
    {
        return false;
    }
    if (offset < s_ota.received)
    {
        const bool replay = readback_matches(offset, bytes, chunk);
        if (replay)
        {
            s_ota.update_ms = now;
        }
        return replay;
    }
    if (((offset == 0U) && !read_header(bytes, chunk)) || !write_chunk(offset, bytes, chunk))
    {
        finish(OTA_FAILED);
        return false;
    }
    const uint32_t skip = (offset == 0U) ? PACKAGE_HEADER_BYTES : 0U;
    s_ota.crc = OTA_CRC32Update(s_ota.crc, &s_readback[skip], chunk - skip);
    s_ota.received += chunk;
    s_ota.update_ms = now;
    return true;
}

static bool read_image(uint32_t offset, uint8_t *data, uint32_t length, void *user)
{
    (void)user;
    /* CANFD owns this range until its terminal status releases the reservation. */
    if ((offset > (OTA_SLOT_SIZE - PACKAGE_HEADER_BYTES)) ||
        (length > (OTA_SLOT_SIZE - PACKAGE_HEADER_BYTES - offset)))
    {
        return false;
    }
    return bsp_flash_read(OTA_UPDATE_BASE + PACKAGE_HEADER_BYTES + offset, data, length) == BSP_FLASH_OK;
}

static void poll_motor(uint8_t target)
{
    if ((s_ota.active & target) == 0U)
    {
        return;
    }
    canfd_master_ota_status_t status;
    if (!CANFD_AppGetMotorUpdateStatus(target, &status) || (status.session != s_ota.session))
    {
        return;
    }
    if (s_swd_running && (target == CANFD_MOTOR_UPDATE_LEFT))
    {
        s_swd_upgrade.left_bytes = status.acknowledged_bytes;
        s_swd_upgrade.left_result = status.result;
    }
    if (s_swd_running && (target == CANFD_MOTOR_UPDATE_RIGHT))
    {
        s_swd_upgrade.right_bytes = status.acknowledged_bytes;
        s_swd_upgrade.right_result = status.result;
    }
    if (status.state == CANFD_OTA_COMPLETE)
    {
        s_ota.completed |= target;
    }
    else if ((status.state == CANFD_OTA_FAILED) || (status.state == CANFD_OTA_CANCELLED))
    {
        s_ota.failed |= target;
    }
    s_ota.active &= (uint8_t)~(s_ota.completed | s_ota.failed);
}

static void start_motors(uint8_t pending, uint32_t now)
{
    if (!battery_ready())
    {
        s_ota.failed |= pending;
        return;
    }
    const bool allow_partial = (now - s_ota.update_ms) >= OTA_MOTOR_READY_TIMEOUT_MS;
    /* end_upload checked the CRC of the Flash readback. The reservation
     * keeps the image immutable until both sessions reach a terminal state. */
    const canfd_master_image_t image = {
        .session = s_ota.session,
        .size = s_ota.total - PACKAGE_HEADER_BYTES,
        .crc32 = s_ota.expected_crc,
        .version = s_ota.version,
        .read = read_image,
    };
    const canfd_motor_update_result_t result =
        CANFD_AppStartReservedMotorUpdate(pending, &image, allow_partial, s_swd_running);
    s_ota.active = result.started;
    s_ota.completed |= result.current;
    s_ota.failed |= result.rejected;
}

static void service_forwarding(uint32_t now)
{
    poll_motor(CANFD_MOTOR_UPDATE_LEFT);
    poll_motor(CANFD_MOTOR_UPDATE_RIGHT);
    if (s_ota.active != 0U)
    {
        return;
    }
    const uint8_t pending = s_ota.targets & (uint8_t)~(s_ota.completed | s_ota.failed);
    if (pending != 0U)
    {
        start_motors(pending, now);
        return;
    }
    finish((s_ota.failed == 0U) ? OTA_COMPLETE : ((s_ota.completed == 0U) ? OTA_FAILED : OTA_PARTIAL));
}

bool TuyaMotorOta_Handle(uint8_t command, const uint8_t *payload, uint16_t length, uint32_t now_ms)
{
    if (payload == NULL)
    {
        return false;
    }
    return (command == TUYA_MOTOR_OTA_START) ? begin(payload, length, now_ms) :
           ((command == TUYA_MOTOR_OTA_DATA) && receive_data(payload, length, now_ms));
}

static swd_upgrade_result_t hold_swd_slot(uint32_t now)
{
    if (s_swd_preparing)
    {
        return SWD_UPGRADE_OK;
    }
    if (s_swd_hold || (s_ota.state == OTA_RECEIVING) || (s_ota.state == OTA_TRANSFERRING) ||
        !CANFD_AppReservePriorityUpdate())
    {
        return SWD_UPGRADE_NOT_READY;
    }
    if (!battery_ready())
    {
        CANFD_AppReleaseMotorUpdate();
        return SWD_UPGRADE_NOT_READY;
    }
    s_swd_hold_ms = now;
    s_swd_hold = true;
    s_swd_preparing = true;
    return SWD_UPGRADE_OK;
}

static void release_swd_slot(void)
{
    if (s_swd_hold)
    {
        s_swd_hold = false;
        s_swd_preparing = false;
        CANFD_AppReleaseMotorUpdate();
    }
}

static void service_swd_request(uint32_t now)
{
    if (s_swd_upgrade.magic != SWD_UPGRADE_MAGIC)
    {
        s_swd_upgrade.abi = SWD_UPGRADE_ABI;
        s_swd_upgrade.magic = SWD_UPGRADE_MAGIC;
    }
    if (s_swd_hold && ((now - s_swd_hold_ms) >= SWD_UPGRADE_HOLD_MS))
    {
        release_swd_slot();
        s_swd_upgrade.result = SWD_UPGRADE_HOLD_EXPIRED;
        s_swd_upgrade.state = SWD_UPGRADE_REJECTED;
    }
    const uint32_t request = s_swd_upgrade.request;
    if ((request == 0U) || (request == s_swd_upgrade.reply) || s_swd_running)
    {
        return;
    }
    swd_upgrade_result_t result;
    swd_upgrade_state_t state;
    switch (s_swd_upgrade.command)
    {
    case SWD_UPGRADE_HOLD:
        result = hold_swd_slot(now);
        if ((result == SWD_UPGRADE_OK) && !CANFD_AppPriorityUpdateReady())
        {
            if ((now - s_swd_hold_ms) < SWD_UPGRADE_PREPARE_MS)
            {
                return;
            }
            release_swd_slot();
            result = SWD_UPGRADE_OUTPUT_NOT_CONFIRMED;
        }
        s_swd_preparing = false;
        state = SWD_UPGRADE_HELD;
        break;
    case SWD_UPGRADE_START:
        result = start_cached_image(now, request);
        state = SWD_UPGRADE_RUNNING;
        s_swd_running = result == SWD_UPGRADE_OK;
        break;
    case SWD_UPGRADE_RELEASE:
        release_swd_slot();
        result = SWD_UPGRADE_OK;
        state = SWD_UPGRADE_IDLE;
        break;
    default:
        result = SWD_UPGRADE_BAD_COMMAND;
        state = SWD_UPGRADE_REJECTED;
        break;
    }
    s_swd_upgrade.completed = 0U;
    s_swd_upgrade.failed = 0U;
    s_swd_upgrade.left_bytes = 0U;
    s_swd_upgrade.right_bytes = 0U;
    s_swd_upgrade.left_result = 0U;
    s_swd_upgrade.right_result = 0U;
    s_swd_upgrade.result = result;
    s_swd_upgrade.state = (result == SWD_UPGRADE_OK) ? state : SWD_UPGRADE_REJECTED;
    s_swd_upgrade.reply = request;
}

static void publish_swd_progress(void)
{
    if (!s_swd_running)
    {
        return;
    }
    s_swd_upgrade.completed = s_ota.completed;
    s_swd_upgrade.failed = s_ota.failed;
    if (s_ota.state == OTA_TRANSFERRING)
    {
        return;
    }
    s_swd_running = false;
    if (s_ota.state == OTA_COMPLETE)
    {
        s_swd_upgrade.state = SWD_UPGRADE_COMPLETE;
    }
    else if (s_ota.state == OTA_PARTIAL)
    {
        s_swd_upgrade.state = SWD_UPGRADE_PARTIAL;
    }
    else
    {
        s_swd_upgrade.state = SWD_UPGRADE_FAILED;
    }
}

void TuyaMotorOta_Service(uint32_t now_ms)
{
    service_swd_request(now_ms);
    if (s_ota.state == OTA_TRANSFERRING)
    {
        service_forwarding(now_ms);
    }
    else if ((s_ota.state == OTA_RECEIVING) && ((now_ms - s_ota.update_ms) >= OTA_UPLOAD_TIMEOUT_MS))
    {
        finish(OTA_FAILED);
    }
    publish_swd_progress();
}

bool TuyaMotorOta_IsForwarding(void)
{
    return s_ota.state == OTA_TRANSFERRING;
}

bool TuyaMotorOta_IsBusy(void)
{
    return (s_ota.state == OTA_RECEIVING) || TuyaMotorOta_IsForwarding() || s_swd_hold;
}
