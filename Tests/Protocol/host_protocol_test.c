/*============================================================================
 * File: Tests/Protocol/host_protocol_test.c
 * Description: This file contains verification and test routines for the associated peripheral or protocol feature.
 * Description (Chinese): 该文件包含相关外设或协议功能的测试和验证例程。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

/* 主机回归测试：真实协议与启动流程，硬件 Flash 和复位使用模拟实现。 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "canfd_protocol.h"
#include "canfd_local_update.h"
#include "ota_storage.h"
#include "bsp_flash.h"
#include "canfd_tx_task.h"

#define FLASH_BYTES 0x7E000U
#define CHECK(condition) check((condition), #condition, __LINE__)
static uint8_t s_flash[FLASH_BYTES];
static uint8_t s_image[61];
static bsp_canfd_frame_t s_sent[128];
static uint32_t s_count;
static uint32_t s_checks;
static uint32_t s_mutations;
static uint32_t s_fail_at;
static uint32_t s_resets;
static bool s_reject_left_ota_send;

static void check(bool condition, const char *expression, uint32_t line)
{
    s_checks++;
    if (!condition)
    {
        printf("FAIL line %u: %s\n", line, expression);
        exit(EXIT_FAILURE);
    }
}
static void put16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
}
static void put32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}
int32_t bsp_flash_init(void)
{
    return BSP_FLASH_OK;
}
int32_t bsp_flash_read(uint32_t address, uint8_t *data, uint32_t length)
{
    if ((address >= FLASH_BYTES) || (length > FLASH_BYTES - address) || (data == NULL))
    {
        return -BSP_FLASH_ERR_PARAM;
    }
    memcpy(data, &s_flash[address], length);
    return BSP_FLASH_OK;
}
int32_t bsp_flash_erase(uint32_t address, uint32_t length)
{
    if ((address < OTA_APP_BASE) || (address >= OTA_RECORD_B + OTA_SECTOR_SIZE) ||
        (length > OTA_RECORD_B + OTA_SECTOR_SIZE - address) ||
        ((address % BSP_FLASH_ERASE_SIZE) != 0U) || ((length % BSP_FLASH_ERASE_SIZE) != 0U))
    {
        return -BSP_FLASH_ERR_PARAM;
    }
    s_mutations++;
    if ((s_fail_at != 0U) && (s_mutations == s_fail_at))
    {
        return -BSP_FLASH_ERR_DRIVER;
    }
    memset(&s_flash[address], BSP_FLASH_ERASED_VALUE, length);
    return BSP_FLASH_OK;
}
int32_t bsp_flash_write(uint32_t address, const uint8_t *data, uint32_t length)
{
    uint32_t index;
    if ((address < OTA_APP_BASE) || (address >= OTA_RECORD_B + OTA_SECTOR_SIZE) ||
        (length > OTA_RECORD_B + OTA_SECTOR_SIZE - address) ||
        ((address % BSP_FLASH_WRITE_SIZE) != 0U) || ((length % BSP_FLASH_WRITE_SIZE) != 0U))
    {
        return -BSP_FLASH_ERR_PARAM;
    }
    s_mutations++;
    if ((s_fail_at != 0U) && (s_mutations == s_fail_at))
    {
        return -BSP_FLASH_ERR_DRIVER;
    }
    for (index = 0U; index < length; index++)
    {
        if ((s_flash[address + index] & data[index]) != data[index])
        {
            return -BSP_FLASH_ERR_DRIVER;
        }
    }
    memcpy(&s_flash[address], data, length);
    return BSP_FLASH_OK;
}
void NVIC_SystemReset(void)
{
    s_resets++;
}
static bool send_frame(const bsp_canfd_frame_t *frame, void *user)
{
    (void)user;
    if (s_reject_left_ota_send && (frame->id == 0x401U))
    {
        return false;
    }
    CHECK(s_count < 128U);
    s_sent[s_count++] = *frame;
    return true;
}
static bool read_image(uint32_t offset, uint8_t *data, uint32_t length, void *user)
{
    (void)user;
    if ((offset > sizeof(s_image)) || (length > sizeof(s_image) - offset))
    {
        return false;
    }
    memcpy(data, &s_image[offset], length);
    return true;
}
static bsp_canfd_frame_t frame_of(uint32_t id, uint8_t command, uint8_t length)
{
    bsp_canfd_frame_t frame = {0};
    frame.id = id;
    frame.fd_format = true;
    frame.brs_enable = true;
    frame.data_len = length;
    frame.dlc = (length == 8U)    ? 8U
                : (length == 16U) ? 10U
                : (length == 24U) ? 12U
                : (length == 32U) ? 13U
                                  : 15U;
    frame.data[0] = command;
    return frame;
}
static void test_fast_load_feedback(void)
{
    canfd_master_node_status_t status;
    CHECK(CANFD_MasterInit(send_frame, NULL));
    bsp_canfd_frame_t frame = frame_of(0x201U, CANFD_CMD_FAST_STATUS, 24U);
    frame.data[1] = 7U;
    put16(&frame.data[2], 1U);
    CANFD_MasterReceive(&frame, 10U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.fast_valid && !status.load_torque_valid);

    put16(&frame.data[2], 2U);
    put16(&frame.data[22], 0xFF06U);
    CANFD_MasterReceive(&frame, UINT32_MAX - 5U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.load_torque_valid && status.load_torque_cnm == -250);
    CHECK(CANFD_MasterGetNode(2U, &status) && !status.load_torque_valid);
    put16(&frame.data[22], 0x8000U);
    CANFD_MasterReceive(&frame, UINT32_MAX - 4U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.load_torque_valid && status.load_torque_cnm == -250);
    CANFD_MasterProcess(23U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.load_torque_valid);
    CANFD_MasterProcess(24U);
    CHECK(CANFD_MasterGetNode(1U, &status) && !status.load_torque_valid && status.load_torque_cnm == 0);

    put16(&frame.data[2], 3U);
    CANFD_MasterReceive(&frame, 25U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.load_torque_valid && status.load_torque_cnm == 0);
    put16(&frame.data[2], 4U);
    put16(&frame.data[22], 0x80FAU);
    CANFD_MasterReceive(&frame, 26U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.load_torque_valid && status.load_torque_cnm == 250);
    put16(&frame.data[2], 5U);
    put16(&frame.data[22], 0U);
    CANFD_MasterReceive(&frame, 27U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.fast_valid && !status.load_torque_valid);
}

static void test_motor_iq_limit_write(void)
{
    static const uint8_t limit_bytes[] = {0x00U, 0x00U, 0xA0U, 0x41U};
    const uint16_t address = 0x0242U;
    const uint8_t left_node = 1U;
    const uint8_t reply_bit = 1U << 6U;
    bsp_canfd_frame_t frame;
    canfd_master_node_status_t status;
    s_count = 0U;
    CHECK(CANFD_MasterInit(send_frame, NULL));
    CHECK(CANFD_MasterBuildMotorFloatWrite(left_node, address, 20.0F, &frame));
    CHECK(frame.id == (0x380U + left_node) && frame.data_len == 12U && frame.dlc == 9U);
    CHECK(frame.data[0] == CANFD_CMD_PARAMETER_WRITE && frame.data[6] == 2U && frame.data[7] == 0U);
    CHECK(memcmp(&frame.data[8], limit_bytes, sizeof(limit_bytes)) == 0);
    CHECK(CANFD_MasterSubmit(&frame, false, 0U, 10U));
    CANFD_MasterProcess(10U);
    CHECK(s_count == 1U);
    frame = frame_of(0x180U + left_node, CANFD_CMD_ACK, 8U);
    frame.data[1] = CANFD_CMD_PARAMETER_WRITE;
    memcpy(&frame.data[2], &s_sent[0].data[2], sizeof(uint16_t));
    CANFD_MasterReceive(&frame, 11U);
    CHECK(CANFD_MasterGetNode(left_node, &status) && status.transaction == CANFD_MASTER_WAITING);
    frame = s_sent[0];
    frame.id = 0x3C0U + left_node;
    frame.data[0] = (uint8_t)(CANFD_CMD_PARAMETER_READ | reply_bit);
    frame.data[1] = 0U;
    CANFD_MasterReceive(&frame, 11U);
    CHECK(CANFD_MasterGetNode(left_node, &status) && status.transaction == CANFD_MASTER_WAITING);
    frame.data[0] = (uint8_t)(CANFD_CMD_PARAMETER_WRITE | reply_bit);
    CANFD_MasterReceive(&frame, 12U);
    CHECK(CANFD_MasterGetNode(left_node, &status) && status.transaction == CANFD_MASTER_ACKED);
    CHECK(status.parameter_valid && status.parameter_id == address);
    CHECK(memcmp(status.parameter_value, limit_bytes, sizeof(limit_bytes)) == 0);
}

static void test_motor_version_request(void)
{
    canfd_master_node_status_t status;
    bsp_canfd_frame_t slow = frame_of(0x281U, CANFD_CMD_SLOW_STATUS, 32U);
    bsp_canfd_frame_t response = frame_of(0x3C1U, 0x50U, 12U);
    bsp_canfd_frame_t disable;
    response.dlc = 9U;
    s_count = 0U;
    CHECK(CANFD_MasterInit(send_frame, NULL));
    CHECK(!CANFD_MasterRequestFirmwareVersion(1U, 0U));
    slow.data[1] = 2U;
    slow.data[12] = 1U;
    put32(&slow.data[4], 2000U);
    put32(&slow.data[8], 0x00010000U);
    CANFD_MasterReceive(&slow, 100U);
    CHECK(CANFD_MasterRequestFirmwareVersion(1U, 100U));
    CHECK(s_count == 1U && s_sent[0].id == 0x381U && s_sent[0].data[4] == 1U && s_sent[0].data[6] == 0U);
    CHECK(!CANFD_MasterRequestFirmwareVersion(1U, 101U));
    CHECK(CANFD_MasterBuildAction(1U, 0U, 0U, &disable));
    CHECK(CANFD_MasterSubmit(&disable, false, 0U, 101U));
    response.data[4] = 1U;
    put32(&response.data[8], 0x0100004EU);
    CANFD_MasterReceive(&response, 102U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.firmware_full_version == 0x0100004EU);
    CHECK(status.transaction == CANFD_MASTER_WAITING && status.last_command == CANFD_CMD_ACTION);
    CHECK(CANFD_MasterGetNode(2U, &status) && status.firmware_full_version == 0U);

    put32(&slow.data[4], 5U);
    CANFD_MasterReceive(&slow, 200U);
    CANFD_MasterReceive(&response, 201U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.firmware_full_version == 0U);
    CHECK(CANFD_MasterCancelTransaction(1U, status.last_command_sequence));
    CHECK(CANFD_MasterRequestFirmwareVersion(1U, 202U));
    put16(&response.data[2], 2U);
    put32(&response.data[8], 0x01000050U);
    CANFD_MasterReceive(&response, 203U);
    CHECK(CANFD_MasterGetNode(1U, &status) && status.firmware_full_version == 0x01000050U);
}

static void test_commands(void)
{
    bsp_canfd_frame_t request;
    bsp_canfd_frame_t response;
    canfd_master_node_status_t status;
    const uint8_t vector[] = "123456789";
    CHECK(CANFD_ProtocolCRC16(vector, 9U) == 0x29B1U);
    CHECK(CANFD_ProtocolCRC32(vector, 9U) == 0xCBF43926U);
    CHECK(CANFD_MasterInit(send_frame, NULL));
    s_count = 0U;
    CHECK(CANFD_MasterBuildAction(1U, 1U, 1U, &request));
    CHECK(CANFD_MasterSubmit(&request, false, 0U, 0U));
    CANFD_MasterProcess(0U);
    CHECK(s_count == 1U);
    response = frame_of(0x181U, CANFD_CMD_ACK, 8U);
    response.data[1] = CANFD_CMD_ACTION;
    put16(&response.data[2], 1U);
    CANFD_MasterReceive(&response, 1U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.transaction == CANFD_MASTER_WAITING);
    CANFD_MasterProcess(49U);
    CHECK(s_count == 1U);
    CANFD_MasterProcess(50U);
    CANFD_MasterProcess(100U);
    CANFD_MasterProcess(150U);
    CANFD_MasterProcess(200U);
    CHECK(s_count == 4U);
    CHECK(memcmp(&s_sent[0], &s_sent[3], sizeof(request)) == 0);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.transaction == CANFD_MASTER_TIMED_OUT);
    CHECK(CANFD_MasterBuildVelocity(1U, -1500000, 500U, 300U, 20U, &request));
    CHECK(request.data_len == 20U && request.dlc == 11U);
    CHECK(CANFD_MasterSubmit(&request, true, 5U, UINT32_MAX - 2U));
    s_count = 0U;
    CANFD_MasterProcess(UINT32_MAX - 2U);
    CANFD_MasterProcess(1U);
    CHECK(s_count == 1U);
    CANFD_MasterProcess(2U);
    CHECK(s_count == 2U);
    CANFD_MasterStopCycle(1U);
    CANFD_MasterProcess(7U);
    CHECK(s_count == 2U);
    response = frame_of(0x201U, CANFD_CMD_FAST_STATUS, 24U);
    response.data[1] = 2U;
    put32(&response.data[4], (uint32_t)-1500000);
    put16(&response.data[12], (uint16_t)-35);
    CANFD_MasterReceive(&response, 10U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.fast_valid && status.velocity_mrpm == -1500000 && status.current_ca == -35);
    put16(&response.data[2], 3U);
    CANFD_MasterReceive(&response, 15U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.lost_status_frames == 2U);
    CHECK(CANFD_MasterBuildParameterRead(1U, 0x12U, 0U, &request));
    CHECK(CANFD_MasterSubmit(&request, false, 0U, 20U));
    CANFD_MasterProcess(20U);
    response = frame_of(0x3C1U, CANFD_CMD_PARAMETER_READ, 16U);
    memcpy(&response.data[2], &s_sent[s_count - 1U].data[2], 2U);
    put16(&response.data[4], 0x12U);
    response.data[6] = 5U;
    response.data[7] = 9U;
    CANFD_MasterReceive(&response, 21U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.transaction == CANFD_MASTER_WAITING);
    response.data[7] = 4U;
    put32(&response.data[8], 42U);
    CANFD_MasterReceive(&response, 22U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.transaction == CANFD_MASTER_ACKED && status.parameter_valid);
    CHECK(CANFD_MasterBuildAction(1U, 1U, 1U, &request));
    CHECK(CANFD_MasterSubmit(&request, false, 0U, 30U));
    CHECK(CANFD_MasterBuildEmergency(1U, 2U, 1U, &request));
    s_count = 0U;
    CHECK(CANFD_MasterSubmit(&request, false, 0U, 30U));
    CANFD_MasterProcess(30U);
    CANFD_MasterProcess(200U);
    CHECK(s_count == 1U && s_sent[0].data[0] == CANFD_CMD_EMERGENCY);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.transaction == CANFD_MASTER_NACKED);
    CHECK(CANFD_MasterBuildAction(1U, 1U, 1U, &request));
    request.data[0] = CANFD_CMD_ACK;
    CHECK(!CANFD_MasterSubmit(&request, false, 0U, 210U));
}
static void test_two_motor_control(void)
{
    bsp_canfd_frame_t request;
    bsp_canfd_frame_t response;
    canfd_master_node_status_t status;
    uint8_t node;
    uint32_t index;

    CHECK(CANFD_MasterInit(send_frame, NULL));
    s_count = 0U;
    for (node = CANFD_TX_MOTOR_NODE_LEFT; node <= CANFD_TX_MOTOR_NODE_RIGHT; node++)
    {
        CHECK(CANFD_MasterBuildVelocity(node, 0, 0U, 0U,
                                        CANFD_TX_MOTOR_TIMEOUT_MS, &request));
        CHECK(CANFD_MasterSubmit(&request, true, CANFD_TX_TASK_PERIOD_MS, 0U));
    }
    CANFD_MasterProcess(0U);
    CHECK(s_count == 2U);
    CANFD_MasterProcess(5U);
    CHECK(s_count == 4U);
    CANFD_MasterProcess(10U);
    CHECK(s_count == 6U);
    CANFD_MasterProcess(20U);
    CHECK(s_count == 8U);
    for (index = 0U; index < s_count; index++)
    {
        CHECK(s_sent[index].id == 0x101U + (index % 2U));
        CHECK(s_sent[index].fd_format && s_sent[index].brs_enable);
        CHECK(s_sent[index].data_len == 20U && s_sent[index].dlc == 11U);
        CHECK(s_sent[index].data[0] == CANFD_CMD_VELOCITY);
        CHECK(s_sent[index].data[1] == (1U << 2U));
        CHECK(s_sent[index].data[2] == (uint8_t)(index / 2U));
        CHECK(s_sent[index].data[3] == 0U);
        CHECK(s_sent[index].data[4] == 0U && s_sent[index].data[7] == 0U);
        CHECK(s_sent[index].data[16] == CANFD_TX_MOTOR_TIMEOUT_MS);
        CHECK(s_sent[index].data[17] == 0U && s_sent[index].data[18] == 0U &&
              s_sent[index].data[19] == 0U);
    }
    /* Late service sends only the latest command, without a catch-up burst. */
    CANFD_MasterProcess(55U);
    CANFD_MasterProcess(55U);
    CHECK(s_count == 10U);
    for (node = CANFD_TX_MOTOR_NODE_LEFT; node <= CANFD_TX_MOTOR_NODE_RIGHT; node++)
    {
        response = frame_of(0x200U + node, CANFD_CMD_FAST_STATUS, 24U);
        response.data[1] = 2U;
        put32(&response.data[4], (uint32_t)(-(int32_t)node * 1000));
        CANFD_MasterReceive(&response, 56U);
        CHECK(CANFD_MasterGetNode(node, &status));
        CHECK(status.fast_valid && status.velocity_mrpm == -(int32_t)node * 1000);
        CHECK(status.fast_received_ms == 56U && status.cyclic_enabled);
    }
    CANFD_MasterStopCycle(CANFD_TX_MOTOR_NODE_LEFT);
    CANFD_MasterProcess(65U);
    CHECK(s_count == 11U && s_sent[10].id == 0x102U);
    CHECK(s_sent[10].data[2] == 5U);
}

static void ota_ack(const bsp_canfd_frame_t *request, uint32_t now)
{
    bsp_canfd_frame_t reply = frame_of(request->id + 0x80U, CANFD_CMD_OTA_ACK, 16U);
    reply.data[1] = request->data[0];
    memcpy(&reply.data[2], &request->data[2], 6U);
    if (request->data[0] == CANFD_CMD_OTA_DATA)
    {
        memcpy(&reply.data[8], &request->data[8], 4U);
    }
    CANFD_MasterReceive(&reply, now);
}
static void test_remote_ota(void)
{
    canfd_master_image_t image = {0};
    canfd_master_ota_status_t status = {0};
    bsp_canfd_frame_t request;
    bsp_canfd_frame_t response;
    uint32_t index;
    uint32_t now = 0U;
    uint32_t blocks = 0U;
    CHECK(CANFD_MasterInit(send_frame, NULL));
    s_count = 0U;
    for (index = 0U; index < sizeof(s_image); index++)
    {
        s_image[index] = (uint8_t)index;
    }
    image.session = 0x12345678U;
    image.size = sizeof(s_image);
    image.crc32 = CANFD_ProtocolCRC32(s_image, sizeof(s_image));
    image.version = 0x00010002U;
    image.read = read_image;
    CHECK(CANFD_MasterOTAStart(1U, &image));
    for (index = 0U; index < 20U; index++)
    {
        CANFD_MasterProcess(now);
        now += 5U;
        if (s_count == 0U)
        {
            continue;
        }
        request = s_sent[s_count - 1U];
        s_count = 0U;
        if (request.data[0] == CANFD_CMD_OTA_DATA)
        {
            CHECK(CANFD_ProtocolCRC16(&request.data[4], 58U) ==
                  (uint16_t)(request.data[62] | ((uint16_t)request.data[63] << 8U)));
            CHECK(request.data[12] == ((blocks == 0U) ? 48U : 13U));
            blocks++;
        }
        ota_ack(&request, now);
        CANFD_MasterOTAGetStatus(&status);
        if (status.state == CANFD_OTA_WAIT_BOOT)
        {
            break;
        }
    }
    CHECK(blocks == 2U && status.acknowledged_bytes == sizeof(s_image));
    CHECK(status.state == CANFD_OTA_WAIT_BOOT);
    now += 100U;
    CANFD_MasterProcess(now);
    CHECK(s_count == 1U && s_sent[0].id == 0x101U &&
          s_sent[0].data[0] == CANFD_CMD_ACTION && s_sent[0].data[4] == 0U);
    s_count = 0U;
    response = frame_of(0x281U, CANFD_CMD_SLOW_STATUS, 32U);
    response.data[1] = 2U;
    response.data[12] = 1U;
    put32(&response.data[8], image.version);
    CANFD_MasterReceive(&response, now);
    CANFD_MasterOTAGetStatus(&status);
    CHECK(status.state == CANFD_OTA_COMPLETE);
    image.crc32 ^= 1U;
    CHECK(CANFD_MasterOTAStart(1U, &image));
    CANFD_MasterProcess(now);
    CANFD_MasterOTAGetStatus(&status);
    CHECK(status.state == CANFD_OTA_FAILED);
    image.crc32 ^= 1U;
    CHECK(CANFD_MasterOTAStart(1U, &image));
    s_count = 0U;
    CANFD_MasterProcess(0U);
    CHECK(!CANFD_MasterOTAQuery(0U));
    CANFD_MasterProcess(0U);
    for (index = 1U; index <= 6U; index++)
    {
        CANFD_MasterProcess(index * CANFD_MASTER_OTA_TIMEOUT_MS);
    }
    CHECK(s_count == 6U);
    CHECK(memcmp(&s_sent[0], &s_sent[5], sizeof(request)) == 0);
    CANFD_MasterOTAGetStatus(&status);
    CHECK(status.state == CANFD_OTA_FAILED && status.result == 0xFFU);
}
static void test_parallel_motor_ota(void)
{
    const canfd_master_image_t image = {
        .session = 0x12345678U,
        .size = sizeof(s_image),
        .crc32 = CANFD_ProtocolCRC32(s_image, sizeof(s_image)),
        .version = 0x00010002U,
        .read = read_image,
    };
    canfd_master_ota_status_t left;
    canfd_master_ota_status_t right;
    CHECK(CANFD_MasterInit(send_frame, NULL));
    CHECK(CANFD_MasterOTAStartVerified(0U, 1U, &image, 5U));
    CHECK(!CANFD_MasterOTAStartVerified(1U, 1U, &image, 5U));
    CHECK(CANFD_MasterOTAStartVerified(1U, 2U, &image, 5U));
    CHECK(!CANFD_MasterOTAStart(3U, &image));
    s_count = 0U;
    CANFD_MasterProcess(5U);
    CHECK(s_count == 1U && s_sent[0].id == 0x401U && s_sent[0].data[0] == CANFD_CMD_OTA_START);
    ota_ack(&s_sent[0], 5U);
    CANFD_MasterProcess(10U);
    CHECK(s_count == 1U);
    CANFD_MasterProcess(15U);
    CHECK(s_count == 2U && s_sent[1].id == 0x401U && s_sent[1].data[0] == CANFD_CMD_OTA_ERASE);
    ota_ack(&s_sent[1], 15U);
    CHECK(!CANFD_MasterOTAProcessReady(15U) && s_count == 2U);
    CANFD_MasterProcess(15U);
    CHECK(s_count == 3U && s_sent[2].id == 0x402U && s_sent[2].data[0] == CANFD_CMD_OTA_START);
    ota_ack(&s_sent[2], 15U);
    CANFD_MasterProcess(25U);
    CHECK(s_count == 4U && s_sent[3].id == 0x402U && s_sent[3].data[0] == CANFD_CMD_OTA_ERASE);
    ota_ack(&s_sent[3], 25U);

    s_reject_left_ota_send = true;
    CHECK(CANFD_MasterOTAProcessReady(25U));
    CHECK(s_count == 5U && s_sent[4].id == 0x402U && s_sent[4].data[0] == CANFD_CMD_OTA_DATA);
    ota_ack(&s_sent[4], 25U);
    s_reject_left_ota_send = false;
    CHECK(!CANFD_MasterOTAProcessReady(25U));
    CHECK(s_count == 7U && s_sent[5].id == 0x401U && s_sent[5].data[0] == CANFD_CMD_OTA_DATA &&
          s_sent[6].id == 0x402U && s_sent[6].data[0] == CANFD_CMD_OTA_DATA);
    CHECK(CANFD_MasterOTAGetMotorStatus(0U, &left) && (left.retries == 0U));

    bsp_canfd_frame_t nack = frame_of(0x481U, CANFD_CMD_OTA_NACK, 16U);
    nack.data[1] = CANFD_CMD_OTA_DATA;
    memcpy(&nack.data[2], &s_sent[5].data[2], 10U);
    nack.data[12] = 4U;
    CANFD_MasterReceive(&nack, 25U);
    ota_ack(&s_sent[6], 25U);
    CHECK(CANFD_MasterOTAGetMotorStatus(0U, &left) && (left.state == CANFD_OTA_FAILED) && (left.result == 4U));
    CHECK(CANFD_MasterOTAGetMotorStatus(1U, &right) && (right.state == CANFD_OTA_RUNNING) &&
          (right.command == CANFD_CMD_OTA_VERIFY) && (right.acknowledged_bytes == sizeof(s_image)));
    CANFD_MasterOTAOnBusOff();
    CHECK(!CANFD_MasterOTABusy());
    CHECK(CANFD_MasterOTAGetMotorStatus(1U, &right) && (right.state == CANFD_OTA_FAILED));
}

static void initialize_flash(void)
{
    memset(s_flash, BSP_FLASH_ERASED_VALUE, sizeof(s_flash));
    put32(&s_flash[OTA_APP_BASE], OTA_SRAM_END);
    put32(&s_flash[OTA_APP_BASE + 4U], OTA_APP_BASE + 9U);
    s_mutations = 0U;
    s_fail_at = 0U;
    CHECK(OTA_BootPrepare());
}
static void test_boot(void)
{
    ota_boot_record_t before;
    ota_boot_record_t record;
    uint32_t crc;
    uint32_t cut;
    initialize_flash();
    CHECK(OTA_RecordLoad(&before));
    record = before;
    record.active_version++;
    s_fail_at = s_mutations + 3U; /* 正文已写入，提交标志写入中断。 */
    CHECK(!OTA_RecordSave(&record));
    s_fail_at = 0U;
    CHECK(OTA_RecordLoad(&record));
    CHECK(record.active_version == before.active_version);
    for (cut = 1U; cut <= 32U; cut++)
    {
        initialize_flash();
        memset(&s_flash[OTA_UPDATE_BASE], 0x5AU, 512U);
        put32(&s_flash[OTA_UPDATE_BASE], OTA_SRAM_END);
        put32(&s_flash[OTA_UPDATE_BASE + 4U], OTA_APP_BASE + 9U);
        crc = OTA_CRC32(&s_flash[OTA_UPDATE_BASE], 512U);
        CHECK(OTA_StageImage(512U, crc, OTA_FIRMWARE_VERSION + 1U, 1U));
        s_fail_at = s_mutations + cut;
        CHECK(!OTA_BootPrepare());
        s_fail_at = 0U;
        CHECK(OTA_BootPrepare());
        CHECK(memcmp(&s_flash[OTA_APP_BASE], &s_flash[OTA_UPDATE_BASE], 512U) == 0);
        CHECK(OTA_RecordLoad(&record));
        CHECK(record.state == OTA_BOOT_CLEAN && record.active_version == OTA_FIRMWARE_VERSION + 1U);
    }
    initialize_flash();
    CHECK(!OTA_CopyImage(OTA_UPDATE_BASE, OTA_APP_BASE, 512U, 1U));
    CHECK(OTA_BootPrepare());
    CHECK(!OTA_VectorValid(OTA_BOOT_BASE, 512U));
}
static void local_request(bsp_canfd_frame_t *request, uint16_t sequence)
{
    request->id = CANFD_LOCAL_UPDATE_REQUEST_ID;
    put16(&request->data[2], sequence);
    CANFD_LocalUpdateReceive(request, true);
    CANFD_LocalUpdateProcess(false);
    CHECK(s_sent[s_count - 1U].data[0] == CANFD_CMD_OTA_ACK);
}
static void test_local_ota(void)
{
    bsp_canfd_frame_t request;
    uint32_t crc;
    uint32_t mutations;
    initialize_flash();
    s_count = 0U;
    s_resets = 0U;
    memset(s_image, 0xA5U, sizeof(s_image));
    put32(&s_image[0], OTA_SRAM_END);
    put32(&s_image[4], OTA_APP_BASE + 9U);
    crc = CANFD_ProtocolCRC32(s_image, sizeof(s_image));
    CANFD_LocalUpdateInit(send_frame, NULL);
    request = frame_of(CANFD_LOCAL_UPDATE_REQUEST_ID, CANFD_CMD_OTA_START, 32U);
    request.data[1] = 1U;
    put32(&request.data[4], 1U);
    put32(&request.data[8], sizeof(s_image));
    put32(&request.data[12], crc);
    put16(&request.data[16], 48U);
    put16(&request.data[18], 2U);
    const uint32_t version = OTA_FIRMWARE_VERSION + 1U;
    request.data[20] = (uint8_t)(version >> 16U);
    request.data[21] = (uint8_t)(version >> 8U);
    request.data[22] = (uint8_t)version;
    local_request(&request, 0U);
    request = frame_of(CANFD_LOCAL_UPDATE_REQUEST_ID, CANFD_CMD_OTA_ERASE, 8U);
    request.data[1] = 1U;
    put32(&request.data[4], 1U);
    local_request(&request, 1U);
    mutations = s_mutations;
    local_request(&request, 1U);
    CHECK(s_mutations == mutations);
    request = frame_of(CANFD_LOCAL_UPDATE_REQUEST_ID, CANFD_CMD_OTA_DATA, 64U);
    put32(&request.data[4], 1U);
    put16(&request.data[12], 48U);
    memcpy(&request.data[14], s_image, 48U);
    put16(&request.data[62], CANFD_ProtocolCRC16(&request.data[4], 58U));
    local_request(&request, 2U);
    mutations = s_mutations;
    local_request(&request, 2U);
    CHECK(s_mutations == mutations);
    memset(&request.data[14], 0, 48U);
    put32(&request.data[8], 1U);
    put16(&request.data[12], 13U);
    memcpy(&request.data[14], &s_image[48], 13U);
    put16(&request.data[62], CANFD_ProtocolCRC16(&request.data[4], 58U));
    local_request(&request, 3U);
    CHECK(memcmp(&s_flash[OTA_UPDATE_BASE], s_image, sizeof(s_image)) == 0);
    CHECK(s_flash[OTA_UPDATE_BASE + sizeof(s_image)] == 0xFFU);
    request = frame_of(CANFD_LOCAL_UPDATE_REQUEST_ID, CANFD_CMD_OTA_VERIFY, 16U);
    request.data[1] = 1U;
    put32(&request.data[4], 1U);
    put32(&request.data[8], sizeof(s_image));
    put32(&request.data[12], crc);
    local_request(&request, 4U);
    request = frame_of(CANFD_LOCAL_UPDATE_REQUEST_ID, CANFD_CMD_OTA_ACTIVATE, 8U);
    request.data[1] = 1U;
    put32(&request.data[4], 1U);
    local_request(&request, 5U);
    CANFD_LocalUpdateProcess(false);
    CHECK(s_resets == 0U);
    CANFD_LocalUpdateProcess(true);
    CHECK(s_resets == 1U);
    CHECK(OTA_BootPrepare());
    CHECK(memcmp(&s_flash[OTA_APP_BASE], s_image, sizeof(s_image)) == 0);
}
#include "mainboard_registers.h"
#include "mainboard_control.h"
static void test_mainboard_registers(void)
{
    bsp_canfd_frame_t request = {0};
    bsp_canfd_frame_t reply;
    MB_Init();
    CHECK(MB_LocalEnabled());
    request.id = MB_HEARTBEAT_ID;
    request.fd_format = true;
    request.brs_enable = true;
    request.dlc = 8U;
    request.data_len = 8U;
    request.data[0] = 1U;
    request.data[1] = 1U;
    CHECK(MB_Receive(&request, &reply, 100U, true));
    CHECK(MB_Owner() == MB_OWNER_LOCAL);
    CHECK(MB_Receive(&request, &reply, 100U, false));
    CHECK(MB_Owner() == MB_OWNER_PENDING);
    CHECK(!MB_LocalEnabled());
    MB_Tick(110U, false);
    CHECK(MB_Owner() == MB_OWNER_PENDING);
    MB_Tick(120U, true);
    CHECK(MB_Owner() == MB_OWNER_BRAIN);
    MB_Tick(599U, true);
    CHECK(MB_Owner() == MB_OWNER_BRAIN);
    MB_Tick(600U, true);
    CHECK(MB_Owner() == MB_OWNER_LOCAL);
    CHECK(MB_LocalEnabled());
    CHECK(MB_FallbackPending());
    CHECK(!MB_StopRequired());
    CHECK(MB_Receive(&request, &reply, 610U, false));
    CHECK(MB_Owner() == MB_OWNER_PENDING);
    request.data[1] = 0U;
    CHECK(MB_Receive(&request, &reply, 611U, false));
    CHECK(MB_Owner() == MB_OWNER_LOCKED);
    request.id = MB_REQUEST_ID;
    request.data[0] = 2U;
    request.data[2] = 35U;
    put32(&request.data[4], 1U);
    CHECK(MB_Receive(&request, &reply, 620U, false));
    CHECK(reply.data[1] == 3U);
    MB_StopAccepted();
    CHECK(MB_Receive(&request, &reply, 620U, false));
    CHECK(reply.data[1] == 0U);
    CHECK(MB_LocalEnabled());
    request.data[2] = 34U;
    put32(&request.data[4], 99U);
    CHECK(MB_Receive(&request, &reply, 620U, false));
    CHECK(reply.data[1] == 3U);
    request.data[2] = 0U;
    CHECK(MB_Receive(&request, &reply, 620U, false));
    CHECK(reply.data[1] == 3U);
    request.data[2] = 255U;
    CHECK(MB_Receive(&request, &reply, 620U, false));
    CHECK(reply.data[1] == 2U);
    request.is_extended_id = true;
    CHECK(!MB_Receive(&request, &reply, 620U, false));
    request.is_extended_id = false;
    MB_Init();
    request.id = MB_HEARTBEAT_ID;
    request.data[0] = 1U;
    request.data[1] = 1U;
    CHECK(MB_Receive(&request, &reply, UINT32_MAX - 100U, false));
    MB_Tick(100U, true);
    CHECK(MB_Owner() == MB_OWNER_BRAIN);
    MB_Tick(500U, true);
    CHECK(MB_Owner() == MB_OWNER_LOCAL);
    CHECK(MB_FallbackPending());
}
static uint16_t s_test_status_sequence;
static void motor_status(uint8_t node, uint8_t state, uint32_t faults, uint32_t now)
{
    bsp_canfd_frame_t frame = frame_of(0x200U + node, CANFD_CMD_FAST_STATUS, 24U);
    frame.data[1] = state;
    put16(&frame.data[2], ++s_test_status_sequence);
    put32(&frame.data[18], faults);
    CANFD_MasterReceive(&frame, now);
}
static void motor_ack(uint8_t node, uint8_t result, uint8_t state, uint32_t now)
{
    canfd_master_node_status_t status;
    bsp_canfd_frame_t frame = frame_of(0x180U + node, (result == 0U) ? CANFD_CMD_ACK : CANFD_CMD_NACK, 8U);
    CHECK(CANFD_MasterGetNode(node, &status));
    frame.data[1] = CANFD_CMD_ACTION;
    put16(&frame.data[2], status.last_command_sequence);
    frame.data[4] = state;
    frame.data[5] = result;
    CANFD_MasterReceive(&frame, now);
}
static uint32_t control_register(uint16_t address, uint32_t now)
{
    bsp_canfd_frame_t request = frame_of(MB_REQUEST_ID, 1U, 8U);
    bsp_canfd_frame_t reply;
    put16(&request.data[2], address);
    CHECK(MB_Receive(&request, &reply, now, false));
    CHECK(reply.data[1] == 0U);
    return (uint32_t)reply.data[4] | ((uint32_t)reply.data[5] << 8U) |
           ((uint32_t)reply.data[6] << 16U) | ((uint32_t)reply.data[7] << 24U);
}
static void control_fixture(void)
{
    MB_Init();
    MB_ControlInit();
    CHECK(CANFD_MasterInit(send_frame, NULL));
    s_count = 0U;
    s_test_status_sequence = 0U;
    MB_Tick(499U, true);
    CHECK(!MB_FallbackPending());
    MB_Tick(500U, true);
    CHECK(MB_FallbackPending() && MB_LocalEnabled());
    motor_status(2U, 8U, 1U, 500U);
}
static void check_disable_only(void)
{
    uint32_t index;
    for (index = 0U; index < s_count; index++)
    {
        CHECK(s_sent[index].data[0] == CANFD_CMD_ACTION);
        CHECK(s_sent[index].data_len == 8U);
        CHECK(s_sent[index].data[4] == 0U && s_sent[index].data[5] == 0U);
        CHECK((s_sent[index].data[1] & (1U << 2U)) == 0U);
    }
}
static void test_timeout_disable(void)
{
    canfd_master_node_status_t status;
    control_fixture();
    motor_status(1U, 5U, 0U, 500U);
    MB_ServiceControl(500U);
    CANFD_MasterProcess(500U);
    CHECK(s_count == 2U);
    check_disable_only();
    motor_ack(1U, 0U, 2U, 510U);
    motor_ack(2U, 0U, 8U, 510U);
    motor_status(1U, 2U, 0U, 515U);
    MB_ServiceControl(520U);
    CHECK(control_register(28U, 520U) == 4U);
    CHECK(control_register(29U, 520U) == 4U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(!status.cyclic_enabled);
    CANFD_MasterProcess(530U);
    CHECK(s_count == 2U);
    MB_ServiceControl(999U);
    CANFD_MasterProcess(999U);
    CHECK(s_count == 3U && s_sent[2].id == 0x342U && s_sent[2].data[1] == 0x0FU);
    MB_ServiceControl(1000U);
    CANFD_MasterProcess(1000U);
    CHECK(s_count == 4U && s_sent[3].id == 0x101U);
    CHECK(s_sent[3].data[0] == CANFD_CMD_ACTION && s_sent[3].data[4] == 0U);
}
static void test_disable_failure_and_ack_matching(void)
{
    canfd_master_node_status_t status;
    control_fixture();
    MB_ServiceControl(500U);
    CANFD_MasterProcess(500U);
    motor_ack(1U, 4U, 2U, 510U);
    motor_ack(2U, 0U, 3U, 510U);
    MB_ServiceControl(520U);
    CHECK(control_register(30U, 520U) == 5U);
    CHECK(control_register(31U, 520U) == 7U);
    MB_ServiceControl(1000U);
    CANFD_MasterProcess(1000U);
    CHECK(s_count == 2U);
    check_disable_only();
    control_fixture();
    MB_ServiceControl(500U);
    CANFD_MasterProcess(500U);
    MB_ServiceControl(710U);
    CHECK(control_register(28U, 710U) == 1U);
    CHECK(control_register(30U, 710U) == 6U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.transaction == CANFD_MASTER_CANCELLED);
    motor_ack(1U, 0U, 2U, 715U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.transaction == CANFD_MASTER_CANCELLED);
    MB_ServiceControl(999U);
    CANFD_MasterProcess(999U);
    CHECK(s_count == 2U);
    MB_ServiceControl(1000U);
    CANFD_MasterProcess(1000U);
    CHECK(s_count == 4U);
    check_disable_only();
}
static void test_disable_takeover_and_manual_stop(void)
{
    canfd_master_node_status_t status;
    bsp_canfd_frame_t heartbeat = frame_of(MB_HEARTBEAT_ID, 1U, 8U);
    bsp_canfd_frame_t reply;
    control_fixture();
    MB_ServiceControl(500U);
    CANFD_MasterProcess(500U);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(MB_ControlOwnsTransaction(1U, status.last_command_sequence));
    CHECK(!CANFD_MasterCancelTransaction(1U, (uint16_t)(status.last_command_sequence + 1U)));
    heartbeat.data[1] = 1U;
    CHECK(MB_Receive(&heartbeat, &reply, 510U, false));
    MB_ControlSuspend();
    MB_ServiceControl(510U);
    MB_Tick(520U, true);
    CANFD_MasterProcess(1000U);
    CHECK(s_count == 2U && MB_Owner() == MB_OWNER_BRAIN);
    CHECK(CANFD_MasterGetNode(1U, &status));
    CHECK(status.transaction == CANFD_MASTER_CANCELLED);
    CHECK(!MB_ControlOwnsTransaction(1U, status.last_command_sequence));
    control_fixture();
    MB_ServiceControl(500U);
    CANFD_MasterProcess(500U);
    MB_RequestStop();
    MB_ServiceControl(510U);
    CANFD_MasterProcess(1000U);
    MB_Tick(1000U, true);
    CHECK(s_count == 2U && MB_Owner() == MB_OWNER_LOCKED);
    CHECK(!MB_FallbackPending() && !MB_ControlOwnsMotors());
    check_disable_only();
}

static void test_standby_feedback(void)
{
    const uint8_t expected[8] = {0x07U, 0x0FU, 1U, 0U, 2U, 0U, 0U, 0U};
    canfd_master_node_status_t status;
    control_fixture();
    MB_ServiceControl(500U);
    CANFD_MasterProcess(500U);
    CHECK(s_count == 2U);
    check_disable_only();
    motor_ack(1U, 0U, 2U, 510U);
    motor_ack(2U, 0U, 8U, 510U);
    motor_status(1U, 2U, 0U, 515U);
    MB_ServiceControl(520U);
    MB_ServiceControl(539U);
    CHECK(s_count == 2U);
    for (uint32_t now = 540U; now <= 1060U; now += 40U)
    {
        const uint32_t before = s_count;
        motor_status(1U, 2U, 0U, now);
        motor_status(2U, 8U, 1U, now);
        MB_ServiceControl(now);
        CHECK(s_count == before + 2U);
        CHECK(s_sent[before].id == 0x341U && s_sent[before + 1U].id == 0x342U);
        CHECK(s_sent[before].data_len == sizeof(expected) && s_sent[before].dlc == sizeof(expected));
        CHECK(memcmp(s_sent[before].data, expected, sizeof(expected)) == 0);
        CHECK(memcmp(s_sent[before + 1U].data, expected, sizeof(expected)) == 0);
    }
    CHECK(CANFD_MasterGetNode(1U, &status) && status.transaction == CANFD_MASTER_ACKED);
    CHECK(CANFD_MasterGetNode(2U, &status) && status.transaction == CANFD_MASTER_ACKED);
    MB_RequestStop();
    const uint32_t before = s_count;
    MB_ServiceControl(1100U);
    CHECK(s_count == before);
}

static void test_standby_feedback_fallback(void)
{
    control_fixture();
    MB_ServiceControl(500U);
    CANFD_MasterProcess(500U);
    motor_ack(1U, 0U, 2U, 510U);
    motor_ack(2U, 0U, 8U, 510U);
    MB_ServiceControl(520U);
    motor_status(1U, 2U, 0U, 540U);
    motor_status(2U, 8U, 1U, 540U);
    MB_ServiceControl(540U);
    CHECK(s_count == 4U);
    bsp_canfd_frame_t unsupported = frame_of(0x241U, 0x37U, 32U);
    unsupported.data[1] = 1U;
    unsupported.data[2] = 1U;
    unsupported.data[5] = 0x0FU;
    CANFD_MasterReceive(&unsupported, 541U);
    CHECK(CANFD_MasterFeedbackQueryUnsupported(1U));
    CHECK(!CANFD_MasterFeedbackQueryUnsupported(2U));
    CHECK(!CANFD_MasterRequestFeedback(1U));
    unsupported.id = 0x242U;
    CANFD_MasterReceive(&unsupported, 542U);
    CHECK(CANFD_MasterFeedbackQueryUnsupported(2U));
    MB_ServiceControl(555U);
    CANFD_MasterProcess(555U);
    CHECK(s_count == 5U && s_sent[4].id == 0x101U);
    CHECK(s_sent[4].data[0] == CANFD_CMD_ACTION && s_sent[4].data[4] == 0U);
}

int32_t main(void)
{
    test_mainboard_registers();
    test_timeout_disable();
    test_disable_failure_and_ack_matching();
    test_standby_feedback();
    test_standby_feedback_fallback();
    test_disable_takeover_and_manual_stop();
    test_commands();
    test_fast_load_feedback();
    test_motor_version_request();
    test_motor_iq_limit_write();
    test_two_motor_control();
    test_remote_ota();
    test_parallel_motor_ota();
    test_boot();
    test_local_ota();
    printf("PASS: %u checks (protocol, remote/local OTA, power interruption recovery)\n", s_checks);
    return EXIT_SUCCESS;
}
