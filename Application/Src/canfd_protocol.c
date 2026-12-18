/*============================================================================
 * File: Application/Src/canfd_protocol.c
 * Description: This file defines the CAN FD protocol parsing and encoding logic for command/response handling.
 * Description (Chinese): 该文件定义 CAN FD 协议解析和编码逻辑，用于命令和响应处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "canfd_protocol.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <limits.h>
#include <float.h>

#define FLAG_ACK (1U << 0U)
#define FLAG_BROADCAST (1U << 1U)
#define FLAG_CYCLIC (1U << 2U)
#define FLAG_EMERGENCY (1U << 3U)
#define OTA_BOOT_PROBE_PERIOD_MS 100U
#define OTA_FLASH_COMMAND_TIMEOUT_MS 1500U
#define OTA_FLASH_COMMAND_GUARD_MS 10U
#define OTA_BOOT_DISABLE_ACTION 0U
#define CRC_INITIAL 0xFFFFFFFFUL
#define OTA_BLOCK_SIZE 48U
#define OTA_LOCAL_ERROR 0xFFU
#define MOTOR_REGISTER_FLOAT32 2U
#define MOTOR_REGISTER_UINT32 0U
#define MOTOR_FIRMWARE_REGISTER 0x0001U
#define MOTOR_VERSION_RETRY_MS 1000U
#define MOTOR_VERSION_SLOW_MAX_AGE_MS 1000U
#define MOTOR_REGISTER_READ_REPLY (CANFD_CMD_PARAMETER_READ | (1U << 6U))
#define MOTOR_REGISTER_WRITE_REPLY (CANFD_CMD_PARAMETER_WRITE | (1U << 6U))
#define MOTOR_REGISTER_DATA_BYTES 12U
#define FAST_LOAD_VALID_BIT (1U << 15U)
#define FAST_LOAD_SIGN_BIT (1U << 14U)
#define FAST_LOAD_VALUE_MASK (FAST_LOAD_VALID_BIT - 1U)

enum
{
    FCT_REQUEST_BASE = 0x340U,
    FCT_REPLY_BASE = 0x240U,
    FCT_COMMAND = 0x07U,
    FCT_READ_DIAGNOSTICS = 0x0FU,
    FCT_SINGLE_QUERY_SESSION = 1U,
    FCT_PROFILE_PAGE = 2U,
    FCT_REQUEST_BYTES = 8U,
    FCT_STATUS_REPLY = 0x37U,
    FCT_STATUS_BYTES = 32U,
    FCT_DIAGNOSTICS_REPLY = 0x3BU,
    FCT_DIAGNOSTICS_BYTES = 64U,
    FCT_RESULT_UNSUPPORTED = 0x01U
};

typedef struct
{
    canfd_master_node_status_t status;
    bsp_canfd_frame_t pending;
    bsp_canfd_frame_t cycle;
    uint16_t next_sequence;
    uint16_t cycle_period_ms;
    uint32_t cycle_ms;
    uint32_t sent_ms;
    uint32_t version_query_ms;
    uint16_t version_query_sequence;
    uint8_t attempts;
    bool version_query_sent;
    bool feedback_query_pending;
    bool feedback_query_unsupported;
} master_node_t;

typedef struct
{
    canfd_master_ota_status_t status;
    canfd_master_image_t image;
    bsp_canfd_frame_t pending;
    uint32_t source_offset;
    uint32_t source_crc;
    uint32_t sent_ms;
    uint32_t blocked_ms;
    uint32_t boot_ms;
    uint32_t boot_probe_ms;
    uint8_t attempts;
    uint8_t query_resume_command;
    bool waiting;
    bool tx_blocked;
} master_ota_t;

/* Access is serialized by the application's protocol mutex. */
static master_node_t s_nodes[CANFD_MASTER_NODE_MAX + 1U];
enum { MOTOR_OTA_SLOT_COUNT = 2U };

static master_ota_t s_ota;
static master_ota_t s_motor_ota[MOTOR_OTA_SLOT_COUNT];
static canfd_master_send_t s_send;
static void *s_send_user;

/* Decode one little-endian 16-bit protocol value / 解码一个小端序 16 位协议值 */
static uint16_t get_u16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}
/* Decode one little-endian 32-bit protocol value / 解码一个小端序 32 位协议值 */
static uint32_t get_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) | ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}
/* Decode a signed 32-bit two's-complement value / 解码一个 32 位二进制补码有符号值 */
static int32_t get_i32(const uint8_t *data)
{
    uint32_t value = get_u32(data); /* Unsigned representation read from the frame / 从帧中读取的无符号表示 */
    if (value <= (uint32_t)INT32_MAX)
    {
        return (int32_t)value;
    }
    return -1 - (int32_t)(UINT32_MAX - value);
}
/* Decode a signed 16-bit two's-complement value / 解码一个 16 位二进制补码有符号值 */
static int16_t get_i16(const uint8_t *data)
{
    uint16_t value = get_u16(data); /* Unsigned representation read from the frame / 从帧中读取的无符号表示 */
    if (value <= (uint16_t)INT16_MAX)
    {
        return (int16_t)value;
    }
    return (int16_t)(-1 - (int32_t)(UINT16_MAX - value));
}
/* Encode a 16-bit value in little-endian order / 按小端序编码一个 16 位数值 */
static void put_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
}
/* Encode a 32-bit value in little-endian order / 按小端序编码一个 32 位数值 */
static void put_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}
/* Encode an IEEE-754 single-precision value as little-endian bits / 将 IEEE-754 单精度值按小端位模式编码 */
static void put_float(uint8_t *data, float value)
{
    uint32_t bits; /* IEEE-754 bit pattern of the input float / 输入浮点数的 IEEE-754 位模式 */
    memcpy(&bits, &value, sizeof(bits));
    put_u32(data, bits);
}
/* Reject NaN and infinity using the IEEE-754 exponent field / 根据 IEEE-754 指数字段拒绝 NaN 和无穷值 */
static bool finite_float(float value)
{
    uint32_t bits; /* IEEE-754 bit pattern used to inspect the exponent / 用于检查指数位的 IEEE-754 位模式 */
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7F800000UL) != 0x7F800000UL;
}
/* Check that a node ID is within the supported unicast range / 检查节点 ID 是否位于支持的单播范围 */
static bool valid_node(uint8_t node)
{
    return (node > 0U) && (node <= CANFD_MASTER_NODE_MAX);
}
/* Validate a parameter type and its required encoded length / 校验参数类型及其要求的编码长度 */
static bool valid_parameter(uint8_t type, uint8_t length)
{
    static const uint8_t lengths[9] = {0U, 1U, 2U, 2U, 4U, 4U, 4U, 8U, 8U}; /* Encoded byte count per parameter type / 各参数类型对应的编码字节数 */
    return (type >= CANFD_PARAMETER_U8) && (type <= CANFD_PARAMETER_I64) &&
           (length == lengths[type]);
}

/* Reject invalid ID, command, and length combinations at the raw-frame API.
 * 在原始帧入口拒绝错误 ID、命令及长度组合，避免发送反馈帧或未知命令。
 */
static bool valid_command(const bsp_canfd_frame_t *frame, uint32_t base, uint8_t node)
{
    uint8_t command = frame->data[0]; /* Command being validated / 当前校验的命令号 */
    bool broadcast = (frame->data[1] & FLAG_BROADCAST) != 0U; /* Whether the frame targets all nodes / 帧是否面向全部节点 */
    if ((broadcast != (node == 0U)) || (frame->data[1] > 15U))
    {
        return false;
    }
    if (base == 0x080U)
    {
        return (command == CANFD_CMD_EMERGENCY) && (frame->data_len == 8U) &&
               (frame->data[1] == (uint8_t)(FLAG_EMERGENCY | (broadcast ? FLAG_BROADCAST : 0U))) &&
               (frame->data[4] <= 2U);
    }
    if (base == 0x380U)
    {
        if (node == 0U)
        {
            return false;
        }
        if (command == CANFD_CMD_PARAMETER_WRITE)
        {
            if (frame->data_len == MOTOR_REGISTER_DATA_BYTES)
            {
                return (frame->data[1] == FLAG_ACK) && (frame->data[6] == MOTOR_REGISTER_FLOAT32) &&
                       (frame->data[7] == 0U);
            }
            return (frame->data_len == 16U) && valid_parameter(frame->data[6], frame->data[7]);
        }
        return (frame->data_len == 8U) &&
               ((command == CANFD_CMD_PARAMETER_READ) || (command == CANFD_CMD_PARAMETER_SAVE) ||
                (command == CANFD_CMD_PARAMETER_DEFAULT));
    }
    switch (command)
    {
    case CANFD_CMD_ACTION:
        if (frame->data[4] == CANFD_ACTION_ZERO_JOINT)
        {
            return (frame->data_len == 8U) && (node != 0U) && (frame->data[1] == FLAG_ACK) &&
                   (frame->data[5] == 0U) && (frame->data[6] == 0U) && (frame->data[7] == 0U);
        }
        return (frame->data_len == 8U) && (frame->data[4] <= 2U) && (frame->data[5] <= 4U);
    case CANFD_CMD_VELOCITY:
    case CANFD_CMD_POSITION:
        return frame->data_len == 20U;
    case CANFD_CMD_TORQUE:
        return frame->data_len == 16U;
    case CANFD_CMD_MIT:
        return frame->data_len == 24U;
    default:
        return false;
    }
}
/* Report whether an OTA operation currently owns the protocol channel / 判断 OTA 操作当前是否占用协议通道 */
static bool ota_busy(const master_ota_t *ota)
{
    return (ota->status.state == CANFD_OTA_SOURCE_CHECK) ||
           (ota->status.state == CANFD_OTA_RUNNING) || (ota->status.state == CANFD_OTA_WAIT_BOOT);
}

bool CANFD_MasterOTABusy(void)
{
    return ota_busy(&s_ota) || ota_busy(&s_motor_ota[0]) || ota_busy(&s_motor_ota[1]);
}

static master_ota_t *active_ota_for_node(uint8_t node)
{
    if (ota_busy(&s_ota) && (s_ota.status.node == node))
    {
        return &s_ota;
    }
    for (uint8_t slot = 0U; slot < MOTOR_OTA_SLOT_COUNT; ++slot)
    {
        if (ota_busy(&s_motor_ota[slot]) && (s_motor_ota[slot].status.node == node))
        {
            return &s_motor_ota[slot];
        }
    }
    return NULL;
}

/* Check CAN FD frame format, identifier, DLC, and payload-length consistency / 检查 CAN FD 帧格式、标识符、DLC 与数据长度是否一致 */
static bool valid_frame(const bsp_canfd_frame_t *frame)
{
    static const uint8_t lengths[16] = {0U, 1U,  2U,  3U,  4U,  5U,  6U,  7U, /* Payload length represented by each DLC / 各 DLC 对应的数据长度 */
                                        8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};
    return (frame != NULL) && !frame->is_extended_id && !frame->is_remote_frame &&
           frame->fd_format && frame->brs_enable && (frame->id <= 0x7FFU) && (frame->dlc <= 15U) &&
           (frame->data_len == lengths[frame->dlc]);
}
/* Initialize a standard CAN FD command frame with the specified ID and length / 按指定 ID 和长度初始化标准 CAN FD 命令帧 */
static bool build_frame(uint8_t node, uint32_t base, uint8_t command, uint8_t length,
                        bsp_canfd_frame_t *frame)
{
    if ((frame == NULL) || (node > CANFD_MASTER_NODE_MAX))
    {
        return false;
    }
    memset(frame, 0, sizeof(*frame));
    frame->id = base + node;
    frame->fd_format = true;
    frame->brs_enable = true;
    frame->data_len = length;
    frame->data[0] = command;
    frame->data[1] = FLAG_ACK;
    switch (length)
    {
    case MOTOR_REGISTER_DATA_BYTES:
        frame->dlc = 9U;
        break;
    case 16U:
        frame->dlc = 10U;
        break;
    case 20U:
        frame->dlc = 11U;
        break;
    case 24U:
        frame->dlc = 12U;
        break;
    case 32U:
        frame->dlc = 13U;
        break;
    case 64U:
        frame->dlc = 15U;
        break;
    default:
        frame->dlc = length;
        break;
    }
    if (node == 0U)
    {
        frame->data[1] = FLAG_BROADCAST;
    }
    return true;
}

/* Build an action command, encoding all integer fields explicitly in little-endian order.
 * 构造动作命令，所有整数字段均显式按小端序编码，不直接发送 C 结构体。
 */
bool CANFD_MasterBuildAction(uint8_t node, uint8_t action, uint8_t mode, bsp_canfd_frame_t *frame)
{
    if ((action > CANFD_ACTION_ZERO_JOINT) || (mode > 3U) || ((action == 1U) && (mode == 0U)) ||
        ((action == CANFD_ACTION_ZERO_JOINT) && (mode != 0U)) ||
        !build_frame(node, 0x100U, CANFD_CMD_ACTION, 8U, frame))
    {
        return false;
    }
    frame->data[4] = action;
    frame->data[5] = mode;
    return true;
}
/* Build a cyclic velocity-control command / 构造周期速度控制命令 */
bool CANFD_MasterBuildVelocity(uint8_t node, int32_t mrpm, uint32_t acceleration_ms,
                               uint32_t deceleration_ms, uint16_t timeout_ms,
                               bsp_canfd_frame_t *frame)
{
    if ((timeout_ms == 0U) || !build_frame(node, 0x100U, CANFD_CMD_VELOCITY, 20U, frame))
    {
        return false;
    }
    frame->data[1] = (uint8_t)((frame->data[1] | FLAG_CYCLIC) & (uint8_t)(UINT8_MAX ^ FLAG_ACK));
    put_u32(&frame->data[4], (uint32_t)mrpm);
    put_u32(&frame->data[8], acceleration_ms);
    put_u32(&frame->data[12], deceleration_ms);
    put_u16(&frame->data[16], timeout_ms);
    return true;
}
/* Build a cyclic position-control command / 构造周期位置控制命令 */
bool CANFD_MasterBuildPosition(uint8_t node, int32_t mdeg, uint32_t maximum_mrpm, uint32_t ramp_ms,
                               uint16_t timeout_ms, bsp_canfd_frame_t *frame)
{
    if ((timeout_ms == 0U) || !build_frame(node, 0x100U, CANFD_CMD_POSITION, 20U, frame))
    {
        return false;
    }
    frame->data[1] = (uint8_t)((frame->data[1] | FLAG_CYCLIC) & (uint8_t)(UINT8_MAX ^ FLAG_ACK));
    put_u32(&frame->data[4], (uint32_t)mdeg);
    put_u32(&frame->data[8], maximum_mrpm);
    put_u32(&frame->data[12], ramp_ms);
    put_u16(&frame->data[16], timeout_ms);
    return true;
}
/* Build a cyclic torque-control command with its torque limit and watchdog / 构造包含转矩限制和超时参数的周期转矩控制命令 */
bool CANFD_MasterBuildTorque(uint8_t node, int32_t torque_mnm, int32_t limit_mnm,
                             uint16_t timeout_ms, bsp_canfd_frame_t *frame)
{
    if ((timeout_ms == 0U) || (limit_mnm < 0) || ((int64_t)torque_mnm > limit_mnm) ||
        ((int64_t)torque_mnm < -(int64_t)limit_mnm) ||
        !build_frame(node, 0x100U, CANFD_CMD_TORQUE, 16U, frame))
    {
        return false;
    }
    frame->data[1] = (uint8_t)((frame->data[1] | FLAG_CYCLIC) & (uint8_t)(UINT8_MAX ^ FLAG_ACK));
    put_u32(&frame->data[4], (uint32_t)torque_mnm);
    put_u32(&frame->data[8], (uint32_t)limit_mnm);
    put_u16(&frame->data[12], timeout_ms);
    return true;
}
/* Build an MIT-control command after checking all floating-point values / 校验所有浮点数值后构造 MIT 控制命令 */
bool CANFD_MasterBuildMIT(uint8_t node, float torque, float position, float velocity, float kp,
                          float kd, bsp_canfd_frame_t *frame)
{
    if (!finite_float(torque) || !finite_float(position) || !finite_float(velocity) ||
        !finite_float(kp) || !finite_float(kd) || (kp < 0.0F) || (kd < 0.0F) ||
        !build_frame(node, 0x100U, CANFD_CMD_MIT, 24U, frame))
    {
        return false;
    }
    frame->data[1] = (uint8_t)((frame->data[1] | FLAG_CYCLIC) & (uint8_t)(UINT8_MAX ^ FLAG_ACK));
    put_float(&frame->data[4], torque);
    put_float(&frame->data[8], position);
    put_float(&frame->data[12], velocity);
    put_float(&frame->data[16], kp);
    put_float(&frame->data[20], kd);
    return true;
}
/* Build an emergency-stop command for a single node or broadcast / 构造单节点或广播紧急停止命令 */
bool CANFD_MasterBuildEmergency(uint8_t node, uint8_t stop_type, uint8_t reason,
                                bsp_canfd_frame_t *frame)
{
    if ((stop_type > 2U) || !build_frame(node, 0x080U, CANFD_CMD_EMERGENCY, 8U, frame))
    {
        return false;
    }
    frame->data[1] = FLAG_EMERGENCY;
    if (node == 0U)
    {
        frame->data[1] |= FLAG_BROADCAST;
    }
    frame->data[4] = stop_type;
    frame->data[5] = reason;
    return true;
}
/* Build a parameter-read command for a node and parameter index / 为节点及参数索引构造参数读取命令 */
bool CANFD_MasterBuildParameterRead(uint8_t node, uint16_t id, uint16_t index,
                                    bsp_canfd_frame_t *frame)
{
    if (!valid_node(node) || !build_frame(node, 0x380U, CANFD_CMD_PARAMETER_READ, 8U, frame))
    {
        return false;
    }
    put_u16(&frame->data[4], id);
    put_u16(&frame->data[6], index);
    return true;
}
bool CANFD_MasterBuildMotorFloatRead(uint8_t node, uint16_t address, bsp_canfd_frame_t *frame)
{
    /* The new register service uses byte 6 as the wire type and byte 7 as option 0. */
    return CANFD_MasterBuildParameterRead(node, address, MOTOR_REGISTER_FLOAT32, frame);
}

bool CANFD_MasterBuildMotorFloatWrite(uint8_t node, uint16_t address, float value, bsp_canfd_frame_t *frame)
{
    if (!valid_node(node) || !finite_float(value) ||
        !build_frame(node, 0x380U, CANFD_CMD_PARAMETER_WRITE, MOTOR_REGISTER_DATA_BYTES, frame))
    {
        return false;
    }
    put_u16(&frame->data[4], address);
    frame->data[6] = MOTOR_REGISTER_FLOAT32;
    put_float(&frame->data[8], value);
    return true;
}

/* Build a parameter-write command with a type-checked value / 构造类型和长度经校验的参数写入命令 */
bool CANFD_MasterBuildParameterWrite(uint8_t node, uint16_t id, uint8_t type, const uint8_t *value,
                                     uint8_t length, bsp_canfd_frame_t *frame)
{
    if (!valid_node(node) || (value == NULL) || !valid_parameter(type, length) ||
        !build_frame(node, 0x380U, CANFD_CMD_PARAMETER_WRITE, 16U, frame))
    {
        return false;
    }
    put_u16(&frame->data[4], id);
    frame->data[6] = type;
    frame->data[7] = length;
    memcpy(&frame->data[8], value, length);
    return true;
}
bool CANFD_MasterBuildParameterSave(uint8_t node, bool defaults, bsp_canfd_frame_t *frame)
{
    uint8_t command = defaults ? CANFD_CMD_PARAMETER_DEFAULT : CANFD_CMD_PARAMETER_SAVE; /* Selected parameter operation / 选定的参数操作命令 */
    if (!valid_node(node) || !build_frame(node, 0x380U, command, 8U, frame))
    {
        return false;
    }
    put_u32(&frame->data[4], 0xA55A5AA5UL);
    return true;
}

/* Update a running CRC-32 state over a byte range / 使用一段字节数据更新 CRC-32 中间状态 */
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t length)
{
    uint32_t index; /* Current byte offset / 当前字节偏移 */
    uint8_t bit; /* Current bit iteration within a byte / 当前字节内的位迭代计数 */
    for (index = 0U; index < length; index++)
    {
        crc ^= data[index];
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 1U) != 0U) ? (crc >> 1U) ^ 0xEDB88320UL : crc >> 1U;
        }
    }
    return crc;
}
/* Compute the finalized protocol CRC-32 value / 计算最终协议 CRC-32 校验值 */
uint32_t CANFD_ProtocolCRC32(const uint8_t *data, uint32_t length)
{
    if ((data == NULL) && (length != 0U))
    {
        return 0U;
    }
    return crc32_update(CRC_INITIAL, data, length) ^ CRC_INITIAL;
}
/* Compute the protocol CRC-16/CCITT checksum / 计算协议 CRC-16/CCITT 校验值 */
uint16_t CANFD_ProtocolCRC16(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFU; /* Running CRC-16 accumulator / CRC-16 累加状态 */
    uint32_t index; /* Current byte offset / 当前字节偏移 */
    uint8_t bit; /* Current bit iteration within a byte / 当前字节内的位迭代计数 */
    if ((data == NULL) && (length != 0U))
    {
        return 0U;
    }
    for (index = 0U; index < length; index++)
    {
        crc ^= (uint16_t)((uint16_t)data[index] << 8U);
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 0x8000U) != 0U) ? (uint16_t)(((uint32_t)crc << 1U) ^ 0x1021U)
                                          : (uint16_t)((uint32_t)crc << 1U);
        }
    }
    return crc;
}
/* Reset all node and OTA state and register the transmit callback / 重置节点与 OTA 状态并注册发送回调 */
bool CANFD_MasterInit(canfd_master_send_t send, void *user)
{
    if ((send == NULL) || (sizeof(float) != 4U) || (FLT_RADIX != 2) || (FLT_MANT_DIG != 24))
    {
        return false;
    }
    memset(s_nodes, 0, sizeof(s_nodes));
    memset(&s_ota, 0, sizeof(s_ota));
    memset(s_motor_ota, 0, sizeof(s_motor_ota));
    s_send = send;
    s_send_user = user;
    return true;
}
/* Disable cyclic transmission for one node or all nodes / 停止指定节点或全部节点的周期发送 */
void CANFD_MasterStopCycle(uint8_t node)
{
    uint8_t index; /* Node ID traversed when stopping all cyclic sends / 停止所有周期发送时遍历的节点号 */
    if (node == 0U)
    {
        for (index = 1U; index <= CANFD_MASTER_NODE_MAX; index++)
        {
            s_nodes[index].status.cyclic_enabled = false;
        }
    }
    else if (valid_node(node))
    {
        s_nodes[node].status.cyclic_enabled = false;
    }
}

bool CANFD_MasterRequestFeedback(uint8_t node)
{
    bsp_canfd_frame_t query;

    if (!valid_node(node) || (s_send == NULL) || CANFD_MasterOTABusy() ||
        s_nodes[node].feedback_query_unsupported ||
        (s_nodes[node].status.transaction == CANFD_MASTER_WAITING) ||
        s_nodes[node].status.cyclic_enabled ||
        !build_frame(node, FCT_REQUEST_BASE, FCT_COMMAND, FCT_REQUEST_BYTES, &query))
    {
        return false;
    }
    /* FCT diagnostic reads are independent of recording sessions. They open
     * ordinary feedback without changing PWM, targets or the motion watchdog. */
    query.data[1] = FCT_READ_DIAGNOSTICS;
    put_u16(&query.data[2], FCT_SINGLE_QUERY_SESSION);
    put_u16(&query.data[4], FCT_PROFILE_PAGE);
    if (!s_send(&query, s_send_user))
    {
        return false;
    }
    s_nodes[node].feedback_query_pending = true;
    return true;
}

bool CANFD_MasterRequestFirmwareVersion(uint8_t node, uint32_t now_ms)
{
    bsp_canfd_frame_t request;
    if (!valid_node(node) || (s_send == NULL) || CANFD_MasterOTABusy())
    {
        return false;
    }
    master_node_t *const target = &s_nodes[node];
    if (!target->status.slow_valid || (target->status.firmware_full_version != 0U) ||
        ((uint32_t)(now_ms - target->status.slow_received_ms) >= MOTOR_VERSION_SLOW_MAX_AGE_MS) ||
        (target->status.transaction == CANFD_MASTER_WAITING) || target->status.cyclic_enabled ||
        (target->version_query_sent && ((uint32_t)(now_ms - target->version_query_ms) < MOTOR_VERSION_RETRY_MS)) ||
        !CANFD_MasterBuildParameterRead(node, MOTOR_FIRMWARE_REGISTER, MOTOR_REGISTER_UINT32, &request))
    {
        return false;
    }
    /* Use the shared sequence allocator without occupying the control transaction. */
    put_u16(&request.data[2], target->next_sequence);
    if (!s_send(&request, s_send_user))
    {
        return false;
    }
    target->version_query_sequence = target->next_sequence;
    target->next_sequence++;
    target->version_query_ms = now_ms;
    target->version_query_sent = true;
    return true;
}

bool CANFD_MasterFeedbackQueryUnsupported(uint8_t node)
{
    return valid_node(node) && s_nodes[node].feedback_query_unsupported;
}

bool CANFD_MasterCancelTransaction(uint8_t node, uint16_t sequence)
{
    if (!valid_node(node) || (s_nodes[node].status.transaction != CANFD_MASTER_WAITING) ||
        (s_nodes[node].status.last_command_sequence != sequence))
    {
        return false;
    }
    s_nodes[node].status.transaction = CANFD_MASTER_CANCELLED;
    return true;
}

/* Validate and route one command as immediate, acknowledged, or cyclic traffic / 校验并将命令安排为立即发送、等待应答或周期发送 */
bool CANFD_MasterSubmit(const bsp_canfd_frame_t *frame, bool cyclic, uint16_t period_ms,
                        uint32_t now_ms)
{
    master_node_t *node; /* Per-node protocol state selected by the frame / 由帧选中的节点协议状态 */
    uint8_t id; /* Node ID derived from the arbitration identifier / 从仲裁 ID 提取的节点号 */
    uint32_t base; /* Command-family base arbitration identifier / 命令类别的基础仲裁 ID */
    uint16_t timeout; /* Watchdog timeout encoded in a cyclic command / 周期命令中编码的看门狗超时值 */
    bsp_canfd_frame_t outgoing; /* Sequenced copy sent or retained for acknowledgment retry / 加入序号后发送或留待应答重试的帧副本 */
    if (!valid_frame(frame) || (frame->data_len < 8U) || (s_send == NULL))
    {
        return false;
    }
    if ((frame->id >= 0x080U) && (frame->id <= 0x0BFU))
    {
        base = 0x080U;
    }
    else if ((frame->id >= 0x100U) && (frame->id <= 0x13FU))
    {
        base = 0x100U;
    }
    else if ((frame->id >= 0x380U) && (frame->id <= 0x3BFU))
    {
        base = 0x380U;
    }
    else
    {
        return false;
    }
    id = (uint8_t)(frame->id - base);
    if (!valid_command(frame, base, id))
    {
        return false;
    }
    if ((base == 0x080U) && (frame->data[0] == CANFD_CMD_EMERGENCY))
    {
        uint8_t index; /* Node ID traversed to cancel outstanding transactions / 用于遍历并取消待确认事务的节点号 */
        CANFD_MasterStopCycle(id);
        /* 急停后取消待确认事务，禁止重发此前的使能或运动命令。 */
        for (index = 1U; index <= CANFD_MASTER_NODE_MAX; index++)
        {
            if (((id == 0U) || (id == index)) &&
                (s_nodes[index].status.transaction == CANFD_MASTER_WAITING))
            {
                s_nodes[index].status.transaction = CANFD_MASTER_NACKED;
                s_nodes[index].status.result = 4U;
            }
        }
        outgoing = *frame;
        put_u16(&outgoing.data[2], 0U);
        return s_send(&outgoing, s_send_user);
    }
    if (id == 0U)
    {
        if (cyclic || ((frame->data[1] & FLAG_ACK) != 0U))
        {
            return false;
        }
        return s_send(frame, s_send_user);
    }
    node = &s_nodes[id];
    if ((node->status.transaction == CANFD_MASTER_WAITING) ||
        (active_ota_for_node(id) != NULL))
    {
        return false;
    }
    if (cyclic)
    {
        if ((base != 0x100U) || (period_ms == 0U) || ((frame->data[1] & FLAG_ACK) != 0U))
        {
            return false;
        }
        if ((frame->data[0] == CANFD_CMD_TORQUE) && (frame->data_len == 16U))
        {
            timeout = get_u16(&frame->data[12]);
        }
        else if (((frame->data[0] == CANFD_CMD_VELOCITY) ||
                  (frame->data[0] == CANFD_CMD_POSITION)) &&
                 (frame->data_len == 20U))
        {
            timeout = get_u16(&frame->data[16]);
        }
        else if ((frame->data[0] == CANFD_CMD_MIT) && (frame->data_len == 24U))
        {
            timeout = 20U;
        }
        else
        {
            return false;
        }
        if (period_ms >= timeout)
        {
            return false;
        }
        node->cycle = *frame;
        node->cycle.data[1] |= FLAG_CYCLIC;
        node->cycle_period_ms = period_ms;
        node->cycle_ms = now_ms - period_ms;
        node->status.cyclic_enabled = true;
        return true;
    }
    if (node->status.cyclic_enabled)
    {
        if ((frame->data[0] != CANFD_CMD_ACTION) || (frame->data[4] != 0U))
        {
            return false;
        }
        node->status.cyclic_enabled = false;
    }
    outgoing = *frame;
    put_u16(&outgoing.data[2], node->next_sequence);
    if ((frame->data[1] & FLAG_ACK) == 0U)
    {
        if (!s_send(&outgoing, s_send_user))
        {
            return false;
        }
        node->next_sequence++;
        return true;
    }
    node->next_sequence++;
    node->pending = outgoing;
    node->status.transaction = CANFD_MASTER_WAITING;
    node->status.result = 0U;
    node->status.last_ack_state = 0U;
    node->status.last_command = frame->data[0];
    node->status.last_command_sequence = get_u16(&outgoing.data[2]);
    node->sent_ms = now_ms;
    node->attempts = 0U;
    return true;
}

/* Match a generic ACK/NACK to the outstanding node transaction / 将通用 ACK/NACK 与节点待处理事务匹配 */
static void receive_ack(master_node_t *node, const bsp_canfd_frame_t *frame)
{
    if ((frame->data_len != 8U) ||
        ((frame->data[0] != CANFD_CMD_ACK) && (frame->data[0] != CANFD_CMD_NACK)) ||
        (frame->data[4] > 9U) || (frame->data[5] > 14U) ||
        ((frame->data[0] == CANFD_CMD_ACK) && (frame->data[5] != 0U)))
    {
        node->status.rejected_frames++;
        return;
    }
    if ((node->status.transaction != CANFD_MASTER_WAITING) ||
        (frame->data[1] != node->pending.data[0]) ||
        (get_u16(&frame->data[2]) != get_u16(&node->pending.data[2])))
    {
        return;
    }
    /* 读参数必须等完整参数响应，不能被通用 ACK 提前结束。 */
    if ((frame->data[0] == CANFD_CMD_ACK) &&
        ((node->pending.data[0] == CANFD_CMD_PARAMETER_READ) ||
         ((node->pending.data[0] == CANFD_CMD_PARAMETER_WRITE) &&
          (node->pending.data_len == MOTOR_REGISTER_DATA_BYTES))))
    {
        return;
    }
    node->status.transaction =
        (frame->data[0] == CANFD_CMD_ACK) ? CANFD_MASTER_ACKED : CANFD_MASTER_NACKED;
    node->status.last_ack_state = frame->data[4];
    node->status.last_ack_fast_sequence = node->status.fast_sequence;
    node->status.result = frame->data[5];
    node->status.detail = get_u16(&frame->data[6]);
}
/* Validate status sequence freshness and count any lost reports / 校验状态序号是否新鲜，并统计丢失的状态帧 */
static bool fresh_status(bool valid, uint16_t previous, uint16_t current,
                         canfd_master_node_status_t *status)
{
    uint16_t delta = (uint16_t)(current - previous); /* Wrapped sequence distance / 按 16 位回绕计算的序号差 */
    if (!valid)
    {
        return true;
    }
    if ((delta == 0U) || (delta >= 0x8000U))
    {
        return false;
    }
    status->lost_status_frames += (uint32_t)delta - 1U;
    return true;
}
static void clear_load_torque(canfd_master_node_status_t *status)
{
    status->load_torque_valid = false;
    status->load_torque_cnm = 0;
}

/* Validate and decode the fast motor-status payload / 校验并解析电机快速状态数据 */
static void receive_fast(master_node_t *node, const bsp_canfd_frame_t *frame, uint32_t now)
{
    canfd_master_node_status_t *status = &node->status; /* Status record updated from this frame / 由当前帧更新的状态记录 */
    uint16_t sequence = get_u16(&frame->data[2]); /* Sequence number used to reject stale status / 用于拒绝过期状态的序号 */
    const bool joint = frame->data[0] == CANFD_CMD_FAST_JOINT_STATUS;
    if ((frame->data_len != 24U) || (!joint && (frame->data[0] != CANFD_CMD_FAST_STATUS)) ||
        (frame->data[1] > 9U))
    {
        status->rejected_frames++;
        return;
    }
    if (!fresh_status(status->fast_valid, status->fast_sequence, sequence, status))
    {
        return;
    }
    status->motor_state = frame->data[1];
    status->fast_motor_state = frame->data[1];
    status->fast_sequence = sequence;
    status->velocity_mrpm = get_i32(&frame->data[4]);
    status->position_mdeg = get_i32(&frame->data[8]);
    status->joint_position_valid = joint && (status->position_mdeg != INT32_MIN);
    status->current_ca = get_i16(&frame->data[12]);
    status->voltage_cv = get_u16(&frame->data[14]);
    status->temperature_dc = get_i16(&frame->data[16]);
    status->faults = get_u32(&frame->data[18]);
    status->status_bits = get_u16(&frame->data[22]);
    clear_load_torque(status);
    if ((status->status_bits & FAST_LOAD_VALID_BIT) != 0U)
    {
        const uint16_t raw = (uint16_t)(status->status_bits & FAST_LOAD_VALUE_MASK);
        int32_t load_cnm = (int32_t)raw;
        if ((raw & FAST_LOAD_SIGN_BIT) != 0U)
        {
            load_cnm -= (int32_t)FAST_LOAD_VALID_BIT;
        }
        status->load_torque_cnm = (int16_t)load_cnm;
        status->load_torque_valid = true;
    }
    status->fast_valid = true;
    status->fast_received_ms = now;
    if (status->motor_state == 8U)
    {
        status->cyclic_enabled = false;
    }
}
/* Validate and decode the slow motor-status payload and OTA boot confirmation / 校验并解析电机慢速状态及 OTA 启动确认 */
static void receive_slow(master_node_t *node, const bsp_canfd_frame_t *frame, uint32_t now)
{
    canfd_master_node_status_t *status = &node->status; /* Status record updated from this frame / 由当前帧更新的状态记录 */
    uint16_t sequence = get_u16(&frame->data[2]); /* Sequence number used to reject stale status / 用于拒绝过期状态的序号 */
    uint8_t id = (uint8_t)(frame->id - 0x280U); /* Node ID encoded in the slow-status arbitration ID / 慢速状态仲裁 ID 中编码的节点号 */
    if ((frame->data_len != 32U) || (frame->data[0] != CANFD_CMD_SLOW_STATUS) ||
        (frame->data[1] > 9U) || (frame->data[12] != id))
    {
        status->rejected_frames++;
        return;
    }
    if (status->slow_valid && (get_u32(&frame->data[4]) < status->uptime_ms))
    {
        status->fast_valid = false;
        status->joint_position_valid = false;
        status->slow_valid = false;
        ++status->boot_generation;
        clear_load_torque(status);
    }
    if (!fresh_status(status->slow_valid, status->slow_sequence, sequence, status))
    {
        return;
    }
    status->motor_state = frame->data[1];
    status->slow_sequence = sequence;
    if (!status->slow_valid || (status->firmware_version != get_u32(&frame->data[8])) ||
        ((uint32_t)(now - status->slow_received_ms) >= MOTOR_VERSION_SLOW_MAX_AGE_MS))
    {
        status->firmware_full_version = 0U;
        node->version_query_sent = false;
    }
    status->uptime_ms = get_u32(&frame->data[4]);
    status->firmware_version = get_u32(&frame->data[8]);
    status->reset_reason = frame->data[13];
    status->parameter_version = get_u16(&frame->data[14]);
    status->runtime_s = get_u32(&frame->data[16]);
    status->peak_current_ca = get_u32(&frame->data[20]);
    status->peak_temperature_dc = get_i32(&frame->data[24]);
    status->fault_count = get_u32(&frame->data[28]);
    status->slow_valid = true;
    status->slow_received_ms = now;
    if (status->motor_state == 8U)
    {
        status->cyclic_enabled = false;
    }
    master_ota_t *const ota = active_ota_for_node(id);
    if ((ota != NULL) && (ota->status.state == CANFD_OTA_WAIT_BOOT) &&
        (status->firmware_version == ota->image.version) && (status->motor_state >= 2U) &&
        (status->motor_state != 9U))
    {
        ota->status.state = CANFD_OTA_COMPLETE;
    }
}
/* Validate and decode a motor fault report / 校验并解析电机故障报告 */
static void receive_fault(master_node_t *node, const bsp_canfd_frame_t *frame)
{
    canfd_master_node_status_t *status = &node->status; /* Node status record receiving the fault details / 用于保存故障详情的节点状态记录 */
    if ((frame->data_len != 16U) || (frame->data[0] != CANFD_CMD_FAULT) || (frame->data[1] == 0U) ||
        (frame->data[1] > 3U))
    {
        status->rejected_frames++;
        return;
    }
    status->fault_severity = frame->data[1];
    status->fault_code = get_u16(&frame->data[2]);
    status->faults = get_u32(&frame->data[4]);
    status->fault_time_ms = get_u32(&frame->data[8]);
    status->fault_velocity_drpm = get_i16(&frame->data[12]);
    status->fault_event_count = get_u16(&frame->data[14]);
    if (frame->data[1] >= 2U)
    {
        status->cyclic_enabled = false;
        clear_load_torque(status);
    }
}
/* Match and decode a parameter-read response / 匹配并解析参数读取响应 */
static bool receive_version_reply(master_node_t *node, const bsp_canfd_frame_t *frame, uint32_t now_ms)
{
    if (!node->version_query_sent || (frame->data_len != MOTOR_REGISTER_DATA_BYTES) ||
        (get_u16(&frame->data[2]) != node->version_query_sequence) ||
        (get_u16(&frame->data[4]) != MOTOR_FIRMWARE_REGISTER) ||
        (frame->data[6] != MOTOR_REGISTER_UINT32) || (frame->data[7] != 0U))
    {
        return false;
    }
    if ((frame->data[1] == 0U) && (node->status.firmware_full_version == 0U) &&
        ((uint32_t)(now_ms - node->version_query_ms) < MOTOR_VERSION_RETRY_MS))
    {
        const uint32_t version = get_u32(&frame->data[8]);
        if ((version >> 8U) == node->status.firmware_version)
        {
            node->status.firmware_full_version = version;
        }
    }
    return true;
}

static void receive_motor_float(master_node_t *node, const bsp_canfd_frame_t *frame, uint8_t command)
{
    canfd_master_node_status_t *status = &node->status;

    if ((frame->data_len != MOTOR_REGISTER_DATA_BYTES) || (frame->data[6] != MOTOR_REGISTER_FLOAT32) ||
        (frame->data[7] != 0U))
    {
        ++status->rejected_frames;
        return;
    }
    if ((status->transaction != CANFD_MASTER_WAITING) ||
        (node->pending.data[0] != command) ||
        (node->pending.data[6] != MOTOR_REGISTER_FLOAT32) || (node->pending.data[7] != 0U) ||
        ((command == CANFD_CMD_PARAMETER_WRITE) && (node->pending.data_len != MOTOR_REGISTER_DATA_BYTES)) ||
        (get_u16(&frame->data[2]) != get_u16(&node->pending.data[2])) ||
        (get_u16(&frame->data[4]) != get_u16(&node->pending.data[4])))
    {
        return;
    }
    status->parameter_id = get_u16(&frame->data[4]);
    status->parameter_type = CANFD_PARAMETER_FLOAT32;
    status->parameter_length = sizeof(float);
    (void)memset(status->parameter_value, 0, sizeof(status->parameter_value));
    (void)memcpy(status->parameter_value, &frame->data[8], sizeof(float));
    status->result = frame->data[1];
    status->parameter_valid = status->result == 0U;
    status->transaction = status->parameter_valid ? CANFD_MASTER_ACKED : CANFD_MASTER_NACKED;
}

static void receive_parameter(master_node_t *node, const bsp_canfd_frame_t *frame)
{
    canfd_master_node_status_t *status = &node->status; /* Node status record receiving the parameter value / 用于保存参数值的节点状态记录 */
    if ((frame->data_len != 16U) || (frame->data[0] != CANFD_CMD_PARAMETER_READ) ||
        (frame->data[1] > 14U) || (frame->data[7] > 8U) ||
        ((frame->data[1] == 0U) && !valid_parameter(frame->data[6], frame->data[7])))
    {
        status->rejected_frames++;
        return;
    }
    if ((status->transaction != CANFD_MASTER_WAITING) ||
        (node->pending.data[0] != CANFD_CMD_PARAMETER_READ) ||
        (get_u16(&frame->data[2]) != get_u16(&node->pending.data[2])) ||
        (get_u16(&frame->data[4]) != get_u16(&node->pending.data[4])))
    {
        return;
    }
    status->parameter_id = get_u16(&frame->data[4]);
    status->parameter_type = frame->data[6];
    status->parameter_length = frame->data[7];
    memset(status->parameter_value, 0, sizeof(status->parameter_value));
    memcpy(status->parameter_value, &frame->data[8], frame->data[7]);
    status->parameter_valid = (frame->data[1] == 0U);
    status->result = frame->data[1];
    status->transaction = (frame->data[1] == 0U) ? CANFD_MASTER_ACKED : CANFD_MASTER_NACKED;
}

/* Prepare one OTA command; retries reuse this cached frame to avoid rereading a changing image.
 * 准备一条 OTA 命令；重试复用缓存帧，避免重复读取可能变化的镜像源。
 */
static bool prepare_ota(master_ota_t *ota, uint8_t command, uint32_t now)
{
    bsp_canfd_frame_t *frame = &ota->pending; /* Cached outgoing OTA frame / 缓存的待发送 OTA 帧 */
    uint32_t remaining; /* Image bytes not yet acknowledged / 尚未确认的镜像字节数 */
    uint16_t length; /* Payload length for this data block / 当前数据块的有效载荷长度 */
    uint8_t frame_length = 8U; /* CAN FD payload length selected for the command / 当前命令所需的 CAN FD 数据长度 */
    if (command == CANFD_CMD_OTA_START)
    {
        frame_length = 32U;
    }
    if (command == CANFD_CMD_OTA_DATA)
    {
        frame_length = 64U;
    }
    if (command == CANFD_CMD_OTA_VERIFY)
    {
        frame_length = 16U;
    }
    if (!build_frame(ota->status.node, 0x400U, command, frame_length, frame))
    {
        return false;
    }
    put_u16(&frame->data[2], s_nodes[ota->status.node].next_sequence++);
    put_u32(&frame->data[4], ota->image.session);
    if (command == CANFD_CMD_OTA_START)
    {
        put_u32(&frame->data[8], ota->image.size);
        put_u32(&frame->data[12], ota->image.crc32);
        put_u16(&frame->data[16], OTA_BLOCK_SIZE);
        put_u16(&frame->data[18],
                (uint16_t)((ota->image.size + OTA_BLOCK_SIZE - 1U) / OTA_BLOCK_SIZE));
        frame->data[20] = (uint8_t)(ota->image.version >> 16U);
        frame->data[21] = (uint8_t)(ota->image.version >> 8U);
        frame->data[22] = (uint8_t)ota->image.version;
    }
    if (command == CANFD_CMD_OTA_DATA)
    {
        remaining = ota->image.size - ota->status.acknowledged_bytes;
        length = (remaining > OTA_BLOCK_SIZE) ? OTA_BLOCK_SIZE : (uint16_t)remaining;
        frame->data[1] = 0U;
        put_u32(&frame->data[8], ota->status.next_block);
        put_u16(&frame->data[12], length);
        if (!ota->image.read(ota->status.acknowledged_bytes, &frame->data[14], length,
                              ota->image.user))
        {
            return false;
        }
        put_u16(&frame->data[62], CANFD_ProtocolCRC16(&frame->data[4], 58U));
    }
    if (command == CANFD_CMD_OTA_VERIFY)
    {
        put_u32(&frame->data[8], ota->image.size);
        put_u32(&frame->data[12], ota->image.crc32);
    }
    ota->status.command = command;
    ota->status.retries = 0U;
    ota->attempts = 0U;
    ota->sent_ms = now;
    ota->waiting = true;
    ota->tx_blocked = false;
    ota->status.state = CANFD_OTA_RUNNING;
    return true;
}
/* Mark the active OTA session as failed with its result code / 使用给定结果码将当前 OTA 会话标记为失败 */
static void fail_ota(master_ota_t *ota, uint8_t result)
{
    ota->status.result = result;
    ota->status.state = CANFD_OTA_FAILED;
    ota->waiting = false;
}
/* Match an OTA response and advance, finish, or fail the transfer / 匹配 OTA 响应并推进、完成或终止传输 */
static void receive_ota(master_ota_t *ota, const bsp_canfd_frame_t *frame, uint32_t now)
{
    uint8_t command; /* OTA command acknowledged by the response / 响应确认的 OTA 命令 */
    uint8_t next; /* Next OTA command to prepare after a successful response / 成功响应后准备的下一条 OTA 命令 */
    if ((ota == NULL) || (ota->status.state != CANFD_OTA_RUNNING) || !ota->waiting ||
        (ota->attempts == 0U) || (frame->data_len != 16U) ||
        ((frame->data[0] != CANFD_CMD_OTA_ACK) && (frame->data[0] != CANFD_CMD_OTA_NACK)) ||
        (frame->data[1] != ota->pending.data[0]) ||
        (get_u16(&frame->data[2]) != get_u16(&ota->pending.data[2])) ||
        (get_u32(&frame->data[4]) != ota->image.session))
    {
        return;
    }
    command = frame->data[1];
    if ((command == CANFD_CMD_OTA_DATA) && (get_u32(&frame->data[8]) != ota->status.next_block))
    {
        return;
    }
    if ((frame->data[0] == CANFD_CMD_OTA_NACK) || (frame->data[12] != 0U))
    {
        fail_ota(ota, frame->data[12]);
        return;
    }
    ota->waiting = false;
    switch (command)
    {
    case CANFD_CMD_OTA_START:
        next = CANFD_CMD_OTA_ERASE;
        break;
    case CANFD_CMD_OTA_ERASE:
        next = CANFD_CMD_OTA_DATA;
        break;
    case CANFD_CMD_OTA_DATA:
        ota->status.acknowledged_bytes += get_u16(&ota->pending.data[12]);
        ota->status.next_block++;
        next = (ota->status.acknowledged_bytes == ota->image.size) ? CANFD_CMD_OTA_VERIFY
                                                                     : CANFD_CMD_OTA_DATA;
        break;
    case CANFD_CMD_OTA_VERIFY:
        next = CANFD_CMD_OTA_ACTIVATE;
        break;
    case CANFD_CMD_OTA_ACTIVATE:
        ota->status.state = CANFD_OTA_WAIT_BOOT;
        ota->boot_ms = now;
        ota->boot_probe_ms = now;
        s_nodes[ota->status.node].status.fast_valid = false;
        s_nodes[ota->status.node].status.joint_position_valid = false;
        s_nodes[ota->status.node].status.slow_valid = false;
        s_nodes[ota->status.node].feedback_query_unsupported = false;
        s_nodes[ota->status.node].feedback_query_pending = false;
        clear_load_torque(&s_nodes[ota->status.node].status);
        return;
    case CANFD_CMD_OTA_ABORT:
        ota->status.state = CANFD_OTA_CANCELLED;
        return;
    case CANFD_CMD_OTA_QUERY:
        if (get_u32(&frame->data[8]) != ota->status.next_block)
        {
            fail_ota(ota, 2U);
            return;
        }
        next = ota->query_resume_command;
        break;
    default:
        fail_ota(ota, OTA_LOCAL_ERROR);
        return;
    }
    if (!prepare_ota(ota, next, now))
    {
        fail_ota(ota, OTA_LOCAL_ERROR);
    }
}
/* Route a received frame by arbitration-ID family to its protocol decoder / 按仲裁 ID 类别将接收帧路由到对应协议解析器 */
static void receive_feedback_query(master_node_t *node, const bsp_canfd_frame_t *frame)
{
    if (!node->feedback_query_pending || (get_u16(&frame->data[2]) != FCT_SINGLE_QUERY_SESSION))
    {
        return;
    }
    if ((frame->data_len == FCT_STATUS_BYTES) && (frame->data[0] == FCT_STATUS_REPLY) &&
        (frame->data[5] == FCT_READ_DIAGNOSTICS))
    {
        node->feedback_query_unsupported = frame->data[1] == FCT_RESULT_UNSUPPORTED;
        node->feedback_query_pending = false;
    }
    else if ((frame->data_len == FCT_DIAGNOSTICS_BYTES) && (frame->data[0] == FCT_DIAGNOSTICS_REPLY) &&
             (get_u16(&frame->data[4]) == FCT_PROFILE_PAGE))
    {
        node->feedback_query_pending = false;
    }
}

void CANFD_MasterReceive(const bsp_canfd_frame_t *frame, uint32_t now_ms)
{
    uint32_t base; /* Base identifier used to identify the response family / 用于确定响应类别的基础 ID */
    master_node_t *node; /* Node protocol state selected from the frame ID / 根据帧 ID 选出的节点协议状态 */
    if (!valid_frame(frame) || (frame->data_len < 4U))
    {
        return;
    }
    if ((frame->id >= 0x181U) && (frame->id <= 0x1BFU))
    {
        base = 0x180U;
    }
    else if ((frame->id >= 0x201U) && (frame->id <= 0x23FU))
    {
        base = 0x200U;
    }
    else if ((frame->id > FCT_REPLY_BASE) && (frame->id <= FCT_REPLY_BASE + CANFD_MASTER_NODE_MAX))
    {
        receive_feedback_query(&s_nodes[frame->id - FCT_REPLY_BASE], frame);
        return;
    }
    else if ((frame->id >= 0x281U) && (frame->id <= 0x2BFU))
    {
        base = 0x280U;
    }
    else if ((frame->id >= 0x301U) && (frame->id <= 0x33FU))
    {
        base = 0x300U;
    }
    else if ((frame->id >= 0x3C1U) && (frame->id <= 0x3FFU))
    {
        base = 0x3C0U;
    }
    else if ((frame->id > CANFD_OTA_REPLY_BASE) && (frame->id <= CANFD_OTA_REPLY_BASE + CANFD_MASTER_NODE_MAX))
    {
        receive_ota(active_ota_for_node((uint8_t)(frame->id - CANFD_OTA_REPLY_BASE)), frame, now_ms);
        return;
    }
    else
    {
        return;
    }
    node = &s_nodes[frame->id - base];
    switch (base)
    {
    case 0x180U:
        receive_ack(node, frame);
        break;
    case 0x200U:
        receive_fast(node, frame, now_ms);
        break;
    case 0x280U:
        receive_slow(node, frame, now_ms);
        break;
    case 0x300U:
        receive_fault(node, frame);
        break;
    default:
        if (frame->data[0] == MOTOR_REGISTER_READ_REPLY)
        {
            if (!receive_version_reply(node, frame, now_ms))
            {
                receive_motor_float(node, frame, CANFD_CMD_PARAMETER_READ);
            }
        }
        else if (frame->data[0] == MOTOR_REGISTER_WRITE_REPLY)
        {
            receive_motor_float(node, frame, CANFD_CMD_PARAMETER_WRITE);
        }
        else
        {
            receive_parameter(node, frame);
        }
        break;
    }
}
/* Retry an outstanding command or transmit a due cyclic command / 重试待确认命令或发送到期的周期命令 */
static void process_node(master_node_t *node, uint32_t now)
{
    if (node->status.load_torque_valid &&
        ((uint32_t)(now - node->status.fast_received_ms) >= CANFD_MASTER_LOAD_MAX_AGE_MS))
    {
        clear_load_torque(&node->status);
    }
    if (node->status.transaction == CANFD_MASTER_WAITING)
    {
        if ((node->attempts != 0U) &&
            ((uint32_t)(now - node->sent_ms) < CANFD_MASTER_ACK_TIMEOUT_MS))
        {
            return;
        }
        if (node->attempts > CANFD_MASTER_ACK_RETRIES)
        {
            node->status.transaction = CANFD_MASTER_TIMED_OUT;
            node->status.result = 6U;
            return;
        }
        (void)s_send(&node->pending, s_send_user);
        node->attempts++;
        node->sent_ms = now;
        return;
    }
    if (node->status.cyclic_enabled && ((uint32_t)(now - node->cycle_ms) >= node->cycle_period_ms))
    {
        node->cycle_ms = now;
        put_u16(&node->cycle.data[2], node->next_sequence);
        if (s_send(&node->cycle, s_send_user))
        {
            node->next_sequence++;
        }
    }
}
/* Check the image source and manage OTA command timeout/retry progression / 校验镜像源并处理 OTA 命令超时与重试 */
static void probe_rebooted_motor(uint8_t node)
{
    master_node_t *const target = &s_nodes[node];
    bsp_canfd_frame_t frame;

    /* Production motors may reject the FCT read without opening their
     * telemetry window. Disable is safe during boot and opens that window. */
    if (CANFD_MasterBuildAction(node, OTA_BOOT_DISABLE_ACTION, 0U, &frame))
    {
        put_u16(&frame.data[2], target->next_sequence);
        if (s_send(&frame, s_send_user))
        {
            ++target->next_sequence;
        }
    }
}

static bool try_send_ota(master_ota_t *ota, uint32_t now)
{
    if (!s_send(&ota->pending, s_send_user))
    {
        if (!ota->tx_blocked)
        {
            ota->tx_blocked = true;
            ota->blocked_ms = now;
        }
        else if ((now - ota->blocked_ms) >= CANFD_MASTER_OTA_TIMEOUT_MS)
        {
            fail_ota(ota, OTA_LOCAL_ERROR);
        }
        return false;
    }
    ota->tx_blocked = false;
    ota->status.retries = ota->attempts;
    ++ota->attempts;
    ota->sent_ms = now;
    return true;
}

static bool ota_preparing(const master_ota_t *ota)
{
    return (ota->status.state == CANFD_OTA_RUNNING) &&
           ((ota->status.command == CANFD_CMD_OTA_START) || (ota->status.command == CANFD_CMD_OTA_ERASE));
}

static bool motor_ota_can_process(uint8_t slot)
{
    const master_ota_t *const first = &s_motor_ota[0];
    if (slot != 0U)
    {
        return !ota_preparing(first);
    }
    /* Let each motor complete START and ERASE before adding DATA traffic. */
    return (first->status.command != CANFD_CMD_OTA_DATA) || !ota_preparing(&s_motor_ota[1]);
}

static bool send_ready_ota(master_ota_t *ota, uint32_t now)
{
    return (ota->status.state == CANFD_OTA_RUNNING) && ota->waiting &&
           (ota->status.command == CANFD_CMD_OTA_DATA) && (ota->attempts == 0U) &&
           !try_send_ota(ota, now) &&
           (ota->status.state == CANFD_OTA_RUNNING);
}

bool CANFD_MasterOTAProcessReady(uint32_t now_ms)
{
    if (s_send == NULL)
    {
        return false;
    }
    bool blocked = send_ready_ota(&s_ota, now_ms);
    for (uint8_t slot = 0U; slot < MOTOR_OTA_SLOT_COUNT; ++slot)
    {
        if (motor_ota_can_process(slot))
        {
            blocked = send_ready_ota(&s_motor_ota[slot], now_ms) || blocked;
        }
    }
    return blocked;
}

static void process_ota(master_ota_t *ota, uint32_t now)
{
    uint8_t buffer[256]; /* Bounded scratch buffer for incremental source CRC checks / 用于分段计算镜像源 CRC 的有界暂存缓冲区 */
    uint32_t length; /* Bytes read from the image source in this pass / 本次从镜像源读取的字节数 */
    if (ota->status.state == CANFD_OTA_SOURCE_CHECK)
    {
        length = ota->image.size - ota->source_offset;
        if (length > sizeof(buffer))
        {
            length = sizeof(buffer);
        }
        if (!ota->image.read(ota->source_offset, buffer, length, ota->image.user))
        {
            fail_ota(ota, OTA_LOCAL_ERROR);
            return;
        }
        ota->source_crc = crc32_update(ota->source_crc, buffer, length);
        ota->source_offset += length;
        if (ota->source_offset == ota->image.size)
        {
            if ((ota->source_crc ^ CRC_INITIAL) != ota->image.crc32)
            {
                fail_ota(ota, 6U);
                return;
            }
            if (!prepare_ota(ota, CANFD_CMD_OTA_START, now))
            {
                fail_ota(ota, OTA_LOCAL_ERROR);
            }
        }
        return;
    }
    if (ota->status.state == CANFD_OTA_WAIT_BOOT)
    {
        if ((uint32_t)(now - ota->boot_ms) >= CANFD_MASTER_OTA_BOOT_TIMEOUT_MS)
        {
            fail_ota(ota, OTA_LOCAL_ERROR);
        }
        else if ((now - ota->boot_probe_ms) >= OTA_BOOT_PROBE_PERIOD_MS)
        {
            ota->boot_probe_ms = now;
            probe_rebooted_motor(ota->status.node);
        }
        return;
    }
    if ((ota->status.state != CANFD_OTA_RUNNING) || !ota->waiting)
    {
        return;
    }
    const uint8_t command = ota->status.command;
    const bool flash_command = (command == CANFD_CMD_OTA_ERASE) || (command == CANFD_CMD_OTA_VERIFY) ||
                               (command == CANFD_CMD_OTA_ACTIVATE);
    const uint32_t interval = (ota->attempts == 0U) ? (flash_command ? OTA_FLASH_COMMAND_GUARD_MS : 0U) :
        (flash_command ? OTA_FLASH_COMMAND_TIMEOUT_MS : CANFD_MASTER_OTA_TIMEOUT_MS);
    if ((now - ota->sent_ms) < interval)
    {
        return;
    }
    if (ota->attempts > CANFD_MASTER_OTA_RETRIES)
    {
        fail_ota(ota, OTA_LOCAL_ERROR);
        return;
    }
    (void)try_send_ota(ota, now);
}
/* Advance OTA and per-node work once at the caller-provided timestamp / 使用调用方提供的时间戳推进 OTA 及各节点工作 */
void CANFD_MasterProcess(uint32_t now_ms)
{
    uint8_t id; /* Node ID traversed to service pending/cyclic traffic / 用于处理待确认或周期流量的节点号 */
    if (s_send == NULL)
    {
        return;
    }
    process_ota(&s_ota, now_ms);
    for (uint8_t slot = 0U; slot < MOTOR_OTA_SLOT_COUNT; ++slot)
    {
        if (motor_ota_can_process(slot))
        {
            process_ota(&s_motor_ota[slot], now_ms);
        }
    }
    /* 迟到只发送当前帧一次；不补发已过时的控制指令。 */
    for (id = 1U; id <= CANFD_MASTER_NODE_MAX; id++)
    {
        process_node(&s_nodes[id], now_ms);
    }
}
/* Copy the latest protocol status for one valid node / 复制有效节点的最新协议状态 */
bool CANFD_MasterGetNode(uint8_t node, canfd_master_node_status_t *status)
{
    if (!valid_node(node) || (status == NULL))
    {
        return false;
    }
    *status = s_nodes[node].status;
    return true;
}
/* Validate OTA parameters and begin checking the image source / 校验 OTA 参数并开始检查镜像源 */
static bool init_ota(master_ota_t *ota, uint8_t node, const canfd_master_image_t *image)
{
    if (!valid_node(node) || (image == NULL) || (image->read == NULL) || (image->session == 0U) ||
        (image->size < 8U) || (image->size > OTA_BLOCK_SIZE * UINT16_MAX) ||
        (image->version > 0x00FFFFFFUL) || s_nodes[node].status.cyclic_enabled ||
        (s_nodes[node].status.transaction == CANFD_MASTER_WAITING))
    {
        return false;
    }
    memset(ota, 0, sizeof(*ota));
    ota->image = *image;
    ota->status.node = node;
    ota->status.session = image->session;
    ota->status.image_size = image->size;
    return true;
}

bool CANFD_MasterOTAStart(uint8_t node, const canfd_master_image_t *image)
{
    if (CANFD_MasterOTABusy() || !init_ota(&s_ota, node, image))
    {
        return false;
    }
    s_ota.status.state = CANFD_OTA_SOURCE_CHECK;
    s_ota.source_crc = CRC_INITIAL;
    return true;
}

bool CANFD_MasterOTAStartVerified(uint8_t slot, uint8_t node, const canfd_master_image_t *image, uint32_t now_ms)
{
    if ((slot >= MOTOR_OTA_SLOT_COUNT) || ota_busy(&s_ota) ||
        ota_busy(&s_motor_ota[slot]) || (active_ota_for_node(node) != NULL))
    {
        return false;
    }
    master_ota_t *const ota = &s_motor_ota[slot];
    if (!init_ota(ota, node, image))
    {
        return false;
    }
    return prepare_ota(ota, CANFD_CMD_OTA_START, now_ms);
}

bool CANFD_MasterOTAGetMotorStatus(uint8_t slot, canfd_master_ota_status_t *status)
{
    if ((slot >= MOTOR_OTA_SLOT_COUNT) || (status == NULL))
    {
        return false;
    }
    *status = s_motor_ota[slot].status;
    return true;
}

/* Request OTA cancellation and prepare the abort exchange / 请求取消 OTA 并准备中止交互 */
bool CANFD_MasterOTACancel(uint32_t now_ms)
{
    if (!ota_busy(&s_ota))
    {
        return false;
    }
    if (s_ota.status.state == CANFD_OTA_SOURCE_CHECK)
    {
        s_ota.status.state = CANFD_OTA_CANCELLED;
        return true;
    }
    if (s_ota.status.state == CANFD_OTA_WAIT_BOOT)
    {
        return false;
    }
    return prepare_ota(&s_ota, CANFD_CMD_OTA_ABORT, now_ms);
}
/* Request the remote OTA block position and resume the appropriate command / 请求远端 OTA 数据块位置并恢复对应命令 */
bool CANFD_MasterOTAQuery(uint32_t now_ms)
{
    if ((s_ota.status.state != CANFD_OTA_RUNNING) || (s_ota.attempts != 0U) ||
        (s_ota.status.command == CANFD_CMD_OTA_START) ||
        (s_ota.status.command == CANFD_CMD_OTA_QUERY))
    {
        return false;
    }
    s_ota.query_resume_command = s_ota.status.command;
    return prepare_ota(&s_ota, CANFD_CMD_OTA_QUERY, now_ms);
}
void CANFD_MasterOTAOnBusOff(void)
{
    if (ota_busy(&s_ota))
    {
        fail_ota(&s_ota, OTA_LOCAL_ERROR);
    }
    for (uint8_t slot = 0U; slot < MOTOR_OTA_SLOT_COUNT; ++slot)
    {
        if (ota_busy(&s_motor_ota[slot]))
        {
            fail_ota(&s_motor_ota[slot], OTA_LOCAL_ERROR);
        }
    }
}

/* Copy the current OTA state to the caller / 将当前 OTA 状态复制给调用者 */
void CANFD_MasterOTAGetStatus(canfd_master_ota_status_t *status)
{
    if (status != NULL)
    {
        *status = s_ota.status;
    }
}
