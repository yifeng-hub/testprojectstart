/*============================================================================
 * File: Application/Inc/canfd_protocol.h
 * Description: This file defines the CAN FD protocol parsing and encoding logic for command/response handling.
 * Description (Chinese): 该文件定义 CAN FD 协议解析和编码逻辑，用于命令和响应处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef CANFD_PROTOCOL_H
#define CANFD_PROTOCOL_H
#include <stdint.h>
#include <stdbool.h>
#include "bsp_canfd.h"

#define CANFD_MASTER_NODE_MAX 63U
#define CANFD_OTA_REPLY_BASE 0x480U
#define CANFD_MASTER_CONTROL_PERIOD_MS 5U
#define CANFD_MASTER_LOAD_MAX_AGE_MS 30U
#define CANFD_MASTER_ACK_TIMEOUT_MS 50U
#define CANFD_MASTER_ACK_RETRIES 3U
#define CANFD_MASTER_OTA_TIMEOUT_MS 500U
#define CANFD_MASTER_OTA_RETRIES 5U
#define CANFD_MASTER_OTA_BOOT_TIMEOUT_MS 30000U

/* 参数服务补充定义：类型编号固定，长度必须与类型一致。 */
typedef enum
{
    CANFD_PARAMETER_U8 = 1,
    CANFD_PARAMETER_I16 = 2,
    CANFD_PARAMETER_U16 = 3,
    CANFD_PARAMETER_I32 = 4,
    CANFD_PARAMETER_U32 = 5,
    CANFD_PARAMETER_FLOAT32 = 6,
    CANFD_PARAMETER_U64 = 7,
    CANFD_PARAMETER_I64 = 8
} canfd_parameter_type_t;

/* 主控只发送命令、解析响应，不执行电机状态机或控制环。 */
typedef enum
{
    CANFD_CMD_ACTION = 0x01,
    CANFD_CMD_VELOCITY = 0x02,
    CANFD_CMD_POSITION = 0x03,
    CANFD_CMD_TORQUE = 0x04,
    CANFD_CMD_EMERGENCY = 0x05,
    CANFD_CMD_MIT = 0x06,
    CANFD_CMD_PARAMETER_READ = 0x10,
    CANFD_CMD_PARAMETER_WRITE = 0x11,
    CANFD_CMD_PARAMETER_SAVE = 0x12,
    CANFD_CMD_PARAMETER_DEFAULT = 0x13,
    CANFD_CMD_ACK = 0x20,
    CANFD_CMD_NACK = 0x21,
    CANFD_CMD_FAST_STATUS = 0x30,
    CANFD_CMD_FAST_JOINT_STATUS = 0x33,
    CANFD_CMD_SLOW_STATUS = 0x31,
    CANFD_CMD_FAULT = 0x40,
    CANFD_CMD_OTA_START = 0x60,
    CANFD_CMD_OTA_ERASE = 0x61,
    CANFD_CMD_OTA_DATA = 0x62,
    CANFD_CMD_OTA_VERIFY = 0x63,
    CANFD_CMD_OTA_ACTIVATE = 0x64,
    CANFD_CMD_OTA_QUERY = 0x65,
    CANFD_CMD_OTA_ABORT = 0x66,
    CANFD_CMD_OTA_ACK = 0x70,
    CANFD_CMD_OTA_NACK = 0x71
} canfd_command_t;

typedef enum
{
    CANFD_MASTER_IDLE = 0,
    CANFD_MASTER_WAITING,
    CANFD_MASTER_ACKED,
    CANFD_MASTER_NACKED,
    CANFD_MASTER_TIMED_OUT,
    CANFD_MASTER_CANCELLED
} canfd_master_transaction_state_t;

/* 整数单位与 PDF 一致；主控接收时间与电机上电运行时间分别保存。 */
typedef struct
{
    bool fast_valid;
    bool slow_valid;
    bool parameter_valid;
    bool cyclic_enabled;
    uint8_t motor_state;
    uint8_t fast_motor_state;
    uint16_t fast_sequence;
    uint16_t slow_sequence;
    uint32_t fast_received_ms;
    uint32_t slow_received_ms;
    uint32_t lost_status_frames;
    uint32_t rejected_frames;
    int32_t velocity_mrpm;
    int32_t position_mdeg; /* Native joint position for FAST_JOINT_STATUS, rotor for legacy. */
    bool joint_position_valid;
    int16_t current_ca;
    uint16_t voltage_cv;
    int16_t temperature_dc;
    uint32_t faults;
    uint16_t status_bits;
    int16_t load_torque_cnm; /* Joint-side estimated load, 0.01 N*m per count. */
    bool load_torque_valid; /* Updated with fast_received_ms, expires in MasterProcess. */
    uint32_t uptime_ms;
    uint32_t boot_generation;
    uint32_t firmware_version;
    uint32_t firmware_full_version; /* Four octets from the motor version register. */
    uint8_t reset_reason;
    uint16_t parameter_version;
    uint32_t runtime_s;
    uint32_t peak_current_ca;
    int32_t peak_temperature_dc;
    uint32_t fault_count;
    canfd_master_transaction_state_t transaction;
    uint8_t last_command;
    uint16_t last_command_sequence;
    uint8_t result;
    uint8_t last_ack_state;
    uint16_t last_ack_fast_sequence;
    uint16_t detail;
    uint8_t fault_severity;
    uint16_t fault_code;
    uint32_t fault_time_ms;
    int16_t fault_velocity_drpm;
    uint16_t fault_event_count;
    uint16_t parameter_id;
    uint8_t parameter_type;
    uint8_t parameter_length;
    uint8_t parameter_value[8];
} canfd_master_node_status_t;

typedef enum
{
    CANFD_OTA_IDLE = 0,
    CANFD_OTA_SOURCE_CHECK,
    CANFD_OTA_RUNNING,
    CANFD_OTA_WAIT_BOOT,
    CANFD_OTA_COMPLETE,
    CANFD_OTA_FAILED,
    CANFD_OTA_CANCELLED
} canfd_master_ota_state_t;

typedef struct
{
    canfd_master_ota_state_t state;
    uint8_t node;
    uint8_t command;
    uint8_t result; /* 0xFF 表示主控本地读取、超时或格式错误。 */
    uint32_t session;
    uint32_t acknowledged_bytes;
    uint32_t image_size;
    uint32_t next_block;
    uint8_t retries;
} canfd_master_ota_status_t;

/* 镜像读取回调和 user 必须在整个升级期间有效；version=0x00MMmmpp。 */
typedef struct
{
    uint32_t session;
    uint32_t size;
    uint32_t crc32;
    uint32_t version;
    bool (*read)(uint32_t offset, uint8_t *data, uint32_t length, void *user);
    void *user;
} canfd_master_image_t;
typedef bool (*canfd_master_send_t)(const bsp_canfd_frame_t *frame, void *user);

/* Protocol state is serialized by canfd_app.c; tasks use canfd_app.h APIs. */
/* Initialize protocol state and install the outgoing-frame callback / 初始化协议状态并设置发送帧回调 */
bool CANFD_MasterInit(canfd_master_send_t send, void *user);
/* Validate, sequence, and send or schedule one protocol frame / 校验并为协议帧分配序号，然后发送或安排周期发送 */
bool CANFD_MasterSubmit(const bsp_canfd_frame_t *frame, bool cyclic, uint16_t period_ms,
                        uint32_t now_ms);
/* Disable periodic transmission for one node, or all nodes when node is zero / 停止指定节点的周期发送，node 为零时停止全部节点 */
void CANFD_MasterStopCycle(uint8_t node);
/* Cancel only the matching transaction; queued BSP frames still require draining. */
bool CANFD_MasterCancelTransaction(uint8_t node, uint16_t sequence);
/* Read-only status query for motor firmware with FCT support. No control watchdog refresh. */
bool CANFD_MasterRequestFeedback(uint8_t node);
bool CANFD_MasterRequestFirmwareVersion(uint8_t node, uint32_t now_ms);
bool CANFD_MasterFeedbackQueryUnsupported(uint8_t node);
/* Parse one received status, parameter, command-acknowledgment, or OTA frame / 解析收到的状态、参数、命令应答或 OTA 帧 */
void CANFD_MasterReceive(const bsp_canfd_frame_t *frame, uint32_t now_ms);
/* Advance acknowledgment retries, cyclic sends, and OTA state / 推进应答重试、周期发送及 OTA 状态机 */
void CANFD_MasterProcess(uint32_t now_ms);
/* Retrieve the current status for a valid motor node / 获取有效电机节点的当前状态 */
bool CANFD_MasterGetNode(uint8_t node, canfd_master_node_status_t *status);
/* Start a validated image transfer to the specified motor node / 启动向指定电机节点传输已校验镜像 */
bool CANFD_MasterOTAStart(uint8_t node, const canfd_master_image_t *image);
/* The owner must verify the Flash image and keep it immutable until both slots are idle. */
bool CANFD_MasterOTAStartVerified(uint8_t slot, uint8_t node, const canfd_master_image_t *image, uint32_t now_ms);
bool CANFD_MasterOTAGetMotorStatus(uint8_t slot, canfd_master_ota_status_t *status);
bool CANFD_MasterOTABusy(void);
/* Send newly prepared OTA frames and report if any submission was blocked. */
bool CANFD_MasterOTAProcessReady(uint32_t now_ms);
/* Request cancellation of the active OTA session / 请求取消正在进行的 OTA 会话 */
bool CANFD_MasterOTACancel(uint32_t now_ms);
void CANFD_MasterOTAOnBusOff(void);
/* Request the remote OTA session's current transfer position / 请求远端 OTA 会话的当前传输位置 */
bool CANFD_MasterOTAQuery(uint32_t now_ms);
/* Retrieve the current OTA transfer status / 获取当前 OTA 传输状态 */
void CANFD_MasterOTAGetStatus(canfd_master_ota_status_t *status);

/* 构造帧暂不分配 Seq；提交时对每个节点独立递增。 */
/* Construct an action command frame / 构造动作控制命令帧 */
#define CANFD_ACTION_ZERO_JOINT (4U)
bool CANFD_MasterBuildAction(uint8_t node, uint8_t action, uint8_t mode, bsp_canfd_frame_t *frame);
/* Construct a velocity-control command frame / 构造速度控制命令帧 */
bool CANFD_MasterBuildVelocity(uint8_t node, int32_t mrpm, uint32_t acceleration_ms,
                               uint32_t deceleration_ms, uint16_t timeout_ms,
                               bsp_canfd_frame_t *frame);
/* Construct a position-control command frame / 构造位置控制命令帧 */
bool CANFD_MasterBuildPosition(uint8_t node, int32_t mdeg, uint32_t maximum_mrpm, uint32_t ramp_ms,
                               uint16_t timeout_ms, bsp_canfd_frame_t *frame);
/* Construct a torque-control command frame / 构造转矩控制命令帧 */
bool CANFD_MasterBuildTorque(uint8_t node, int32_t torque_mnm, int32_t limit_mnm,
                             uint16_t timeout_ms, bsp_canfd_frame_t *frame);
/* Construct an MIT-control command frame after validating floating-point inputs / 校验浮点参数后构造 MIT 控制命令帧 */
bool CANFD_MasterBuildMIT(uint8_t node, float torque, float position, float velocity, float kp,
                          float kd, bsp_canfd_frame_t *frame);
/* Construct an emergency-stop command for one or all nodes / 构造面向单节点或全部节点的紧急停止命令 */
bool CANFD_MasterBuildEmergency(uint8_t node, uint8_t stop_type, uint8_t reason,
                                bsp_canfd_frame_t *frame);
/* Construct a parameter-read request / 构造参数读取请求帧 */
/* Read a float from the motor's typed 32-bit register service. */
bool CANFD_MasterBuildMotorFloatRead(uint8_t node, uint16_t address, bsp_canfd_frame_t *frame);
bool CANFD_MasterBuildMotorFloatWrite(uint8_t node, uint16_t address, float value, bsp_canfd_frame_t *frame);
bool CANFD_MasterBuildParameterRead(uint8_t node, uint16_t id, uint16_t index,
                                    bsp_canfd_frame_t *frame);
/* Construct a parameter-write request using the supplied encoded value / 使用给定编码值构造参数写入请求帧 */
bool CANFD_MasterBuildParameterWrite(uint8_t node, uint16_t id, uint8_t type, const uint8_t *value,
                                     uint8_t length, bsp_canfd_frame_t *frame);
/* Construct a parameter-save or restore-defaults request / 构造参数保存或恢复默认值请求帧 */
bool CANFD_MasterBuildParameterSave(uint8_t node, bool defaults, bsp_canfd_frame_t *frame);
/* Compute the protocol's CRC-16 checksum / 计算协议使用的 CRC-16 校验值 */
uint16_t CANFD_ProtocolCRC16(const uint8_t *data, uint32_t length);
/* Compute the protocol's CRC-32 checksum / 计算协议使用的 CRC-32 校验值 */
uint32_t CANFD_ProtocolCRC32(const uint8_t *data, uint32_t length);

#endif
