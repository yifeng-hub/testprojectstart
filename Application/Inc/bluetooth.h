#ifndef BLUETOOTH_H_
#define BLUETOOTH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 设备基础信息（对应蓝牙通信协议文档 status 字段） */
#ifndef BT_SOFTWARE_VERSION
#define BT_SOFTWARE_VERSION     "v1.0.0"
#endif

#ifndef BT_HARDWARE_VERSION
#define BT_HARDWARE_VERSION     "H1.0"
#endif

#ifndef BT_DEVICE_ID
#define BT_DEVICE_ID            "E1234567890"
#endif

/* 设备状态数据包结构（对应协议文档 type = "status"） */
typedef struct
{
    const char *mode;              /* 工作模式: "normal" / "Gentle" / "Powerful" / "Exercise" / "Adjust" */
    uint8_t     left_motor_speed;  /* 左电机挡位 */
    uint8_t     right_motor_speed; /* 右电机挡位 */
    uint8_t     battery_level;     /* 电量百分比 (0~100) */
    uint32_t    step_number;       /* 步数 */
    const char *software_version;  /* 软件版本号，如 "v1.0.0" */
    const char *hardware_version;  /* 硬件版本号，如 "H1.0" */
    const char *device_id;         /* 设备唯一标识码，如 "E1234567890" */
} bt_status_t;

/* APP 下发命令类型（对应协议文档 type = "command"） */
typedef enum
{
    BT_CMD_NONE = 0U,
    BT_CMD_SET_MODE,
    BT_CMD_FACTORY_RESET,
    BT_CMD_RELEASE_ERROR,
    BT_CMD_START_FIRMWARE_UPDATE,
    BT_CMD_SEND_FIRMWARE_FRAME,
    BT_CMD_FINISH_FIRMWARE_UPDATE
} bt_cmd_type_t;

/* 解析后的 APP 下发命令结构 */
typedef struct
{
    bt_cmd_type_t type;
    char          mode[16];
    uint8_t       left_motor_speed;
    uint8_t       right_motor_speed;
    bool          has_mode;
    bool          has_left_speed;
    bool          has_right_speed;
} bt_rx_cmd_t;

/* 接收数据包处理结果 */
typedef enum
{
    BT_RX_IGNORED = 0U,   /* 模组非 JSON 提示（如 +READY / +CONNECTED / OK） */
    BT_RX_CMD_OK,         /* 成功解析出一条有效 APP JSON 命令 */
    BT_RX_INVALID_DATA    /* 数据包损坏或字段无效，需回复 invalid_data 告警 */
} bt_rx_result_t;

/* 最近一次解析到的 APP 命令（便于调试器 Watch 查看） */
extern bt_rx_cmd_t g_bt_last_cmd;

/*============================================================================
 * 协议层发送接口（MCU -> APP）
 *============================================================================*/

/**
 * @brief 格式化组包 JSON 并通过蓝牙非阻塞发送
 * @param fmt 类似 printf 的 JSON 格式字符串
 * @return true: 组包并已启动异步发送; false: 格式错误、超长或发送通道忙
 */
bool Bluetooth_SendJson(const char *fmt, ...);

/**
 * @brief 从现有业务模块（CANFD_App / ModeControl）采集当前设备状态
 * @param status 输出状态结构体指针
 */
void Bluetooth_BuildCurrentStatus(bt_status_t *status);

/**
 * @brief 按协议格式组装并发送设备状态 JSON（type = "status"）
 * @param status 设备状态结构体指针
 * @return true: 已启动发送; false: 参数无效、超长或发送通道忙
 */
bool Bluetooth_SendStatus(const bt_status_t *status);

/**
 * @brief 采集当前真实设备状态并发送状态 JSON（type = "status"）
 * @return true: 已启动发送; false: 发送通道忙或组包失败
 */
bool Bluetooth_SendCurrentStatus(void);

/**
 * @brief 发送告警 JSON（type = "warning"，如 "invalid_data"）
 * @param warning 告警内容字符串
 * @return true: 已启动发送; false: 参数无效或发送通道忙
 */
bool Bluetooth_SendWarning(const char *warning);

/**
 * @brief 发送设备异常 JSON（type = "error"，如 "wear" / "angle"）
 * @param error 错误类型字符串
 * @return true: 已启动发送; false: 参数无效或发送通道忙
 */
bool Bluetooth_SendError(const char *error);

/*============================================================================
 * 协议层接收接口（APP -> MCU）
 *============================================================================*/

/**
 * @brief 解析 APP 下发的 JSON 命令字符串（零动态内存分配）
 * @param json    JSON 字符串指针（需以 '\0' 结尾）
 * @param len     有效字节数
 * @param out_cmd 输出解析结果结构体
 * @return true: 解析成功; false: JSON 格式损坏或命令不支持
 */
bool Bluetooth_ParseCommand(const char *json, size_t len, bt_rx_cmd_t *out_cmd);

/**
 * @brief 处理接收到的一包完整蓝牙数据并返回处理结果
 * @param data    完整数据包指针（末尾已补 '\0'）
 * @param len     数据包有效字节数
 * @param out_cmd 可选输出解析出的命令结构（可传 NULL）
 * @return BT_RX_IGNORED / BT_RX_CMD_OK / BT_RX_INVALID_DATA
 */
bt_rx_result_t Bluetooth_HandleRxPacket(const uint8_t *data, size_t len, bt_rx_cmd_t *out_cmd);

/**
 * @brief 兼容入口：处理接收到的一包完整蓝牙数据
 * @param data 完整数据包指针（末尾已自动补 '\0'）
 * @param len  数据包有效字节数
 */
void Bluetooth_SetPacketHandler(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* BLUETOOTH_H_ */
