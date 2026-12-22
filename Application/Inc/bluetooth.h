#ifndef BLUETOOTH_H_
#define BLUETOOTH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 设备基础信息（对应 TransitX BLE 协议文档 App v2.8.2） */
#ifndef BT_DEVICE_NAME
#define BT_DEVICE_NAME          "X1"
#endif

#ifndef BT_VERSION_MODEL
#define BT_VERSION_MODEL        21U       /* X1 APEX; 按目标机型可修改 */
#endif

#ifndef BT_SOFTWARE_VERSION
#define BT_SOFTWARE_VERSION     "v1.0.0"
#endif

#ifndef BT_HARDWARE_VERSION
#define BT_HARDWARE_VERSION     "V26.12.7" /* App 功能门控基准版本 */
#endif

#ifndef BT_DEVICE_ID
#define BT_DEVICE_ID            "E1234567890"
#endif

/* 设备全量状态结构（核心状态 + 电机与设备诊断信息，单包 JSON 发送） */
typedef struct
{
    const char *mode;                   /* Powerful/Gentle/Exercise/Ai/Demo/Small/Adjust/Leftweak/Rightweak */
    uint8_t     torque_gear;            /* 当前助力档位 (1~8) */
    uint8_t     sports_or_accessories;  /* 0=运动模式, 1=辅助模式 */
    uint8_t     left_motor_speed;       /* 左电机比例 (0~100, 默认 50) */
    uint8_t     right_motor_speed;      /* 右电机比例 (0~100, 默认 50) */
    uint8_t     battery_level;          /* 电量百分比 (0~100) */
    uint32_t    step_number;            /* 累计步数 */
    uint16_t    little_step_tenths;     /* 小步/下压系数 * 10（如 9 -> 0.9） */
    uint8_t     ai_recognition_start;   /* AI 姿态状态 (0~6) */
    uint8_t     version_model;          /* 机型标识 */
    const char *device_name;            /* 型号名称，如 "X1" */
    const char *software_version;       /* 软件版本号 */
    const char *hardware_version;       /* 主控固件版本号，如 "V26.12.7" */
    const char *device_id;              /* 主板唯一 ID */
    uint8_t     quick_mode_list[2];     /* 常用快捷模式编号 (0~8) */
    uint32_t    device_status;          /* 设备当前故障/状态码 */
    uint32_t    motor_l_status;         /* 左电机当前状态码 */
    uint32_t    motor_r_status;         /* 右电机当前状态码 */
    uint32_t    device_his_status;      /* 设备本次开机历史状态码 */
    uint32_t    motor_his_l_status;     /* 左电机本次开机历史状态码 */
    uint32_t    motor_his_r_status;     /* 右电机本次开机历史状态码 */
    int16_t     motor_l_tmp_dc;         /* 左电机温度，0.1℃ 单位（如 253 -> 25.3） */
    int16_t     motor_r_tmp_dc;         /* 右电机温度，0.1℃ 单位 */
    uint32_t    motor_l_version;        /* 左电机固件版本号 */
    uint32_t    motor_r_version;        /* 右电机固件版本号 */
} bt_status_t;

/* APP 下发指令类型 */
typedef enum
{
    BT_CMD_NONE = 0U,
    BT_CMD_SET_HEART,
    BT_CMD_SET_MODE,
    BT_CMD_RELEASE_ERROR,
    BT_CMD_SET_SN,
    BT_CMD_SET_TORQUE,
    BT_CMD_CALIBRATE,
    BT_CMD_SHUTDOWN,
    BT_CMD_START_FIRMWARE_UPDATE,
    BT_CMD_SEND_FIRMWARE_FRAME,
    BT_CMD_FINISH_FIRMWARE_UPDATE
} bt_cmd_type_t;

/* 解析后的 APP 下发命令结构 */
typedef struct
{
    bt_cmd_type_t type;
    uint8_t       heartbeat;
    char          mode[16];
    uint8_t       torque_gear;
    uint8_t       sports_or_accessories;
    uint8_t       left_motor_speed;
    uint8_t       right_motor_speed;
    uint16_t      little_step_tenths;
    uint8_t       version_model;
    uint8_t       quick_mode_list[2];
    uint8_t       action_code;          /* set_SN / set_torque 操作码: 1=查询, 2=写入 */
    uint8_t       torque_size;          /* set_torque 最大扭矩 (1~100) */
    char          sn_number[32];
    bool          has_mode;
    bool          has_torque_gear;
    bool          has_sports;
    bool          has_left_speed;
    bool          has_right_speed;
    bool          has_little_step;
    bool          has_version_model;
    bool          has_quick_modes;
} bt_rx_cmd_t;

/* 接收数据包处理结果（指示任务层下一步需要发送的回执） */
typedef enum
{
    BT_RX_IGNORED = 0U,
    BT_RX_HEART,            /* heartbeat=1/2: 回复单包全量状态 */
    BT_RX_CMD_OK,           /* 控制命令执行成功：立即回复单包全量状态确认 */
    BT_RX_REPLY_SN,         /* 回复 SN_start */
    BT_RX_REPLY_TORQUE,     /* 回复 tourque_start */
    BT_RX_REPLY_CALIBRATE,  /* 回复 calibrate_start */
    BT_RX_REPLY_SHUTDOWN,   /* 回复 shutdown_start */
    BT_RX_INVALID_DATA      /* 非法数据包 */
} bt_rx_result_t;

/* 最近一次解析到的 APP 命令（便于调试器 Watch 查看） */
extern bt_rx_cmd_t g_bt_last_cmd;

/*============================================================================
 * 协议层发送接口（MCU -> APP）
 *============================================================================*/

bool Bluetooth_SendJson(const char *fmt, ...);
void Bluetooth_BuildCurrentStatus(bt_status_t *status);
bool Bluetooth_SendStatus(const bt_status_t *status);
bool Bluetooth_SendCurrentStatus(void);
bool Bluetooth_SendWarning(const char *warning);
bool Bluetooth_SendError(const char *error);
bool Bluetooth_SendSnReply(void);
bool Bluetooth_SendTorqueReply(void);
bool Bluetooth_SendCalibrateReply(uint8_t ok);
bool Bluetooth_SendShutdownReply(uint8_t ok);

/*============================================================================
 * 协议层接收与状态同步接口（APP -> MCU）
 *============================================================================*/

bool Bluetooth_ParseCommand(const char *json, size_t len, bt_rx_cmd_t *out_cmd);
bt_rx_result_t Bluetooth_HandleRxPacket(const uint8_t *data, size_t len, bt_rx_cmd_t *out_cmd);
void Bluetooth_SetPacketHandler(const uint8_t *data, size_t len);
bool Bluetooth_PollPanelChanged(void);
uint8_t Bluetooth_GetLastActionResult(void);

#ifdef __cplusplus
}
#endif

#endif /* BLUETOOTH_H_ */
