/*============================================================================
 * File   : Application/Src/bluetooth.c
 * 说明   : 蓝牙应用协议层（JSON 组包发送、状态采集、JSON 接收解析与命令分发）。
 * 依赖   : 通过 bluetooth_task.h 提供的非阻塞接口 Bluetooth_Send() 收发数据，
 *          通过 canfd_app.h / mode_control.h 线程安全接口读取设备状态。
 *          不直接操作底层 LPUART4 / DMA 硬件。
 *============================================================================*/

#include "bluetooth.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bluetooth_task.h"
#include "canfd_app.h"
#include "mode_control.h"

/* 静态 JSON 格式化缓冲区（仅由 Bluetooth_Task 单任务调用，避免占用任务栈空间） */
static char s_json_tx_buf[BT_TX_BUF_SIZE];

/* 最近一次成功解析到的 APP 命令 */
bt_rx_cmd_t g_bt_last_cmd;

/* 将内部 control_mode_t 映射为蓝牙通信协议约定的模式名称字符串 */
static const char *bt_mode_to_string(control_mode_t mode, bool mode_selected)
{
    if (!mode_selected)
    {
        return "normal";
    }

    switch (mode)
    {
        case MODE_STRONG:
            return "Powerful";
        case MODE_SOFT:
            return "Gentle";
        case MODE_EXERCISE:
            return "Exercise";
        case MODE_ADJUST:
            return "Adjust";
        case MODE_EMPTY:
        default:
            return "normal";
    }
}

/* 在 JSON 字符串中查找指定 key 后的 value 起始位置（跳过空白和冒号） */
static const char *bt_json_find_value(const char *json, const char *key)
{
    char pattern[32];
    int pat_len = snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    if ((pat_len <= 0) || ((size_t)pat_len >= sizeof(pattern)))
    {
        return NULL;
    }

    const char *p = strstr(json, pattern);
    if (p == NULL)
    {
        return NULL;
    }

    p += pat_len;
    while ((*p != '\0') && isspace((unsigned char)*p))
    {
        p++;
    }
    if (*p != ':')
    {
        return NULL;
    }
    p++;
    while ((*p != '\0') && isspace((unsigned char)*p))
    {
        p++;
    }
    return p;
}

/* 提取 JSON 字符串类型字段值 */
static bool bt_json_get_string(const char *json, const char *key, char *out, size_t out_size)
{
    if ((json == NULL) || (key == NULL) || (out == NULL) || (out_size < 2U))
    {
        return false;
    }

    const char *p = bt_json_find_value(json, key);
    if ((p == NULL) || (*p != '"'))
    {
        return false;
    }
    p++;

    size_t idx = 0U;
    while ((*p != '\0') && (*p != '"'))
    {
        if (idx + 1U >= out_size)
        {
            return false;
        }
        out[idx++] = *p++;
    }

    if (*p != '"')
    {
        return false;
    }
    out[idx] = '\0';
    return true;
}

/* 提取 JSON 无符号整数类型字段值（0~255） */
static bool bt_json_get_u8(const char *json, const char *key, uint8_t *out)
{
    if ((json == NULL) || (key == NULL) || (out == NULL))
    {
        return false;
    }

    const char *p = bt_json_find_value(json, key);
    if ((p == NULL) || !isdigit((unsigned char)*p))
    {
        return false;
    }

    char *endptr = NULL;
    unsigned long val = strtoul(p, &endptr, 10);
    if ((endptr == p) || (val > 255UL))
    {
        return false;
    }

    *out = (uint8_t)val;
    return true;
}

/**
 * @brief 格式化组包 JSON 并调用底层非阻塞发送
 * @note  若格式化后的 JSON 长度 >= BT_TX_BUF_SIZE 会返回 false，避免发出截断的残缺 JSON。
 */
bool Bluetooth_SendJson(const char *fmt, ...)
{
    va_list args;

    if (fmt == NULL)
    {
        return false;
    }

    va_start(args, fmt);
    int len = vsnprintf(s_json_tx_buf, sizeof(s_json_tx_buf), fmt, args);
    va_end(args);

    if ((len <= 0) || ((size_t)len >= sizeof(s_json_tx_buf)))
    {
        return false;
    }

    return Bluetooth_Send(s_json_tx_buf, (size_t)len);
}

/**
 * @brief 从 CANFD_App 与 ModeControl 采集当前设备实时状态
 */
void Bluetooth_BuildCurrentStatus(bt_status_t *status)
{
    canfd_panel_state_t panel;

    if (status == NULL)
    {
        return;
    }

    (void)memset(status, 0, sizeof(*status));
    (void)memset(&panel, 0, sizeof(panel));

    status->mode             = "normal";
    status->left_motor_speed = 0U;
    status->right_motor_speed = 0U;
    status->battery_level    = 0U;
    status->step_number      = ModeControl_GetStepNumber();
    status->software_version = BT_SOFTWARE_VERSION;
    status->hardware_version = BT_HARDWARE_VERSION;
    status->device_id        = BT_DEVICE_ID;

    if (CANFD_AppGetPanelState(&panel))
    {
        status->mode = bt_mode_to_string(panel.mode, panel.mode_selected);
        if (panel.mode_selected && (panel.mode != MODE_EMPTY))
        {
            status->left_motor_speed  = panel.gear;
            status->right_motor_speed = panel.gear;
        }
        if (panel.battery_valid)
        {
            status->battery_level = panel.battery_percent;
        }
    }
}

/**
 * @brief 按蓝牙通信协议格式组装并发送设备状态 JSON（type = "status"）
 */
bool Bluetooth_SendStatus(const bt_status_t *status)
{
    if (status == NULL)
    {
        return false;
    }

    const char *mode   = (status->mode != NULL) ? status->mode : "normal";
    const char *sw_ver = (status->software_version != NULL) ? status->software_version : BT_SOFTWARE_VERSION;
    const char *hw_ver = (status->hardware_version != NULL) ? status->hardware_version : BT_HARDWARE_VERSION;
    const char *dev_id = (status->device_id != NULL) ? status->device_id : BT_DEVICE_ID;

    return Bluetooth_SendJson(
        "{\"type\":\"status\",\"data\":{"
        "\"mode\":\"%s\","
        "\"left_motor_speed\":%u,"
        "\"right_motor_speed\":%u,"
        "\"battery_level\":%u,"
        "\"step_number\":%lu,"
        "\"software_version\":\"%s\","
        "\"hardware_version\":\"%s\","
        "\"device_id\":\"%s\""
        "}}\r\n",
        mode,
        (unsigned int)status->left_motor_speed,
        (unsigned int)status->right_motor_speed,
        (unsigned int)status->battery_level,
        (unsigned long)status->step_number,
        sw_ver,
        hw_ver,
        dev_id);
}

/**
 * @brief 采集当前真实设备状态并发送状态 JSON
 */
bool Bluetooth_SendCurrentStatus(void)
{
    bt_status_t status;
    Bluetooth_BuildCurrentStatus(&status);
    return Bluetooth_SendStatus(&status);
}

/**
 * @brief 发送告警 JSON（type = "warning"）
 */
bool Bluetooth_SendWarning(const char *warning)
{
    if ((warning == NULL) || (warning[0] == '\0'))
    {
        return false;
    }

    return Bluetooth_SendJson("{\"type\":\"warning\",\"data\":{\"warning\":\"%s\"}}\r\n", warning);
}

/**
 * @brief 发送错误 JSON（type = "error"）
 */
bool Bluetooth_SendError(const char *error)
{
    if ((error == NULL) || (error[0] == '\0'))
    {
        return false;
    }

    return Bluetooth_SendJson("{\"type\":\"error\",\"data\":{\"error\":\"%s\"}}\r\n", error);
}

/**
 * @brief 解析 APP 下发的 JSON 命令包
 */
bool Bluetooth_ParseCommand(const char *json, size_t len, bt_rx_cmd_t *out_cmd)
{
    char msg_type[16];
    char cmd_name[32];

    if ((json == NULL) || (len < 2U) || (out_cmd == NULL))
    {
        return false;
    }

    (void)memset(out_cmd, 0, sizeof(*out_cmd));

    /* 基本完整性检查：必须包含闭合的大括号 */
    if ((json[0] != '{') || (strchr(json, '}') == NULL))
    {
        return false;
    }

    if (!bt_json_get_string(json, "type", msg_type, sizeof(msg_type)))
    {
        return false;
    }
    if (strcmp(msg_type, "command") != 0)
    {
        return false;
    }

    if (!bt_json_get_string(json, "command", cmd_name, sizeof(cmd_name)))
    {
        return false;
    }

    if (strcmp(cmd_name, "set_mode") == 0)
    {
        out_cmd->type           = BT_CMD_SET_MODE;
        out_cmd->has_mode       = bt_json_get_string(json, "mode", out_cmd->mode, sizeof(out_cmd->mode));
        out_cmd->has_left_speed = bt_json_get_u8(json, "left_motor_speed", &out_cmd->left_motor_speed);
        out_cmd->has_right_speed = bt_json_get_u8(json, "right_motor_speed", &out_cmd->right_motor_speed);
        return out_cmd->has_mode;
    }
    if (strcmp(cmd_name, "FactoryReset") == 0)
    {
        out_cmd->type = BT_CMD_FACTORY_RESET;
        return true;
    }
    if (strcmp(cmd_name, "release_error") == 0)
    {
        out_cmd->type = BT_CMD_RELEASE_ERROR;
        return true;
    }
    if (strcmp(cmd_name, "start_firmware_update") == 0)
    {
        out_cmd->type = BT_CMD_START_FIRMWARE_UPDATE;
        return true;
    }
    if (strcmp(cmd_name, "send_firmware_frame") == 0)
    {
        out_cmd->type = BT_CMD_SEND_FIRMWARE_FRAME;
        return true;
    }
    if (strcmp(cmd_name, "finish_firmware_update") == 0)
    {
        out_cmd->type = BT_CMD_FINISH_FIRMWARE_UPDATE;
        return true;
    }

    return false;
}

/**
 * @brief 处理接收到的一包完整蓝牙数据并返回解析结果
 */
bt_rx_result_t Bluetooth_HandleRxPacket(const uint8_t *data, size_t len, bt_rx_cmd_t *out_cmd)
{
    bt_rx_cmd_t parsed;

    if ((data == NULL) || (len == 0U))
    {
        return BT_RX_IGNORED;
    }

    /* 跳过前导空白字符 */
    size_t offset = 0U;
    while ((offset < len) && isspace((unsigned char)data[offset]))
    {
        offset++;
    }
    if (offset >= len)
    {
        return BT_RX_IGNORED;
    }

    /* 过滤掉模组自带的非 JSON 提示（如 +READY / +CONNECTED / +DISCONN / OK） */
    if (data[offset] != (uint8_t)'{')
    {
        return BT_RX_IGNORED;
    }

    if (!Bluetooth_ParseCommand((const char *)&data[offset], len - offset, &parsed))
    {
        return BT_RX_INVALID_DATA;
    }

    g_bt_last_cmd = parsed;
    if (out_cmd != NULL)
    {
        *out_cmd = parsed;
    }

    /* 后续在此根据 parsed.type 分发执行 CANFD_AppModeSelect / CANFD_AppEnterPanelStandby 等控制命令 */
    return BT_RX_CMD_OK;
}

/**
 * @brief 兼容入口：处理接收到的一包完整蓝牙数据
 */
void Bluetooth_SetPacketHandler(const uint8_t *data, size_t len)
{
    (void)Bluetooth_HandleRxPacket(data, len, NULL);
}
