/*============================================================================
 * File   : Application/Src/bluetooth.c
 * 说明   : TransitX BLE 应用协议层（App v2.8.2）：
 *          1. 全量状态（核心状态 + 电机/设备诊断）合并为单包 JSON 发送（TX 缓冲 896B）；
 *          2. 实时采集 CANFD_App / Panel_Task / ModeControl / 电机节点数据；
 *          3. 零动态内存解析 set_heart / set_mode / release_error 及管理指令并立即反馈。
 *============================================================================*/

#include "bluetooth.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bluetooth_task.h"
#include "canfd_app.h"
#include "canfd_tx_task.h"
#include "local_mode_config.h"
#include "mode_control.h"
#include "panel_task.h"

/* 静态 JSON 格式化缓冲区（仅由 Bluetooth_Task 单任务调用，避免占用任务栈空间） */
static char s_json_tx_buf[BT_TX_BUF_SIZE];

/* 最近一次成功解析到的 APP 命令 */
bt_rx_cmd_t g_bt_last_cmd;

/* 蓝牙协议层维护的设备参数状态（与面板 / CANFD 实时状态协同） */
static uint8_t  s_last_valid_mode       = (uint8_t)MODE_STRONG;
static uint8_t  s_sports_or_accessories = 0U;
static uint8_t  s_left_motor_speed      = 50U;
static uint8_t  s_right_motor_speed     = 50U;
static uint16_t s_little_step_tenths    = 10U; /* 默认 1.0 */
static uint8_t  s_version_model         = BT_VERSION_MODEL;
static uint8_t  s_max_torque_nm         = (uint8_t)S2_ASSIST_MAX_TORQUE_NM;
static char     s_sn_number[32]         = "";
static uint8_t  s_last_action_ok        = 0U;

/* 本次开机累计的历史故障码 */
static uint32_t s_his_device_status     = 0U;
static uint32_t s_his_motor_status[2]   = {0U, 0U};

/* 用于检测面板本地按键引起的模式/挡位变化 */
static control_mode_t s_prev_panel_mode = MODE_EMPTY;
static uint8_t        s_prev_panel_gear = 0U;
static bool           s_panel_tracked   = false;

/* 协议 3.2 节：编号 0~8 与 mode_control.h 中 control_mode_t (0~8) 一一对应 */
static const char *const s_mode_names[] = {
    "Powerful",  /* 0: MODE_STRONG */
    "Gentle",    /* 1: MODE_SOFT */
    "Exercise",  /* 2: MODE_EXERCISE */
    "Adjust",    /* 3: MODE_ADJUST */
    "Leftweak",  /* 4: MODE_LEFTWEAK */
    "Rightweak", /* 5: MODE_RIGHTWEAK */
    "Ai",        /* 6: MODE_AI */
    "Small",     /* 7: MODE_SMALL */
    "Demo"       /* 8: MODE_DEMO */
};

static const char *bt_mode_to_string(uint8_t mode_id)
{
    if (mode_id < (sizeof(s_mode_names) / sizeof(s_mode_names[0])))
    {
        return s_mode_names[mode_id];
    }
    return "Powerful";
}

static bool bt_string_to_mode(const char *name, control_mode_t *out_mode)
{
    if ((name == NULL) || (out_mode == NULL))
    {
        return false;
    }
    for (uint8_t i = 0U; i < (uint8_t)(sizeof(s_mode_names) / sizeof(s_mode_names[0])); ++i)
    {
        if (strcmp(name, s_mode_names[i]) == 0)
        {
            *out_mode = (control_mode_t)i;
            return true;
        }
    }
    return false;
}

/* 整数 0.1℃ 转字符串，避免依赖浮点 printf */
static void bt_format_temp_dc(char dest[12], int16_t dc)
{
    const uint32_t mag = (dc < 0) ? (uint32_t)(-(int32_t)dc) : (uint32_t)dc;
    (void)snprintf(dest, 12U, "%s%lu.%lu", (dc < 0) ? "-" : "",
                   (unsigned long)(mag / 10U), (unsigned long)(mag % 10U));
}

/* 在 JSON 字符串中查找指定 key 后的 value 起始位置（跳过空白和冒号） */
static const char *bt_json_find_value(const char *json, const char *key)
{
    char pattern[36];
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

/* 解析小数（如 0.9 / 1.2）并放大 10 倍存入 uint16_t（9 / 12） */
static bool bt_json_get_tenths(const char *json, const char *key, uint16_t *out_tenths)
{
    if ((json == NULL) || (key == NULL) || (out_tenths == NULL))
    {
        return false;
    }

    const char *p = bt_json_find_value(json, key);
    if ((p == NULL) || !isdigit((unsigned char)*p))
    {
        return false;
    }

    char *endptr = NULL;
    unsigned long whole = strtoul(p, &endptr, 10);
    if ((endptr == p) || (whole > 50UL))
    {
        return false;
    }

    unsigned long frac = 0UL;
    if ((*endptr == '.') && isdigit((unsigned char)endptr[1]))
    {
        frac = (unsigned long)(endptr[1] - '0');
    }

    *out_tenths = (uint16_t)((whole * 10UL) + frac);
    return true;
}

/* 解析长度为 2 的整型数组（如 [0, 6]） */
static bool bt_json_get_u8_pair(const char *json, const char *key, uint8_t out[2])
{
    if ((json == NULL) || (key == NULL) || (out == NULL))
    {
        return false;
    }

    const char *p = bt_json_find_value(json, key);
    if ((p == NULL) || (*p != '['))
    {
        return false;
    }
    p++;

    while ((*p != '\0') && isspace((unsigned char)*p))
    {
        p++;
    }
    if (!isdigit((unsigned char)*p))
    {
        return false;
    }
    char *endptr = NULL;
    unsigned long v0 = strtoul(p, &endptr, 10);
    if ((endptr == p) || (v0 >= (sizeof(s_mode_names) / sizeof(s_mode_names[0]))))
    {
        return false;
    }

    p = endptr;
    while ((*p != '\0') && isspace((unsigned char)*p))
    {
        p++;
    }
    if (*p != ',')
    {
        return false;
    }
    p++;
    while ((*p != '\0') && isspace((unsigned char)*p))
    {
        p++;
    }
    if (!isdigit((unsigned char)*p))
    {
        return false;
    }
    unsigned long v1 = strtoul(p, &endptr, 10);
    if ((endptr == p) || (v1 >= (sizeof(s_mode_names) / sizeof(s_mode_names[0]))))
    {
        return false;
    }

    out[0] = (uint8_t)v0;
    out[1] = (uint8_t)v1;
    return true;
}

/**
 * @brief 格式化组包 JSON 并调用底层非阻塞发送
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
 * @brief 采集当前设备全量状态（核心状态 + 左右电机及设备诊断信息）
 */
void Bluetooth_BuildCurrentStatus(bt_status_t *status)
{
    canfd_panel_state_t panel;
    canfd_master_node_status_t left;
    canfd_master_node_status_t right;
    control_mode_t active_mode = MODE_EMPTY;
    uint8_t active_gear        = 5U;
    uint32_t dev_status        = 0U;
    bool panel_ok              = false;

    if (status == NULL)
    {
        return;
    }

    (void)memset(status, 0, sizeof(*status));
    (void)memset(&panel, 0, sizeof(panel));
    (void)memset(&left, 0, sizeof(left));
    (void)memset(&right, 0, sizeof(right));

    Panel_GetUiSelection(&active_mode, &active_gear);
    Panel_BleQuick(status->quick_mode_list, false);

    panel_ok = CANFD_AppGetPanelState(&panel);
    if (panel_ok)
    {
        if (panel.mode_selected)
        {
            active_mode = panel.mode;
            active_gear = panel.gear;
        }
        if (panel.battery_valid)
        {
            status->battery_level = panel.battery_percent;
        }
        status->ai_recognition_start = panel.posture;
    }

    if (!panel_ok || !panel.battery_from_gauge)
    {
        dev_status |= (1U << 4U);
    }

    if (CANFD_AppGetNode(CANFD_TX_MOTOR_NODE_LEFT, &left) && left.fast_valid)
    {
        status->motor_l_status  = left.faults;
        status->motor_l_tmp_dc  = left.temperature_dc;
        status->motor_l_version = left.firmware_version;
        s_his_motor_status[0]  |= left.faults;
    }
    else
    {
        dev_status |= (1U << 0U);
    }

    if (CANFD_AppGetNode(CANFD_TX_MOTOR_NODE_RIGHT, &right) && right.fast_valid)
    {
        status->motor_r_status  = right.faults;
        status->motor_r_tmp_dc  = right.temperature_dc;
        status->motor_r_version = right.firmware_version;
        s_his_motor_status[1]  |= right.faults;
    }
    else
    {
        dev_status |= (1U << 1U);
    }

    s_his_device_status       |= dev_status;
    status->device_status      = dev_status;
    status->device_his_status  = s_his_device_status;
    status->motor_his_l_status = s_his_motor_status[0];
    status->motor_his_r_status = s_his_motor_status[1];

    if ((uint8_t)active_mode < (sizeof(s_mode_names) / sizeof(s_mode_names[0])))
    {
        s_last_valid_mode = (uint8_t)active_mode;
    }

    status->mode                  = bt_mode_to_string(s_last_valid_mode);
    status->torque_gear           = (active_gear > 0U) ? active_gear : 1U;
    status->sports_or_accessories = s_sports_or_accessories;
    status->left_motor_speed      = s_left_motor_speed;
    status->right_motor_speed     = s_right_motor_speed;
    status->step_number           = ModeControl_GetStepNumber();
    status->little_step_tenths    = s_little_step_tenths;
    status->version_model         = s_version_model;
    status->device_name           = BT_DEVICE_NAME;
    status->software_version      = BT_SOFTWARE_VERSION;
    status->hardware_version      = BT_HARDWARE_VERSION;
    status->device_id             = BT_DEVICE_ID;
}

/**
 * @brief 发送设备全量状态 JSON（25 个协议字段合并单包发送，TX 缓冲 896 字节）
 */
bool Bluetooth_SendStatus(const bt_status_t *status)
{
    char l_tmp[12];
    char r_tmp[12];

    if (status == NULL)
    {
        return false;
    }

    const char *mode     = (status->mode != NULL) ? status->mode : "Powerful";
    const char *dev_name = (status->device_name != NULL) ? status->device_name : BT_DEVICE_NAME;
    const char *sw_ver   = (status->software_version != NULL) ? status->software_version : BT_SOFTWARE_VERSION;
    const char *hw_ver   = (status->hardware_version != NULL) ? status->hardware_version : BT_HARDWARE_VERSION;
    const char *dev_id   = (status->device_id != NULL) ? status->device_id : BT_DEVICE_ID;

    bt_format_temp_dc(l_tmp, status->motor_l_tmp_dc);
    bt_format_temp_dc(r_tmp, status->motor_r_tmp_dc);

    return Bluetooth_SendJson(
        "{\"type\":\"status\",\"data\":{"
        "\"mode\":\"%s\","
        "\"torque_gear\":%u,"
        "\"Sports_or_Accessories\":%u,"
        "\"left_motor_speed\":%u,"
        "\"right_motor_speed\":%u,"
        "\"battery_level\":%u,"
        "\"step_number\":%lu,"
        "\"little_step_end_T\":%u.%u,"
        "\"AI_Recognition_start\":%u,"
        "\"version_model\":%u,"
        "\"device_name\":\"%s\","
        "\"software_version\":\"%s\","
        "\"hardware_version\":\"%s\","
        "\"device_id\":\"%s\","
        "\"quick_mode_list\":[%u,%u],"
        "\"device_status\":%lu,"
        "\"motor_L_status\":%lu,"
        "\"motor_R_status\":%lu,"
        "\"device_his_status\":%lu,"
        "\"motor_his_L_status\":%lu,"
        "\"motor_his_R_status\":%lu,"
        "\"motor_l_tmp\":%s,"
        "\"motor_r_tmp\":%s,"
        "\"motor_l_version\":%lu,"
        "\"motor_r_version\":%lu"
        "}}\r\n",
        mode,
        (unsigned int)status->torque_gear,
        (unsigned int)status->sports_or_accessories,
        (unsigned int)status->left_motor_speed,
        (unsigned int)status->right_motor_speed,
        (unsigned int)status->battery_level,
        (unsigned long)status->step_number,
        (unsigned int)(status->little_step_tenths / 10U),
        (unsigned int)(status->little_step_tenths % 10U),
        (unsigned int)status->ai_recognition_start,
        (unsigned int)status->version_model,
        dev_name,
        sw_ver,
        hw_ver,
        dev_id,
        (unsigned int)status->quick_mode_list[0],
        (unsigned int)status->quick_mode_list[1],
        (unsigned long)status->device_status,
        (unsigned long)status->motor_l_status,
        (unsigned long)status->motor_r_status,
        (unsigned long)status->device_his_status,
        (unsigned long)status->motor_his_l_status,
        (unsigned long)status->motor_his_r_status,
        l_tmp,
        r_tmp,
        (unsigned long)status->motor_l_version,
        (unsigned long)status->motor_r_version);
}

bool Bluetooth_SendCurrentStatus(void)
{
    bt_status_t status;
    Bluetooth_BuildCurrentStatus(&status);
    return Bluetooth_SendStatus(&status);
}

bool Bluetooth_SendWarning(const char *warning)
{
    if ((warning == NULL) || (warning[0] == '\0'))
    {
        return false;
    }
    return Bluetooth_SendJson("{\"type\":\"warning\",\"data\":{\"warning\":\"%s\"}}\r\n", warning);
}

bool Bluetooth_SendError(const char *error)
{
    if ((error == NULL) || (error[0] == '\0'))
    {
        return false;
    }
    return Bluetooth_SendJson("{\"type\":\"error\",\"data\":{\"error\":\"%s\"}}\r\n", error);
}

bool Bluetooth_SendSnReply(void)
{
    return Bluetooth_SendJson("{\"type\":\"SN_start\",\"data\":{\"sn_number\":\"%s\"}}\r\n", s_sn_number);
}

bool Bluetooth_SendTorqueReply(void)
{
    /* 严格保留协议历史拼写: tourque_start / tourque_max */
    return Bluetooth_SendJson("{\"type\":\"tourque_start\",\"data\":{\"tourque_max\":%u}}\r\n",
                              (unsigned int)s_max_torque_nm);
}

bool Bluetooth_SendCalibrateReply(uint8_t ok)
{
    return Bluetooth_SendJson("{\"type\":\"calibrate_start\",\"data\":{\"calibrate_start\":%u}}\r\n",
                              (unsigned int)ok);
}

bool Bluetooth_SendShutdownReply(uint8_t ok)
{
    return Bluetooth_SendJson("{\"type\":\"shutdown_start\",\"data\":{\"shutdown_start\":%u}}\r\n",
                              (unsigned int)ok);
}

/**
 * @brief 解析 APP 下发的 JSON 指令（兼容完整键 type/command 与简写键 ty/co）
 */
bool Bluetooth_ParseCommand(const char *json, size_t len, bt_rx_cmd_t *out_cmd)
{
    char msg_type[24];
    char cmd_name[32];

    if ((json == NULL) || (len < 2U) || (out_cmd == NULL))
    {
        return false;
    }

    (void)memset(out_cmd, 0, sizeof(*out_cmd));

    if ((json[0] != '{') || (strchr(json, '}') == NULL))
    {
        return false;
    }

    if (!bt_json_get_string(json, "type", msg_type, sizeof(msg_type)) &&
        !bt_json_get_string(json, "ty", msg_type, sizeof(msg_type)))
    {
        return false;
    }

    if ((strcmp(msg_type, "command") == 0) || (strcmp(msg_type, "co") == 0))
    {
        if (!bt_json_get_string(json, "command", cmd_name, sizeof(cmd_name)) &&
            !bt_json_get_string(json, "co", cmd_name, sizeof(cmd_name)))
        {
            return false;
        }

        if (strcmp(cmd_name, "set_heart") == 0)
        {
            out_cmd->type = BT_CMD_SET_HEART;
            return bt_json_get_u8(json, "heartbeat", &out_cmd->heartbeat);
        }
        if (strcmp(cmd_name, "set_mode") == 0)
        {
            out_cmd->type              = BT_CMD_SET_MODE;
            out_cmd->has_mode          = bt_json_get_string(json, "mode", out_cmd->mode, sizeof(out_cmd->mode));
            out_cmd->has_torque_gear   = bt_json_get_u8(json, "torque_gear", &out_cmd->torque_gear);
            out_cmd->has_sports        = bt_json_get_u8(json, "Sports_or_Accessories", &out_cmd->sports_or_accessories);
            out_cmd->has_left_speed    = bt_json_get_u8(json, "left_motor_speed", &out_cmd->left_motor_speed);
            out_cmd->has_right_speed   = bt_json_get_u8(json, "right_motor_speed", &out_cmd->right_motor_speed);
            out_cmd->has_little_step   = bt_json_get_tenths(json, "little_step_end_T", &out_cmd->little_step_tenths);
            out_cmd->has_version_model = bt_json_get_u8(json, "version_model", &out_cmd->version_model);
            out_cmd->has_quick_modes   = bt_json_get_u8_pair(json, "quick_mode_list", out_cmd->quick_mode_list);
            return out_cmd->has_mode || out_cmd->has_torque_gear || out_cmd->has_quick_modes;
        }
        if (strcmp(cmd_name, "release_error") == 0)
        {
            out_cmd->type = BT_CMD_RELEASE_ERROR;
            return true;
        }
        if ((strcmp(cmd_name, "start_firmware_update") == 0) || (strcmp(cmd_name, "sfu") == 0))
        {
            out_cmd->type = BT_CMD_START_FIRMWARE_UPDATE;
            return true;
        }
        if ((strcmp(cmd_name, "send_firmware_frame") == 0) || (strcmp(cmd_name, "sff") == 0))
        {
            out_cmd->type = BT_CMD_SEND_FIRMWARE_FRAME;
            return true;
        }
        if ((strcmp(cmd_name, "finish_firmware_update") == 0) || (strcmp(cmd_name, "ffu") == 0))
        {
            out_cmd->type = BT_CMD_FINISH_FIRMWARE_UPDATE;
            return true;
        }
        return false;
    }

    if (strcmp(msg_type, "set_SN") == 0)
    {
        out_cmd->type = BT_CMD_SET_SN;
        (void)bt_json_get_string(json, "sn_number", out_cmd->sn_number, sizeof(out_cmd->sn_number));
        return bt_json_get_u8(json, "set_SN", &out_cmd->action_code);
    }
    if (strcmp(msg_type, "set_torque") == 0)
    {
        out_cmd->type = BT_CMD_SET_TORQUE;
        (void)bt_json_get_u8(json, "torque_size", &out_cmd->torque_size);
        return bt_json_get_u8(json, "set_torque", &out_cmd->action_code);
    }
    if (strcmp(msg_type, "calibrate") == 0)
    {
        out_cmd->type = BT_CMD_CALIBRATE;
        return bt_json_get_u8(json, "set_calibrate", &out_cmd->action_code);
    }
    if (strcmp(msg_type, "shutdown") == 0)
    {
        out_cmd->type = BT_CMD_SHUTDOWN;
        return bt_json_get_u8(json, "set_shutdown", &out_cmd->action_code);
    }

    return false;
}

static void bt_apply_set_mode(const bt_rx_cmd_t *cmd)
{
    control_mode_t target_mode = (control_mode_t)s_last_valid_mode;
    uint8_t target_gear        = 5U;

    Panel_GetUiSelection(&target_mode, &target_gear);
    if ((uint8_t)target_mode >= (sizeof(s_mode_names) / sizeof(s_mode_names[0])))
    {
        target_mode = (control_mode_t)s_last_valid_mode;
    }

    if (cmd->has_mode)
    {
        control_mode_t parsed_mode = target_mode;
        if (bt_string_to_mode(cmd->mode, &parsed_mode))
        {
            target_mode       = parsed_mode;
            s_last_valid_mode = (uint8_t)parsed_mode;
        }
    }
    if (cmd->has_torque_gear && (cmd->torque_gear >= 1U) && (cmd->torque_gear <= 8U))
    {
        target_gear = cmd->torque_gear;
    }
    if (cmd->has_sports)
    {
        s_sports_or_accessories = (cmd->sports_or_accessories != 0U) ? 1U : 0U;
    }
    if (cmd->has_left_speed && (cmd->left_motor_speed <= 100U))
    {
        s_left_motor_speed = cmd->left_motor_speed;
    }
    if (cmd->has_right_speed && (cmd->right_motor_speed <= 100U))
    {
        s_right_motor_speed = cmd->right_motor_speed;
    }
    if (cmd->has_little_step && (cmd->little_step_tenths >= 4U) && (cmd->little_step_tenths <= 50U))
    {
        s_little_step_tenths = cmd->little_step_tenths;
    }
    if (cmd->has_version_model && (cmd->version_model > 0U))
    {
        s_version_model = cmd->version_model;
    }
    if (cmd->has_quick_modes)
    {
        Panel_BleQuick((uint8_t *)cmd->quick_mode_list, true);
    }

    (void)CANFD_AppModeSelect(target_mode, target_gear);
    Panel_SyncFromBluetooth(target_mode, target_gear);
    s_prev_panel_mode = target_mode;
    s_prev_panel_gear = target_gear;
    s_panel_tracked   = true;
}

/**
 * @brief 处理接收到的一包完整蓝牙数据并分发执行，返回需要回复的消息类型
 */
bt_rx_result_t Bluetooth_HandleRxPacket(const uint8_t *data, size_t len, bt_rx_cmd_t *out_cmd)
{
    bt_rx_cmd_t parsed;

    if ((data == NULL) || (len == 0U))
    {
        return BT_RX_IGNORED;
    }

    /* 在数据中定位首个 '{'，跳过前导空白或模组提示（如 +CONNECTED\r\n） */
    const char *start = memchr(data, '{', len);
    if (start == NULL)
    {
        return BT_RX_IGNORED;
    }

    size_t json_len = len - (size_t)(start - (const char *)data);
    if (!Bluetooth_ParseCommand(start, json_len, &parsed))
    {
        return BT_RX_INVALID_DATA;
    }

    g_bt_last_cmd = parsed;
    if (out_cmd != NULL)
    {
        *out_cmd = parsed;
    }

    switch (parsed.type)
    {
        case BT_CMD_SET_HEART:
            return BT_RX_HEART;

        case BT_CMD_SET_MODE:
            bt_apply_set_mode(&parsed);
            return BT_RX_CMD_OK;

        case BT_CMD_RELEASE_ERROR:
            return BT_RX_CMD_OK;

        case BT_CMD_SET_SN:
            if (parsed.action_code == 2U)
            {
                (void)strncpy(s_sn_number, parsed.sn_number, sizeof(s_sn_number) - 1U);
                s_sn_number[sizeof(s_sn_number) - 1U] = '\0';
            }
            return BT_RX_REPLY_SN;

        case BT_CMD_SET_TORQUE:
            if ((parsed.action_code == 2U) && (parsed.torque_size >= 1U) && (parsed.torque_size <= 100U))
            {
                s_max_torque_nm = parsed.torque_size;
            }
            return BT_RX_REPLY_TORQUE;

        case BT_CMD_CALIBRATE:
            s_last_action_ok = (parsed.action_code == 1U && CANFD_AppModeZeroJoints()) ? 1U : 0U;
            return BT_RX_REPLY_CALIBRATE;

        case BT_CMD_SHUTDOWN:
            s_last_action_ok = (parsed.action_code == 1U && CANFD_AppRequestPowerOff()) ? 1U : 0U;
            return BT_RX_REPLY_SHUTDOWN;

        default:
            return BT_RX_IGNORED;
    }
}

void Bluetooth_SetPacketHandler(const uint8_t *data, size_t len)
{
    (void)Bluetooth_HandleRxPacket(data, len, NULL);
}

/**
 * @brief 检测本地面板按键是否改变了模式或挡位（用于主动即时上报给 App）
 */
bool Bluetooth_PollPanelChanged(void)
{
    control_mode_t cur_mode = MODE_EMPTY;
    uint8_t cur_gear        = 0U;

    Panel_GetUiSelection(&cur_mode, &cur_gear);
    if (!s_panel_tracked)
    {
        s_prev_panel_mode = cur_mode;
        s_prev_panel_gear = cur_gear;
        s_panel_tracked   = true;
        return false;
    }
    if ((cur_mode != s_prev_panel_mode) || (cur_gear != s_prev_panel_gear))
    {
        s_prev_panel_mode = cur_mode;
        s_prev_panel_gear = cur_gear;
        return true;
    }
    return false;
}

uint8_t Bluetooth_GetLastActionResult(void)
{
    return s_last_action_ok;
}
