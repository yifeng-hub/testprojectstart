/*============================================================================
 * File   : source/bluetooth.c
 * 说明   : 蓝牙应用协议层（JSON 组包发送、JSON 接收解析与控制命令分发）。
 * 依赖   : 通过 bluetooth_task.h 提供的非阻塞接口 Bluetooth_Send() 收发数据，
 *          不直接操作底层 LPUART4 / DMA 硬件。
 *============================================================================*/

#include "bluetooth.h"

#include <stdarg.h>
#include <stdio.h>

#include "bluetooth_task.h"

/**
 * @brief 格式化组包 JSON 并调用底层非阻塞发送
 * @note  若格式化后的 JSON 长度 >= BT_TX_BUF_SIZE 会返回 false，避免发出截断的残缺 JSON。
 */
bool Bluetooth_SendJson(const char *fmt, ...)
{
    char tx_buf[BT_TX_BUF_SIZE];
    va_list args;

    if (fmt == NULL)
    {
        return false;
    }

    va_start(args, fmt);
    int len = vsnprintf(tx_buf, sizeof(tx_buf), fmt, args);
    va_end(args);

    if ((len <= 0) || ((size_t)len >= sizeof(tx_buf)))
    {
        return false;
    }

    return Bluetooth_Send(tx_buf, (size_t)len);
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
    const char *sw_ver = (status->software_version != NULL) ? status->software_version : "v1.0.0";
    const char *hw_ver = (status->hardware_version != NULL) ? status->hardware_version : "H1.0";
    const char *dev_id = (status->device_id != NULL) ? status->device_id : "E1234567890";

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
 * @brief 处理接收到的一包完整蓝牙数据
 * @note  由 Bluetooth_Task 在收到完整包后直接调用；
 *        后续在此解析 APP 发来的 JSON，并将控制结构体通过 FreeRTOS 队列发给 CANFD 任务。
 */
void Bluetooth_SetPacketHandler(const uint8_t *data, size_t len)
{
    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    /* 过滤掉模组自带的非 JSON 提示（如 +CONNECTED / +DISCONN / OK） */
    if (data[0] != (uint8_t)'{')
    {
        return;
    }

    /* TODO: 在此解析 JSON 数据，并将控制命令结构体通过 xQueueSend() 发给 CANFD 任务 */
}
