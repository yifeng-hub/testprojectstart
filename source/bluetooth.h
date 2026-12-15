#ifndef BLUETOOTH_H_
#define BLUETOOTH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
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

/**
 * @brief 格式化组包 JSON 并通过蓝牙非阻塞发送
 * @param fmt 类似 printf 的 JSON 格式字符串
 * @return true: 组包并已启动异步发送; false: 格式错误、超长或发送通道忙
 */
bool Bluetooth_SendJson(const char *fmt, ...);

/**
 * @brief 按协议格式组装并发送设备状态 JSON（type = "status"）
 * @param status 设备状态结构体指针
 * @return true: 已启动发送; false: 参数无效、超长或发送通道忙
 */
bool Bluetooth_SendStatus(const bt_status_t *status);

/**
 * @brief 处理接收到的一包完整蓝牙数据（协议层入口）
 * @param data 完整数据包指针（末尾已自动补 '\0'）
 * @param len  数据包有效字节数
 */
void Bluetooth_SetPacketHandler(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* BLUETOOTH_H_ */
