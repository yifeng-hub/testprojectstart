#ifndef BLUETOOTH_TASK_H_
#define BLUETOOTH_TASK_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 最近一次查询到的蓝牙名称（方便在调试器 Watch 窗口直接查看） */
extern char g_bt_name[32];

/**
 * @brief 初始化蓝牙 LPUART4 (P3_27 TX / P3_28 RX) 串口及环形接收缓冲
 * @return true: 初始化成功; false: 初始化失败
 */
bool BluetoothInit(void);

/**
 * @brief 发送 AT+NAME?\r\n 查询 MX-01P 当前蓝牙名称
 * @param name_buf   输出名称缓冲区
 * @param buf_size   缓冲区大小（字节）
 * @param timeout_ms 等待响应超时时间（毫秒）
 * @return true: 查询并解析成功; false: 超时或响应格式不匹配
 */
bool Bluetooth_QueryName(char *name_buf, size_t buf_size, uint32_t timeout_ms);

/**
 * @brief 创建蓝牙任务 (Bluetooth_Task)
 * @return true: 创建成功; false: 创建失败
 */
bool Bluetooth_TaskCreate(void);

#ifdef __cplusplus
}
#endif

#endif /* BLUETOOTH_TASK_H_ */
