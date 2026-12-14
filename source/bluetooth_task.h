#ifndef BLUETOOTH_TASK_H_
#define BLUETOOTH_TASK_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BT_TX_BUF_SIZE          128U
#define BT_RX_BUF_SIZE          128U

/* 通用发送/接收缓冲区及最近一次收发字节数（支持字符串或任意二进制数据） */
extern uint8_t g_bt_tx_buf[BT_TX_BUF_SIZE + 1U];
extern size_t  g_bt_tx_len;
extern uint8_t g_bt_rx_buf[BT_RX_BUF_SIZE + 1U];
extern size_t  g_bt_rx_len;

/**
 * @brief 初始化蓝牙 LPUART4 (P3_27 TX / P3_28 RX)、中断异步发送及 DMA0_CH1 循环接收
 * @return true: 初始化成功; false: 初始化失败
 */
bool BluetoothInit(void);

/**
 * @brief 查询当前异步发送是否忙
 * @return true: 正在发送中; false: 空闲可发送
 */
bool Bluetooth_IsTxBusy(void);

/**
 * @brief 非阻塞通用蓝牙发送：通过 LPUART_TransferSendNonBlocking 启动后台中断发送并立即返回
 * @param data 待发送数据指针（字符串、sprintf/snprintf 结果、二进制数组、结构体）
 * @param len  待发送字节数（1 ~ BT_TX_BUF_SIZE）
 * @return true: 已启动发送; false: 参数无效、未初始化或上一次尚未发完
 */
bool Bluetooth_Send(const void *data, size_t len);

/**
 * @brief 纯非阻塞通用蓝牙接收：从 DMA0_CH1 环形缓冲快取并自动按空闲超时拼完整包
 * @param buf     输出缓冲区；传 NULL 时仅写入全局 g_bt_rx_buf
 * @param max_len buf 最大容量（buf 为 NULL 时忽略）
 * @return 0: 无数据或当前包尚未收完整; >0: 本次收到的完整一包字节数
 */
size_t Bluetooth_Receive(void *buf, size_t max_len);

/* 在创建蓝牙任务前设置非阻塞整包处理函数。数据仅在回调期间有效。 */
typedef void (*bluetooth_packet_handler_t)(const uint8_t *data, size_t len);
void Bluetooth_SetPacketHandler(bluetooth_packet_handler_t handler);

/**
 * @brief 创建蓝牙任务 (Bluetooth_Task)
 * @return true: 创建成功; false: 创建失败
 */
bool Bluetooth_TaskCreate(void);

#ifdef __cplusplus
}
#endif

#endif /* BLUETOOTH_TASK_H_ */
