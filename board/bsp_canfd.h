#ifndef BSP_CANFD_H_
#define BSP_CANFD_H_

#include <stdbool.h>
#include <stdint.h>
#include "fsl_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 与 Config Tools (board/peripherals.c) 中 CAN0_init() 保持一致 */
#define CANFD_RX_MB_IDX          0U
#define CANFD_TX_MB_IDX          1U
#define CANFD_MAX_PAYLOAD_LEN    64U

/**
 * @brief 控制 CAN 收发器使能引脚 (P1_10 / CAN0_SET)
 * @param enable true: 拉低进入正常工作模式; false: 拉高进入待机/关闭模式
 */
void BSP_CanFd_SetEnable(bool enable);

/**
 * @brief 初始化 CANFD BSP 层（外设时钟与波特率由 BOARD_InitPeripherals -> CAN0_init 完成）
 */
void BSP_CanFd_Init(void);

/**
 * @brief 将字节长度 (0 ~ 64) 映射为 CANFD DLC 编码值 (0x0 ~ 0xF)
 */
uint8_t BSP_CanFd_LenToDlc(uint8_t len);

/**
 * @brief 将 CANFD DLC 编码值 (0x0 ~ 0xF) 解码为实际字节长度 (0 ~ 64)
 */
uint8_t BSP_CanFd_DlcToLen(uint8_t dlc);

/**
 * @brief 发送一帧 CANFD 数据帧
 *
 * @param id         帧 ID（标准帧 11 位或扩展帧 29 位）
 * @param is_ext     false: 标准帧; true: 扩展帧
 * @param data       待发送数据指针（len == 0 时可为 NULL）
 * @param len        有效数据字节数（0 ~ 64；非标准长度会自动向上对齐到合法 CANFD DLC 并补 0）
 * @param brs        true: 启用数据段速率切换 (BRS, 1Mbps -> 5Mbps); false: 不切换速率
 * @param timeout_ms 等待发送完成超时时间（毫秒）；传 0 表示写入邮箱后立即返回
 * @retval kStatus_Success 发送成功（或 timeout_ms==0 时写入邮箱成功）
 * @retval kStatus_Timeout 等待总线应答超时（已自动复位发送邮箱）
 * @retval kStatus_Fail    发送邮箱忙或参数非法
 */
status_t BSP_CanFd_Send(uint32_t id,
                        bool is_ext,
                        const uint8_t *data,
                        uint8_t len,
                        bool brs,
                        uint32_t timeout_ms);

/**
 * @brief 非阻塞查询并读取一帧 CANFD 接收报文（MB0）
 *
 * @param id     输出帧 ID
 * @param is_ext 输出是否为扩展帧
 * @param data   输出数据缓冲区（至少 64 字节）
 * @param len    输出实际字节数
 * @return true: 读到新报文; false: 无新报文
 */
bool BSP_CanFd_Receive(uint32_t *id, bool *is_ext, uint8_t *data, uint8_t *len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CANFD_H_ */
