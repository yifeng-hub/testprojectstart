/*============================================================================
 * File: Application/Inc/canfd_local_update.h
 * Description: This file implements local firmware update handling, verification logic, and flash update state transitions.
 * Description (Chinese): 该文件实现本地固件更新、版本校验和 Flash 更新状态管理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef CANFD_LOCAL_UPDATE_H
#define CANFD_LOCAL_UPDATE_H
#include <stdint.h>
#include <stdbool.h>
#include "canfd_protocol.h"

/* 主控自身升级服务使用独立 ID，绝不按电机节点处理 0x400 请求。 */
#define CANFD_LOCAL_UPDATE_REQUEST_ID 0x501U
#define CANFD_LOCAL_UPDATE_RESPONSE_ID 0x581U

/* Initialize local-update state and its CAN send callback / 初始化本地升级状态及 CAN 发送回调 */
void CANFD_LocalUpdateInit(canfd_master_send_t send, void *user);
/* Validate and handle one local-update request frame / 校验并处理一帧本地升级请求 */
bool CANFD_LocalUpdateCanPrepare(const bsp_canfd_frame_t *frame);
void CANFD_LocalUpdateReceive(const bsp_canfd_frame_t *frame, bool may_start);
/* Submit a pending reply and reset only after activation ACK transmission / 提交待发送响应，并仅在激活 ACK 发出后复位 */
void CANFD_LocalUpdateProcess(bool bus_tx_idle);
/* Report whether an update session or activation is in progress / 判断升级会话或激活流程是否正在进行 */
bool CANFD_LocalUpdateBusy(void);
/* Requeue a cached activation reply after CAN bus-off recovery / CAN 总线 Bus-Off 恢复后重新排队缓存的激活响应 */
void CANFD_LocalUpdateRetryReply(void);

#endif
