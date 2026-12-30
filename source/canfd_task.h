#ifndef CANFD_TASK_H_
#define CANFD_TASK_H_

#include <stdbool.h>
#include <stdint.h>
#include "bsp_canfd.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 最近一次收发记录（便于 Debug Watch 查看） */
typedef struct
{
    uint32_t rx_count;                     /* 累计接收帧数 */
    uint32_t tx_ok_count;                  /* 累计回发成功帧数 */
    uint32_t rx_id;                        /* 最近接收到的帧 ID */
    uint32_t tx_id;                        /* 最近回发的帧 ID (rx_id + 1) */
    uint8_t  len;                          /* 最近一帧的有效字节数 (0~64) */
    uint8_t  data[CANFD_MAX_PAYLOAD_LEN];  /* 最近接收并回发的数据数组 */
} canfd_echo_debug_t;

extern volatile canfd_echo_debug_t g_canfd_echo;

/**
 * @brief 创建 CANFD 接收回发任务（等待接收标准帧，原样数据以 rx_id + 1 回发）
 * @return true: 创建成功; false: 创建失败
 */
bool CANFD_TaskCreate(void);

#ifdef __cplusplus
}
#endif

#endif /* CANFD_TASK_H_ */
