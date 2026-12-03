#ifndef CANFD_TASK_H_
#define CANFD_TASK_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 创建 CANFD 周期发送测试任务（持续发送 48 字节 CANFD 报文）
 * @return true: 创建成功; false: 创建失败
 */
bool CANFD_TaskCreate(void);

#ifdef __cplusplus
}
#endif

#endif /* CANFD_TASK_H_ */
