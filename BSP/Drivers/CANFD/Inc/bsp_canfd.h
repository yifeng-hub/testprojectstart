/*============================================================================
 * File: BSP/Drivers/CANFD/Inc/bsp_canfd.h
 * Description: This file implements the CAN FD peripheral driver and driver configuration interfaces.
 * Description (Chinese): 该文件实现 CAN FD 外设驱动及配置接口。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_CANFD_H
#define BSP_CANFD_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @file bsp_canfd.h
 * @brief MCXA175 CAN/CAN FD板级驱动的对外接口。
 *
 */

/** @brief 同步收发接口永久等待标记。 */
#define BSP_CANFD_TIMEOUT_FOREVER (0xFFFFFFFFUL)

/**
 * @brief BSP CAN FD 接口统一状态码。
 *
 * BSP 函数成功时返回 BSP_CANFD_OK；失败时返回对应枚举值的负数，
 * 例如非法实例返回 -(int32_t)BSP_CANFD_ERR_INSTANCE。
 */
typedef enum
{
  BSP_CANFD_OK = 0,              /**< 操作成功。 */
  BSP_CANFD_ERR_INVALID_ARG = 1, /**< 指针为空、ID/DLC/位速率等参数非法。 */
  BSP_CANFD_ERR_INSTANCE = 2,    /**< 控制器实例号无效；当前仅支持 CAN0。 */
  BSP_CANFD_ERR_NOT_INIT = 3,    /**< 控制器尚未初始化。 */
  BSP_CANFD_ERR_BUSY = 4,        /**< 发送 Mailbox 或控制器正在执行其他操作。 */
  BSP_CANFD_ERR_EMPTY = 5,       /**< 裸机软件接收环形缓冲区中暂时没有报文。 */
  BSP_CANFD_ERR_TIMEOUT = 6,     /**< 同步操作在指定时间内没有完成。 */
  BSP_CANFD_ERR_UNSUPPORTED = 7, /**< 当前硬件或本版驱动不支持该配置。 */
  BSP_CANFD_ERR_IO = 8,          /**< NXP FlexCAN 底层驱动调用失败。 */
  BSP_CANFD_ERR_FULL = 9         /**< 裸机软件发送队列已满，当前报文未入队。 */
} bsp_canfd_error_t;

/**
 * @brief 与具体芯片驱动解耦的 CAN/CAN FD 报文。
 *
 * dlc 是总线中的数据长度编码，data_len 是对应的实际字节数。
 * 对于 DLC 0～8，两者数值相同；DLC 9～15 分别对应
 * 12、16、20、24、32、48、64 字节。
 */
typedef struct
{
  uint32_t id;          /**< 标准帧使用低 11 位，扩展帧使用低 29 位。 */
  bool is_extended_id;  /**< true：29 位扩展帧；false：11 位标准帧。 */
  bool is_remote_frame; /**< true：远程帧；false：数据帧。CAN FD 不支持远程帧。 */
  bool brs_enable;      /**< true：CAN FD 数据域切换到 data_bitrate。 */
  bool fd_format;       /**< true：CAN FD；false：Classic CAN。 */
  uint8_t dlc;          /**< 数据长度码，合法范围为 0～15。 */
  uint8_t data_len;     /**< data[] 中实际有效的字节数，合法范围为 0～64。 */
  uint8_t data[64];     /**< 报文有效载荷，未使用区域不参与发送。 */
} bsp_canfd_frame_t;

/** @brief CAN FD 控制器工作模式。 */
typedef enum
{
  BSP_CANFD_MODE_NORMAL = 0,  /**< 正常模式：参与仲裁、发送 ACK 并正常收发。 */
  BSP_CANFD_MODE_LISTEN_ONLY, /**< 只听模式：监听总线但不发送 ACK。 */
  BSP_CANFD_MODE_LOOPBACK,    /**< 内部回环：不经过外部收发器，用于软件自测。 */
  BSP_CANFD_MODE_SLEEP        /**< 休眠模式：本版未实现，调用时返回不支持。 */
} bsp_canfd_mode_t;

/** @brief BSP 向应用层报告的 CAN FD 事件。 */
typedef enum
{
  BSP_CANFD_EVENT_RX_IND = 0,  /**< 新报文已放入裸机接收缓冲区。 */
  BSP_CANFD_EVENT_TX_COMPLETE, /**< 当前异步或同步报文发送完成。 */
  BSP_CANFD_EVENT_BUS_OFF,     /**< 控制器已进入 Bus-Off，应用可在主循环中恢复。 */
  BSP_CANFD_EVENT_ERROR        /**< 底层报告其他错误、接收队列满或发送启动失败。 */
} bsp_canfd_event_t;

/**
 * @brief CAN FD event callback type. / CAN FD 事件回调函数类型。
 * @param instance_id CAN instance that raised the event. / 产生事件的 CAN 实例号。
 * @param event       Event identifier. / 事件类型。
 * @param arg         user_data passed during initialization. / 初始化时传入的 user_data。
 *
 * @note 回调由 CAN 中断上下文调用，只能做置标志等短操作；禁止在回调中
 *       调用同步收发接口、长时间循环或其他可能阻塞的函数。
 */
typedef void (*bsp_canfd_callback_t)(uint8_t instance_id, bsp_canfd_event_t event, void *arg);

/* Called in the ISR; copy the frame without blocking. NULL keeps the BSP ring.
 * 在中断中调用；应立即复制报文且不可阻塞。设为 NULL 时由 BSP 环形队列缓存。
 */
typedef bool (*bsp_canfd_rx_callback_t)(const bsp_canfd_frame_t *frame, void *arg);

/** @brief CAN FD 控制器初始化参数。 */
typedef struct
{
  uint32_t nominal_bitrate; /**< 仲裁域位速率，单位 bit/s，例如 500000。 */
  uint32_t data_bitrate;    /**< 数据域位速率，单位 bit/s，例如 2000000。 */
  bsp_canfd_mode_t mode;    /**< 初始化后进入的工作模式。 */
  bsp_canfd_callback_t cb;  /**< 可选事件回调；不需要回调时填写 NULL。 */
  void *user_data;          /**< 原样传给回调的应用层上下文指针。 */
  bsp_canfd_rx_callback_t rx_callback;
} bsp_canfd_config_t;

/** @brief 接收 Mailbox 的 ID 过滤配置。 */
typedef struct
{
  uint32_t filter_id;      /**< 目标报文 ID。 */
  uint32_t filter_mask;    /**< ID 掩码；掩码位为 1 表示对应 ID 位参与比较。 */
  bool is_extended_id;     /**< true：扩展帧过滤；false：标准帧过滤。 */
  uint8_t fifo_assignment; /**< 接收资源编号；当前仅支持 0，即 RX Mailbox 0。 */
} bsp_canfd_filter_config_t;

/** @brief Initialize CAN0, mailboxes, filtering, and the interrupt transfer handle. / 初始化 CAN0、收发 Mailbox、过滤器及中断传输句柄。 */
int32_t bsp_canfd_init(uint8_t instance_id, const bsp_canfd_config_t *config);

/** @brief Stop transfers, deinitialize CAN0, and clear its software state. / 停止收发、关闭 CAN0 并清空软件运行状态。 */
int32_t bsp_canfd_deinit(uint8_t instance_id);

/** @brief Switch operating mode by reinitializing the controller. / 通过重新初始化控制器切换工作模式。 */
int32_t bsp_canfd_set_mode(uint8_t instance_id, bsp_canfd_mode_t mode);

/** @brief Configure the receive ID, mask, and standard/extended frame format. / 配置接收报文 ID、掩码及标准帧或扩展帧格式。 */
int32_t bsp_canfd_config_filter(uint8_t instance_id,
                                const bsp_canfd_filter_config_t *filter_cfg);

/**
 * @brief Validate and queue a frame without waiting for bus transmission. / 校验报文并放入裸机发送流程；不等待实际发送完成。
 * @note  硬件忙时先写入软件 TX 队列；队列已满返回 BSP_CANFD_ERR_FULL。
 */
int32_t bsp_canfd_send_async(uint8_t instance_id, const bsp_canfd_frame_t *frame);

/** @brief Abort queued transmissions and submit an emergency frame with priority. / 急停专用：中止旧发送、清空待发队列并优先提交急停帧。 */
int32_t bsp_canfd_send_emergency(uint8_t instance_id, const bsp_canfd_frame_t *frame);

/** @brief Retrieve one frame immediately; return ERR_EMPTY if the receive queue is empty. / 立即取出一帧；接收队列为空时返回 ERR_EMPTY。 */
int32_t bsp_canfd_receive_async(uint8_t instance_id, bsp_canfd_frame_t *frame);

/** @brief Send a frame and poll completion for up to timeout_ms. / 启动发送并轮询完成状态，最长等待 timeout_ms。 */
int32_t bsp_canfd_send_sync(uint8_t instance_id,
                            const bsp_canfd_frame_t *frame,
                            uint32_t timeout_ms);

/** @brief Poll the software receive queue for a frame for up to timeout_ms. / 轮询软件接收缓冲区，最长等待 timeout_ms 获取一帧报文。 */
int32_t bsp_canfd_receive_sync(uint8_t instance_id,
                               bsp_canfd_frame_t *frame,
                               uint32_t timeout_ms);

/**
 * @brief Read the union of the last error snapshot and current FlexCAN status flags. / 读取最近一次错误快照与当前 FlexCAN 状态标志的并集。
 * @note  无效实例或未初始化返回 0；恢复或重新初始化成功后快照清零。
 */
uint32_t bsp_canfd_get_error_state(uint8_t instance_id);

/** @brief Return true when hardware and software transmit queues are both empty. / 硬件发送和软件等待队列均为空时返回 true。 */
bool bsp_canfd_is_tx_idle(uint8_t instance_id);

/**
 * @brief Abort transfers and reinitialize CAN0 with its saved settings for Bus-Off recovery. / 中止当前传输并按原配置重新初始化 CAN0，以执行 Bus-Off 恢复。
 * @note  该函数会清空 BSP 的 TX/RX 软件队列，应在主循环而非中断中调用。
 */
int32_t bsp_canfd_recover_bus_off(uint8_t instance_id);

#endif /* BSP_CANFD_H */
