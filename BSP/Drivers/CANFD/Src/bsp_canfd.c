/*============================================================================
 * File: BSP/Drivers/CANFD/Src/bsp_canfd.c
 * Description: This file implements the CAN FD peripheral driver and driver configuration interfaces.
 * Description (Chinese): 该文件实现 CAN FD 外设驱动及配置接口。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "bsp_canfd.h"
#include "bsp_canfd_cfg.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "fsl_common.h"

/* 环形队列额外保留一个槽位，用“读写索引相等”唯一表示队列为空。 */
#define BSP_CANFD_RX_SLOT_COUNT (BSP_CANFD_RX_QUEUE_LENGTH + 1U)
#define BSP_CANFD_TX_SLOT_COUNT (BSP_CANFD_TX_QUEUE_LENGTH + 1U)

/* ESR1 的 FLTCONF 字段等于 2 时，FlexCAN 已进入 Bus-Off 状态。 */
#define BSP_CANFD_FLTCONF_BUS_OFF CAN_ESR1_FLTCONF(2U)

/* @brief CAN0 裸机运行上下文结构体。*/
typedef struct
{
  bool initialized;                       /* true 表示 CAN0 已完成初始化。 */
  volatile bool tx_busy;                  /* true 表示 TX MB1 正在发送。 */
  bsp_canfd_config_t cfg;                 /* 保存初始化参数，供模式切换和恢复使用。 */
  flexcan_handle_t handle;                /* NXP FlexCAN 中断传输句柄。 */
  flexcan_mb_transfer_t rx_xfer;          /* RX MB0 的非阻塞传输描述符。 */
  flexcan_mb_transfer_t tx_xfer;          /* TX MB1 的非阻塞传输描述符。 */
  flexcan_fd_frame_t rx_hw;               /* NXP 驱动写入的硬件接收帧。 */
  flexcan_fd_frame_t tx_hw;               /* NXP 驱动读取的硬件发送帧。 */
  bsp_canfd_frame_t rx_slots[BSP_CANFD_RX_SLOT_COUNT]; /* 裸机接收环形缓冲区。 */
  volatile uint8_t rx_write;              /* 中断写入位置，只由中断推进。 */
  volatile uint8_t rx_read;               /* 主循环读取位置，只由主循环推进。 */
  bsp_canfd_frame_t tx_slots[BSP_CANFD_TX_SLOT_COUNT]; /* 等待发送的软件队列。 */
  volatile uint8_t tx_write;              /* 应用提交下一帧的位置。 */
  volatile uint8_t tx_read;               /* BSP 启动下一帧的位置。 */
  bsp_canfd_filter_config_t active_filter; /* 当前生效的过滤器，切换模式时恢复。 */
  bool filter_valid;                       /* true 表示 active_filter 已经生效。 */
  volatile uint32_t last_error_state;      /* 错误中断到达时保存的 ESR1 快照。 */
  volatile bool bus_off;                   /* true 表示最近一次错误进入 Bus-Off。 */
} canfd_ctx_t;

/** @brief 定义上下文实例。 */
static canfd_ctx_t s_canfd;

/** @brief Check whether the instance identifies this board's CAN0. / 检查实例号是否为本开发板支持的 CAN0。 */
static bool valid_instance(uint8_t instance_id)
{
  return instance_id == BSP_CANFD_INSTANCE_ID;
}

/** @brief Check whether the requested mode is a defined enum value. / 检查请求模式是否属于已定义枚举值。 */
static bool valid_mode(bsp_canfd_mode_t mode)
{
  return mode <= BSP_CANFD_MODE_SLEEP;
}

/**
 * @brief 把 CAN/CAN FD 的 DLC 编码转换为实际字节数。
 * @brief Convert a CAN/CAN FD DLC code to its payload byte length.
 * @param dlc 数据长度码，合法范围为 0～15。
 * @param len 输出实际字节数的地址。
 * @return 参数合法返回 true，否则返回 false。
 */
static bool dlc_to_length(uint8_t dlc, uint8_t *len)
{
  /* Lookup table mapping each valid DLC code to its byte count. / 将有效 DLC 编码映射为数据字节数的查找表。 */
  static const uint8_t length_map[16] = {
      0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

  if ((dlc > 15U) || (len == NULL))
  {
    return false;
  }

  *len = length_map[dlc];
  return true;
}

/** @brief Wait for at least one millisecond using the SDK delay helper. / 使用 SDK 延时函数等待至少一毫秒。 */
static void wait_one_millisecond(void)
{
  SDK_DelayAtLeastUs(1000U, SystemCoreClock);
}

/** @brief Compute the next wrapped index in a ring buffer. / 计算环形缓冲区中下一个回绕索引。 */
static uint8_t next_queue_index(uint8_t index, uint8_t slot_count)
{
  index++;
  if (index >= slot_count)
  {
    index = 0U;
  }
  return index;
}

/**
 * @brief 把 BSP 通用报文转换为 NXP FlexCAN FD 硬件报文。
 * @brief Convert a BSP CAN frame into the NXP FlexCAN FD representation.
 * @param input  BSP 层报文，只读取。
 * @param output NXP SDK 报文，由本函数完整填写。
 */
static void frame_to_hardware(const bsp_canfd_frame_t *input, flexcan_fd_frame_t *output)
{
  /* Index of the payload byte currently copied to the hardware frame. / 当前复制到硬件帧的数据字节索引。 */
  uint8_t byte_index;

  memset(output, 0, sizeof(*output));

  /* NXP SDK 要求标准 ID 和扩展 ID 使用各自的移位宏写入寄存器格式。 */
  output->id = input->is_extended_id ? FLEXCAN_ID_EXT(input->id) : FLEXCAN_ID_STD(input->id);
  output->format = input->is_extended_id ? kFLEXCAN_FrameFormatExtend
                                         : kFLEXCAN_FrameFormatStandard;
  output->type = input->is_remote_frame ? kFLEXCAN_FrameTypeRemote : kFLEXCAN_FrameTypeData;
  output->edl = input->fd_format;
  output->brs = input->brs_enable;
  output->length = input->dlc;

  /*
   * FlexCAN 的 dataWord[] 按大端字节顺序保存总线数据：
   * data[0] 位于 dataWord[0] 的 bit31～24，data[1] 位于 bit23～16。
   */
  for (byte_index = 0U; byte_index < input->data_len; byte_index++)
  {
    output->dataWord[byte_index / 4U] |=
        (uint32_t)input->data[byte_index] << (24U - (8U * (byte_index % 4U)));
  }
}

/**
 * @brief 把 NXP FlexCAN FD 硬件报文转换为 BSP 通用报文。
 * @brief Convert an NXP FlexCAN FD frame into the BSP representation.
 * @param input  NXP SDK 已接收的硬件报文。
 * @param output 应用层可直接使用的 BSP 报文。
 */
static void frame_from_hardware(const flexcan_fd_frame_t *input, bsp_canfd_frame_t *output)
{
  /* Index of the payload byte currently copied from the hardware frame. / 当前从硬件帧复制的数据字节索引。 */
  uint8_t byte_index;
  /* Payload byte count decoded from the hardware DLC. / 根据硬件 DLC 解码得到的数据字节数。 */
  uint8_t length = 0U;

  memset(output, 0, sizeof(*output));

  output->is_extended_id = (input->format == kFLEXCAN_FrameFormatExtend);
  output->id = output->is_extended_id
                   ? ((input->id >> CAN_ID_EXT_SHIFT) & 0x1FFFFFFFU)
                   : ((input->id >> CAN_ID_STD_SHIFT) & 0x7FFU);
  output->is_remote_frame = (input->type == kFLEXCAN_FrameTypeRemote);
  output->fd_format = (input->edl != 0U);
  output->brs_enable = (input->brs != 0U);
  output->dlc = (uint8_t)input->length;

  /* 硬件产生的 DLC 应当合法；仍调用统一转换函数保持处理规则一致。 */
  (void)dlc_to_length(output->dlc, &length);
  output->data_len = length;

  for (byte_index = 0U; byte_index < length; byte_index++)
  {
    output->data[byte_index] = (uint8_t)(
        input->dataWord[byte_index / 4U] >> (24U - (8U * (byte_index % 4U))));
  }
}

/**
 * @brief 启动 RX MB0 的下一次中断方式接收。
 * @brief Arm the next interrupt-driven receive on RX mailbox 0.
 *
 * @return 返回 NXP FlexCAN 非阻塞接收接口的执行状态。
 */
static status_t start_receive(void)
{
   /*
    * 使用 CAN0 基地址、FlexCAN 传输句柄和接收传输描述符启动一次非阻塞接收。
    * 当 RX MB0 接收完成后，NXP 驱动会在中断中调用 canfd_callback()。
    */
    return FLEXCAN_TransferFDReceiveNonBlocking(BSP_CANFD_BASE,
                                               &s_canfd.handle,
                                               &s_canfd.rx_xfer);
}

/**
 * @brief 把接收数据放入环形缓冲区。
 * @brief Push one received frame into the software ring buffer.
 * @param frame 指向已经转换为 BSP 格式的接收报文。
 * @return 缓冲区有空间并成功写入返回 true，已满时返回 false。
 * 中断只修改 rx_write，主循环只修改 rx_read，单生产者/单消费者模型。
 */
static bool push_received_frame_from_isr(const bsp_canfd_frame_t *frame)
{
  /* Queue slot to write the incoming frame into. / 用于写入新接收帧的队列槽位。 */
  uint8_t write_index = s_canfd.rx_write;
  /* Queue slot immediately after the current write position. / 当前写入位置之后的队列槽位。 */
  uint8_t next_index = next_queue_index(write_index, BSP_CANFD_RX_SLOT_COUNT);

  if (next_index == s_canfd.rx_read)
  {
    /* 缓冲区满时丢弃最新一帧，保留已经排队等待应用处理的旧报文。 */
    return false;
  }
   /* 结构体整体赋值，把接收帧完整复制到当前写索引对应的缓冲区位置。 */
  s_canfd.rx_slots[write_index] = *frame;
   /**执行数据存储屏障。
    * 确保整帧数据已经写入 rx_slots 后，才允许更新 rx_write。
   */
  __DMB();
  s_canfd.rx_write = next_index;
  return true;
}

/** @brief Check whether the software transmit queue is empty. / 检查软件发送等待队列是否为空。 */
static bool tx_queue_empty(void)
{
  return s_canfd.tx_read == s_canfd.tx_write;
}

/**
 * @brief 硬件空闲时从 TX 软件队列取出一帧并启动中断发送。
 * @brief Start interrupt-driven transmission of the next queued frame when hardware is idle.
 *
 * 调用方必须处于 CAN 回调中断内，或者已经暂时关闭中断，避免主循环与
 * TX 完成中断同时修改 tx_busy、tx_read 和 tx_hw。
 */
static int32_t start_next_queued_transmit(void)
{
  /* TX queue slot selected for the next hardware transmission. / 下一次硬件发送选中的 TX 队列槽位。 */
  uint8_t read_index;
  /* Status returned by the NXP non-blocking send operation. / NXP 非阻塞发送接口返回的状态。 */
  status_t driver_status;

  if (s_canfd.tx_busy || tx_queue_empty())
  {
    return BSP_CANFD_OK;
  }

  read_index = s_canfd.tx_read;
  frame_to_hardware(&s_canfd.tx_slots[read_index], &s_canfd.tx_hw);
  s_canfd.tx_busy = true;
  __DMB();

  driver_status = FLEXCAN_TransferFDSendNonBlocking(BSP_CANFD_BASE,
                                                     &s_canfd.handle,
                                                     &s_canfd.tx_xfer);
  if (driver_status != kStatus_Success)
  {
    /* 启动失败的帧不再滞留队首，防止发送队列永久堵塞。 */
    s_canfd.tx_busy = false;
    s_canfd.tx_read = next_queue_index(read_index, BSP_CANFD_TX_SLOT_COUNT);
    return (driver_status == kStatus_FLEXCAN_TxBusy)
               ? -(int32_t)BSP_CANFD_ERR_BUSY
               : -(int32_t)BSP_CANFD_ERR_IO;
  }

  /* 只有硬件明确接收本次任务后，才从软件等待队列移除该帧。 */
  s_canfd.tx_read = next_queue_index(read_index, BSP_CANFD_TX_SLOT_COUNT);
  return BSP_CANFD_OK;
}

/** @brief Determine whether an error snapshot indicates Bus-Off. / 判断错误状态快照是否表示控制器进入 Bus-Off。 */
static bool error_state_is_bus_off(uint32_t error_state)
{
  return ((error_state & (uint32_t)kFLEXCAN_BusOffIntFlag) != 0U) ||
         ((error_state & CAN_ESR1_FLTCONF_MASK) == BSP_CANFD_FLTCONF_BUS_OFF);
}

/**
 * @brief NXP FlexCAN 中断传输回调。
 * @brief Handle NXP FlexCAN interrupt-driven transfer events.
 *
 *FLEXCAN_TransferFDReceiveNonBlocking() 中断传输接口
 *这个接口采用一次调用，接收一帧的传输模型
 *
 * 接收完成：复制硬件帧到裸机环形缓冲区，并立即重新挂接下一次接收。
 * 发送完成：清除 tx_busy，使同步等待或下一次异步发送可以继续。
 */
static FLEXCAN_CALLBACK(canfd_callback)
{
  (void)base;
  (void)handle;
  (void)userData;

    /**
     *判断接收MB是否已经完成一帧接收
     *status ==空闲 && result==MB0
    */
  if ((status == kStatus_FLEXCAN_RxIdle) && (result == BSP_CANFD_RX_MB_INDEX))
  {
    /* BSP-format copy of the frame received by hardware. / 硬件接收帧转换后的 BSP 格式副本。 */
    bsp_canfd_frame_t received_frame;
    /* Whether the application callback or BSP ring accepted the frame. / 标记应用回调或 BSP 环形队列是否接收该帧。 */
    bool stored;

     /* 将FLEXCAN接收的硬件帧转换为BSP层帧 */
    frame_from_hardware(&s_canfd.rx_hw, &received_frame);
    /* Rearm before copying the local frame into the task queue. */
    (void)start_receive();
     /* 把BSP层报文写入接收环形缓冲区并记录写入状态 */
    if (s_canfd.cfg.rx_callback != NULL)
    {
        stored = s_canfd.cfg.rx_callback(&received_frame, s_canfd.cfg.user_data);
    }
    else
    {
        stored = push_received_frame_from_isr(&received_frame);
    }

    if (s_canfd.cfg.cb != NULL) 
    {
      s_canfd.cfg.cb(BSP_CANFD_INSTANCE_ID,
                     stored ? BSP_CANFD_EVENT_RX_IND : BSP_CANFD_EVENT_ERROR,
                     s_canfd.cfg.user_data);
    }
  }
  /**
   *判断发送MB是否已经完成发送一帧
   *status ==空闲 && result==MB1
  */  
  else if ((status == kStatus_FLEXCAN_TxIdle) && (result == BSP_CANFD_TX_MB_INDEX))
  {
    /* Result of starting another frame from the software transmit queue. / 尝试启动软件发送队列下一帧的结果。 */
    int32_t start_result;

    /* 当前硬件帧已完成，先释放 Mailbox，再自动启动软件队列中的下一帧。 */
    s_canfd.tx_busy = false;
    /* 数据存储屏障保证主循环读取 tx_busy 时能观察到此前的状态更新。 */
    __DMB();
    start_result = start_next_queued_transmit();

    if (s_canfd.cfg.cb != NULL)
    {
      /* 调用用户回调函数，通知应用层 TX Mailbox 已经发送完成。 */
      s_canfd.cfg.cb(BSP_CANFD_INSTANCE_ID,
                     BSP_CANFD_EVENT_TX_COMPLETE,
                     s_canfd.cfg.user_data);

      if (start_result != BSP_CANFD_OK)
      {
        /* 下一帧启动失败时额外报告错误，但不在中断中执行重初始化。 */
        s_canfd.cfg.cb(BSP_CANFD_INSTANCE_ID,
                       BSP_CANFD_EVENT_ERROR,
                       s_canfd.cfg.user_data);
      }
    }
  }
  /**
   *错误事件且用户注册了回调函数
   *向用户回调函数报告 CAN FD 错误事件。
  */
  else if (status == kStatus_FLEXCAN_ErrorStatus)
  {
    /* ESR1/error flags supplied by the NXP callback for this interrupt. / NXP 回调提供的本次 ESR1/错误标志。 */
    uint32_t error_state = (uint32_t)result;

    /* 驱动随后会清除部分中断位，因此必须在回调参数仍有效时保存 ESR1。 */
    s_canfd.last_error_state |= error_state;
    s_canfd.bus_off = error_state_is_bus_off(error_state);

    if (s_canfd.cfg.cb != NULL)
    {
      s_canfd.cfg.cb(BSP_CANFD_INSTANCE_ID,
                     s_canfd.bus_off ? BSP_CANFD_EVENT_BUS_OFF
                                     : BSP_CANFD_EVENT_ERROR,
                     s_canfd.cfg.user_data);
    }
  }
  else if (s_canfd.cfg.cb != NULL)
  {
    /* 其他未归类的传输状态统一向上报告为错误事件。 */
    s_canfd.cfg.cb(BSP_CANFD_INSTANCE_ID,
                   BSP_CANFD_EVENT_ERROR,
                   s_canfd.cfg.user_data);
  }
}

/** @brief Validate the frame ID, DLC, payload size, and CAN format combination. / 校验报文 ID、DLC、数据长度及 CAN 格式组合是否合法。 */
static int32_t validate_frame(const bsp_canfd_frame_t *frame)
{
  /* Expected payload bytes derived from the frame's DLC. / 根据报文 DLC 得到的预期数据字节数。 */
  uint8_t expected_length;

  if ((frame == NULL) ||
      (frame->dlc > 15U) ||
      (frame->data_len > 64U) ||
      (frame->id > (frame->is_extended_id ? 0x1FFFFFFFU : 0x7FFU)) ||
      !dlc_to_length(frame->dlc, &expected_length) ||
      (expected_length != frame->data_len))
  {
    return -(int32_t)BSP_CANFD_ERR_INVALID_ARG;
  }

  /* Classic CAN 最大 8 字节且不能使用 BRS；CAN FD 协议不允许远程帧。 */
  if ((!frame->fd_format && ((frame->dlc > 8U) || frame->brs_enable)) ||
      (frame->fd_format && frame->is_remote_frame))
  {
    return -(int32_t)BSP_CANFD_ERR_UNSUPPORTED;
  }

  return BSP_CANFD_OK;
}
/* 调试用：保存 CAN0 关键寄存器的快照 */


/**
 * @brief 初始化指定 CAN FD 实例，并启动第一次中断方式接收。
 * @brief Initialize a CAN FD instance and arm its first interrupt-driven receive.
 *
 * @param instance_id BSP CAN 实例号；当前工程只支持 BSP_CANFD_INSTANCE_ID。
 * @param config      初始化配置，包含仲裁域位速率、数据域位速率、工作模式和回调。
 *
 * @return 初始化成功返回 BSP_CANFD_OK；失败返回对应负错误码。
 */
int32_t bsp_canfd_init(uint8_t instance_id, const bsp_canfd_config_t *config)
{
  /* NXP controller setup assembled from the BSP settings. / 根据 BSP 设置生成的 NXP 控制器配置。 */
  flexcan_config_t hardware_config;
  /* Bit timing calculated for the requested nominal and data rates. / 为请求的仲裁域和数据域速率计算的位时序。 */
  flexcan_timing_config_t timing_config;
  /* Default accept-all standard-frame filter used during startup. / 启动时使用的默认全接收标准帧过滤器。 */
  bsp_canfd_filter_config_t default_filter = {
      BSP_CANFD_RX_ID, BSP_CANFD_RX_ACCEPT_ALL_MASK, false, 0U};

  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if ((config == NULL) ||
      (config->nominal_bitrate == 0U) ||
      (config->data_bitrate == 0U) ||
      !valid_mode(config->mode))
  {
    return -(int32_t)BSP_CANFD_ERR_INVALID_ARG;
  }
  if (config->mode == BSP_CANFD_MODE_SLEEP)
  {
    return -(int32_t)BSP_CANFD_ERR_UNSUPPORTED;
  }
  if (s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_BUSY;
  }

  memset(&s_canfd, 0, sizeof(s_canfd));
  s_canfd.cfg = *config;

  /* 从 SDK 默认值开始配置，只覆盖位速率和模式。 */
  FLEXCAN_GetDefaultConfig(&hardware_config);
  hardware_config.bitRate = config->nominal_bitrate;
  hardware_config.bitRateFD = config->data_bitrate;
  hardware_config.enableLoopBack = (config->mode == BSP_CANFD_MODE_LOOPBACK);
  hardware_config.enableListenOnlyMode = (config->mode == BSP_CANFD_MODE_LISTEN_ONLY);

  /* 根据 BOARD_InitHardware() 配置后的 CAN 时钟计算更合适的时序分频参数。 */
  memset(&timing_config, 0, sizeof(timing_config));
  if (!FLEXCAN_FDCalculateImprovedTimingValues(BSP_CANFD_BASE,
                                               hardware_config.bitRate,
                                               hardware_config.bitRateFD,
                                               BSP_CANFD_CLOCK_FREQ,
                                               &timing_config))
  {
    memset(&s_canfd, 0, sizeof(s_canfd));
    return -(int32_t)BSP_CANFD_ERR_INVALID_ARG;
  }
  memcpy(&hardware_config.timingConfig, &timing_config, sizeof(timing_config));

  FLEXCAN_FDInit(BSP_CANFD_BASE,
                 &hardware_config,
                 BSP_CANFD_CLOCK_FREQ,
                 BSP_CANFD_MB_PAYLOAD_SIZE,
                 BSP_CANFD_CONTROLLER_BRS_ENABLE);
	CAN0->MCR |= CAN_MCR_SRXDIS_MASK;  /* 禁止自接收 */
	
  FLEXCAN_TransferCreateHandle(BSP_CANFD_BASE, &s_canfd.handle, canfd_callback, NULL);
  FLEXCAN_SetFDTxMbConfig(BSP_CANFD_BASE, BSP_CANFD_TX_MB_INDEX, true);

  s_canfd.rx_xfer.mbIdx = BSP_CANFD_RX_MB_INDEX;
  s_canfd.rx_xfer.framefd = &s_canfd.rx_hw;
  s_canfd.tx_xfer.mbIdx = BSP_CANFD_TX_MB_INDEX;
  s_canfd.tx_xfer.framefd = &s_canfd.tx_hw;
  s_canfd.initialized = true;

  /* 配置默认过滤器；该函数末尾还会提交第一次非阻塞接收任务。 */
  if (bsp_canfd_config_filter(instance_id, &default_filter) != BSP_CANFD_OK)
  {
    (void)bsp_canfd_deinit(instance_id);
    return -(int32_t)BSP_CANFD_ERR_IO;
  }

  return BSP_CANFD_OK;
}

/**
 * @brief CAN FD反初始化函数。
 * @brief Deinitialize the selected CAN FD controller and clear its runtime state.
 *
 * @param instance_id BSP CAN 实例号。
 *
 * @return 实例号合法时返回 BSP_CANFD_OK，否则返回实例号错误。
 */
int32_t bsp_canfd_deinit(uint8_t instance_id)
{
  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }

  if (s_canfd.initialized)
  {
    /*
     * 本工程使用 FLEXCAN_FDInit() 和 64 字节 FD Mailbox，必须调用 FD 专用
     * Abort 接口。Classic CAN Abort 会按 8 字节 Mailbox 地址布局访问 RAM，
     * 无法正确释放 FD MB，甚至可能改写相邻 FD Mailbox 的存储区。
     */
    FLEXCAN_TransferFDAbortReceive(BSP_CANFD_BASE,
                                   &s_canfd.handle,
                                   BSP_CANFD_RX_MB_INDEX);
    FLEXCAN_TransferFDAbortSend(BSP_CANFD_BASE,
                                &s_canfd.handle,
                                BSP_CANFD_TX_MB_INDEX);
    FLEXCAN_Deinit(BSP_CANFD_BASE);
  }

  memset(&s_canfd, 0, sizeof(s_canfd));
  return BSP_CANFD_OK;
}

/**
 * @brief 切换 CAN FD 工作模式。
 * @brief Change the CAN FD operating mode by reinitializing the controller.
 *
 * @param instance_id BSP CAN 实例号。
 * @param mode        目标工作模式。
 *
 * @return 切换成功返回 BSP_CANFD_OK；失败返回对应负错误码。
 *
 */
int32_t bsp_canfd_set_mode(uint8_t instance_id, bsp_canfd_mode_t mode)
{
  /* Copy of the active configuration preserved across deinitialization. / 反初始化期间保留的当前配置副本。 */
  bsp_canfd_config_t saved_config;
  /* Copy of the active receive filter preserved across reinitialization. / 重新初始化期间保留的当前接收过滤器副本。 */
  bsp_canfd_filter_config_t saved_filter;
  /* Indicates whether a filter had been configured before the mode change. / 标记模式切换前是否已配置过滤器。 */
  bool saved_filter_valid;
  /* Result of deinitializing, reinitializing, and restoring the filter. / 反初始化、重新初始化及恢复过滤器的结果。 */
  int32_t result;

  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if (!s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_NOT_INIT;
  }
  if (!valid_mode(mode))
  {
    return -(int32_t)BSP_CANFD_ERR_INVALID_ARG;
  }
  if (mode == BSP_CANFD_MODE_SLEEP)
  {
    return -(int32_t)BSP_CANFD_ERR_UNSUPPORTED;
  }
  if (s_canfd.tx_busy || !tx_queue_empty())
  {
    return -(int32_t)BSP_CANFD_ERR_BUSY;
  }
  if (mode == s_canfd.cfg.mode)
  {
    return BSP_CANFD_OK;
  }

  saved_config = s_canfd.cfg;
  saved_filter = s_canfd.active_filter;
  saved_filter_valid = s_canfd.filter_valid;
  saved_config.mode = mode;
  /* deinit 会清空运行上下文，因此需要在调用前复制配置和过滤器。 */
  result = bsp_canfd_deinit(instance_id);
  if (result == BSP_CANFD_OK)
  {
    result = bsp_canfd_init(instance_id, &saved_config);
  }
  if ((result == BSP_CANFD_OK) && saved_filter_valid)
  {
    result = bsp_canfd_config_filter(instance_id, &saved_filter);
  }
  if (result != BSP_CANFD_OK)
  {
    /* 不保留“只初始化了一半”的控制器状态。 */
    (void)bsp_canfd_deinit(instance_id);
  }
  return result;
}

/**
 * @brief 配置 RX Mailbox 接收过滤器，并重新启动一次非阻塞接收。
 * @brief Configure the RX mailbox filter and rearm non-blocking reception.
 *
 * @param instance_id  BSP CAN 实例号。
 * @param filter_config 过滤器配置，包含 ID、掩码、帧格式和 FIFO 分配。
 *
 * @return 配置并启动接收成功返回 BSP_CANFD_OK；失败返回对应负错误码。
 *
 * 当前实现使用 RX MB，不使用 Rx FIFO，因此 fifo_assignment为0。
 */
int32_t bsp_canfd_config_filter(uint8_t instance_id,
                                const bsp_canfd_filter_config_t *filter_config)
{
  /* Mailbox identifier, frame format, and type applied to RX MB0. / 应用于 RX MB0 的标识符、帧格式和类型。 */
  flexcan_rx_mb_config_t mailbox_config;
  /* Encoded global receive mask corresponding to the requested filter. / 与请求过滤器对应的全局接收掩码编码。 */
  uint32_t global_mask;
  /* Status returned while rearming the receive mailbox. / 重新挂接接收 mailbox 时返回的状态。 */
  status_t receive_status;

  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if (!s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_NOT_INIT;
  }
  if ((filter_config == NULL) ||
      (filter_config->fifo_assignment != 0U) ||
      (filter_config->filter_id >
       (filter_config->is_extended_id ? 0x1FFFFFFFU : 0x7FFU)) ||
      (filter_config->filter_mask >
       (filter_config->is_extended_id ? 0x1FFFFFFFU : 0x7FFU)))
  {
    return -(int32_t)BSP_CANFD_ERR_INVALID_ARG;
  }

  /* 修改 Mailbox 配置前停止旧接收，防止配置过程中产生半更新状态。 */
  FLEXCAN_TransferFDAbortReceive(BSP_CANFD_BASE,
                                 &s_canfd.handle,
                                 BSP_CANFD_RX_MB_INDEX);

  mailbox_config.id = filter_config->is_extended_id
                          ? FLEXCAN_ID_EXT(filter_config->filter_id)
                          : FLEXCAN_ID_STD(filter_config->filter_id);
  mailbox_config.format = filter_config->is_extended_id
                              ? kFLEXCAN_FrameFormatExtend
                              : kFLEXCAN_FrameFormatStandard;
  mailbox_config.type = kFLEXCAN_FrameTypeData;

  global_mask = filter_config->is_extended_id
                    ? FLEXCAN_RX_MB_EXT_MASK(filter_config->filter_mask, 0U, 0U)
                    : FLEXCAN_RX_MB_STD_MASK(filter_config->filter_mask, 0U, 0U);

  FLEXCAN_SetRxMbGlobalMask(BSP_CANFD_BASE, global_mask);
  FLEXCAN_SetFDRxMbConfig(BSP_CANFD_BASE,
                          BSP_CANFD_RX_MB_INDEX,
                          &mailbox_config,
                          true);

  receive_status = start_receive();
  if (receive_status != kStatus_Success)
  {
    return -(int32_t)BSP_CANFD_ERR_IO;
  }

  /* 仅在硬件配置和接收重新挂接都成功后，才更新可恢复的过滤器副本。 */
  s_canfd.active_filter = *filter_config;
  s_canfd.filter_valid = true;
  return BSP_CANFD_OK;
}

/**
 * @brief Submit a validated emergency frame ahead of queued traffic. / 校验并优先提交急停报文。
 * @param instance_id CAN controller instance. / CAN 控制器实例号。
 * @param frame Emergency command frame to transmit. / 待发送的急停命令帧。
 * @return BSP result indicating whether transmission was started. / 表示发送是否启动的 BSP 结果。
 */
int32_t bsp_canfd_send_emergency(uint8_t instance_id, const bsp_canfd_frame_t *frame)
{
  /* Saved PRIMASK used to restore the caller's prior interrupt state. / 用于恢复调用前中断状态的 PRIMASK 快照。 */
  uint32_t interrupt_state;
  /* Result of validating and starting the urgent transmission. / 校验并启动紧急发送的结果。 */
  int32_t result;
  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if (!s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_NOT_INIT;
  }
  result = validate_frame(frame);
  if (result != BSP_CANFD_OK)
  {
    return result;
  }
  if ((frame->id < 0x080U) || (frame->id > 0x0BFU) || (frame->data_len != 8U) ||
      (frame->data[0] != 0x05U))
  {
    return -(int32_t)BSP_CANFD_ERR_INVALID_ARG;
  }
  interrupt_state = __get_PRIMASK();
  __disable_irq();
  /* 已在总线上完成的帧不能撤回；清除所有尚未完成的旧命令，避免急停后再发送。 */
  FLEXCAN_TransferFDAbortSend(BSP_CANFD_BASE, &s_canfd.handle, BSP_CANFD_TX_MB_INDEX);
  FLEXCAN_ClearMbStatusFlags(BSP_CANFD_BASE, ((uint64_t)1U << BSP_CANFD_TX_MB_INDEX));
  s_canfd.tx_busy = false;
  s_canfd.tx_read = 0U;
  s_canfd.tx_write = 1U;
  s_canfd.tx_slots[0] = *frame;
  __DMB();
  result = start_next_queued_transmit();
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }
  return result;
}

/** @brief Queue a validated frame for asynchronous CAN FD transmission. / 将通过校验的报文加入 CAN FD 异步发送流程。 */
int32_t bsp_canfd_send_async(uint8_t instance_id, const bsp_canfd_frame_t *frame)
{
  /* Current software queue insertion slot. / 软件队列当前写入槽位。 */
  uint8_t write_index;
  /* Next insertion slot used to detect a full ring buffer. / 用于判断环形队列已满的下一写入槽位。 */
  uint8_t next_index;
  /* Caller interrupt mask saved across the short queue critical section. / 短暂队列临界区期间保存的调用方中断屏蔽状态。 */
  uint32_t interrupt_state;
  /* Result from validating the frame and starting the queued transmission. / 报文校验及启动排队发送的结果。 */
  int32_t result;

  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if (!s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_NOT_INIT;
  }

  result = validate_frame(frame);
  if (result != BSP_CANFD_OK)
  {
    return result;
  }
  /*
   * 主循环入队与 TX 完成中断出队会同时访问 TX 索引。
   * 临界区只包含一次结构体复制和一次非阻塞启动，不在关中断期间等待硬件。
   */
  interrupt_state = __get_PRIMASK();
  __disable_irq();

  write_index = s_canfd.tx_write;
  next_index = next_queue_index(write_index, BSP_CANFD_TX_SLOT_COUNT);
  if (next_index == s_canfd.tx_read)
  {
    if (interrupt_state == 0U)
    {
      __enable_irq();
    }
    return -(int32_t)BSP_CANFD_ERR_FULL;
  }

  s_canfd.tx_slots[write_index] = *frame;
  __DMB();
  s_canfd.tx_write = next_index;
  /* Mailbox 空闲时立即取出队首；忙时由发送完成中断自动启动。 */
  result = start_next_queued_transmit();

  if (interrupt_state == 0U)
  {
    __enable_irq();
  }
  return result;
}

/**
 * @brief 从软件环形缓冲区非阻塞取出一帧已接收报文。
 * @brief Retrieve one received frame from the software ring without waiting.
 *
 * @param instance_id BSP CAN 实例号。
 * @param frame       输出报文地址，成功时写入一帧完整 BSP 报文。
 *
 * @return 取帧成功返回 BSP_CANFD_OK；队列为空或参数错误时返回负错误码。
 *
 * 本函数不会等待下一帧到达。队列为空时立即返回 BSP_CANFD_ERR_EMPTY。
 */
int32_t bsp_canfd_receive_async(uint8_t instance_id, bsp_canfd_frame_t *frame)
{
  /* Queue slot currently selected for application consumption. / 当前供应用读取的队列槽位。 */
  uint8_t read_index;

  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if (!s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_NOT_INIT;
  }
  if (frame == NULL)
  {
    return -(int32_t)BSP_CANFD_ERR_INVALID_ARG;
  }

  read_index = s_canfd.rx_read;
  if (read_index == s_canfd.rx_write)
  {
    return -(int32_t)BSP_CANFD_ERR_EMPTY;
  }

  *frame = s_canfd.rx_slots[read_index];
  __DMB();
  s_canfd.rx_read = next_queue_index(read_index, BSP_CANFD_RX_SLOT_COUNT);
  return BSP_CANFD_OK;
}

/**
 * @brief 以同步阻塞方式发送一帧 CAN/CAN FD 报文。
 * @brief Send one CAN/CAN FD frame synchronously with a bounded wait.
 *
 * @param instance_id BSP CAN 实例号。
 * @param frame       指向待发送 BSP 报文的只读指针。
 * @param timeout_ms  总等待上限，0 表示不等待，BSP_CANFD_TIMEOUT_FOREVER 表示永久等待。
 *
 * @return 发送完成返回 BSP_CANFD_OK；忙、超时或提交失败时返回对应负错误码。
 *
 * 底层仍使用中断发送。本函数先等待已有异步队列全部发送完，再提交本帧，
 * 因而不会把“前一帧完成”误判为“本同步帧完成”。整个过程共用 timeout_ms。
 */
int32_t bsp_canfd_send_sync(uint8_t instance_id,
                            const bsp_canfd_frame_t *frame,
                            uint32_t timeout_ms)
{
  /* Remaining wait budget; the forever sentinel is never decremented. / 剩余等待预算；永久等待标记不会递减。 */
  uint32_t remaining_ms = timeout_ms;
  /* Status from submitting the requested frame to asynchronous transmission. / 将请求帧提交到异步发送流程的状态。 */
  int32_t result;

  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if (!s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_NOT_INIT;
  }

  /* 等待已有硬件发送和软件等待队列全部结束。 */
  while (s_canfd.tx_busy || !tx_queue_empty())
  {
    if (remaining_ms == 0U)
    {
      return (timeout_ms == 0U)
                 ? -(int32_t)BSP_CANFD_ERR_BUSY
                 : -(int32_t)BSP_CANFD_ERR_TIMEOUT;
    }
    if (remaining_ms != BSP_CANFD_TIMEOUT_FOREVER)
    {
      remaining_ms--;
    }
    wait_one_millisecond();
  }

  result = bsp_canfd_send_async(instance_id, frame);
  if (result != BSP_CANFD_OK)
  {
    return result;
  }

  /* CAN 中断发送完成后会把 tx_busy 清零。 */
  while (s_canfd.tx_busy)
  {
    if (remaining_ms == 0U)
    {
      FLEXCAN_TransferFDAbortSend(BSP_CANFD_BASE,
                                  &s_canfd.handle,
                                  BSP_CANFD_TX_MB_INDEX);
      s_canfd.tx_busy = false;
      return -(int32_t)BSP_CANFD_ERR_TIMEOUT;
    }
    if (remaining_ms != BSP_CANFD_TIMEOUT_FOREVER)
    {
      remaining_ms--;
    }
    wait_one_millisecond();
  }

  return BSP_CANFD_OK;
}

/**
 * @brief 以同步阻塞方式等待并取出一帧 CAN/CAN FD 报文。
 * @brief Wait synchronously for and retrieve one received CAN/CAN FD frame.
 *
 * @param instance_id BSP CAN 实例号。
 * @param frame       输出报文地址。
 * @param timeout_ms  等待上限，0 表示只检查一次，BSP_CANFD_TIMEOUT_FOREVER 表示永久等待。
 *
 * @return 取得报文返回 BSP_CANFD_OK；队列空、超时或参数错误时返回负错误码。
 *
 */
int32_t bsp_canfd_receive_sync(uint8_t instance_id,
                               bsp_canfd_frame_t *frame,
                               uint32_t timeout_ms)
{
  /* Remaining receive wait budget; the forever sentinel is not decremented. / 剩余接收等待预算；永久等待标记不会递减。 */
  uint32_t remaining_ms = timeout_ms;
  /* Result of each non-blocking receive attempt. / 每次非阻塞接收尝试的结果。 */
  int32_t result;

  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if (!s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_NOT_INIT;
  }
  if (frame == NULL)
  {
    return -(int32_t)BSP_CANFD_ERR_INVALID_ARG;
  }

  for (;;)
  {
    result = bsp_canfd_receive_async(instance_id, frame);
    if (result == BSP_CANFD_OK)
    {
      return BSP_CANFD_OK;
    }
    if (result != -(int32_t)BSP_CANFD_ERR_EMPTY)
    {
      return result;
    }
    if (remaining_ms == 0U)
    {
      return (timeout_ms == 0U)
                 ? -(int32_t)BSP_CANFD_ERR_EMPTY
                 : -(int32_t)BSP_CANFD_ERR_TIMEOUT;
    }
    if (remaining_ms != BSP_CANFD_TIMEOUT_FOREVER)
    {
      remaining_ms--;
    }
    wait_one_millisecond();
  }
}

/**
 * @brief 读取 FlexCAN 外设当前状态标志。
 * @brief Read the current FlexCAN hardware status flags and saved error snapshot.
 *
 * @param instance_id BSP CAN 实例号。
 *
 * @return 实例有效且已初始化时返回 NXP FlexCAN 状态标志位；否则返回 0。
 *
 * 返回值是位掩码，可能同时包含多个状态。
 * FlexCAN 状态标志逐位判断，不能把非零值简单等同于某一种固定错误。
 */
uint32_t bsp_canfd_get_error_state(uint8_t instance_id)
{
  /* Current peripheral flags merged with the saved interrupt error flags. / 与已保存中断错误标志合并的当前外设状态。 */
  uint32_t current_state;

  if (!valid_instance(instance_id) || !s_canfd.initialized)
  {
    return 0U;
  }

  current_state = (uint32_t)FLEXCAN_GetStatusFlags(BSP_CANFD_BASE);
  return s_canfd.last_error_state | current_state;
}

/** @brief Check whether both hardware and software transmit queues are idle. / 检查硬件和软件发送队列是否都空闲。 */
bool bsp_canfd_is_tx_idle(uint8_t instance_id)
{
  return valid_instance(instance_id) && s_canfd.initialized &&
         !s_canfd.tx_busy && tx_queue_empty();
}

/**
 * @brief 通过重新初始化 FlexCAN 外设执行 Bus-Off 恢复。
 * @brief Recover from Bus-Off by reinitializing the FlexCAN peripheral.
 *
 * @param instance_id BSP CAN 实例号。
 *
 * @return 恢复成功返回 BSP_CANFD_OK；失败返回对应负错误码。
 *
 * 保存原初始化参数，关闭并重新初始化整个 CAN FD 外设。
 * 建位时序、Mailbox、默认过滤器及第一次接收任务。
 */
int32_t bsp_canfd_recover_bus_off(uint8_t instance_id)
{
  /* Configuration snapshot retained while the controller is restarted. / 控制器重启期间保留的配置快照。 */
  bsp_canfd_config_t saved_config;
  /* Receive filter snapshot restored after controller initialization. / 控制器初始化后恢复的接收过滤器快照。 */
  bsp_canfd_filter_config_t saved_filter;
  /* Indicates whether the saved filter should be restored. / 标记是否需要恢复保存的过滤器。 */
  bool saved_filter_valid;
  /* Result of the recovery sequence and filter restoration. / 恢复流程及过滤器恢复结果。 */
  int32_t result;

  if (!valid_instance(instance_id))
  {
    return -(int32_t)BSP_CANFD_ERR_INSTANCE;
  }
  if (!s_canfd.initialized)
  {
    return -(int32_t)BSP_CANFD_ERR_NOT_INIT;
  }
  /*
   * Bus-Off 时当前发送可能永远无法产生完成中断，因此这里不能因 tx_busy
   * 返回 BUSY。deinit 会主动中止硬件传输并清空所有软件队列。
   */
  saved_config = s_canfd.cfg;
  saved_filter = s_canfd.active_filter;
  saved_filter_valid = s_canfd.filter_valid;
  result = bsp_canfd_deinit(instance_id);
  if (result == BSP_CANFD_OK)
  {
    result = bsp_canfd_init(instance_id, &saved_config);
  }
  if ((result == BSP_CANFD_OK) && saved_filter_valid)
  {
    result = bsp_canfd_config_filter(instance_id, &saved_filter);
  }
  if (result != BSP_CANFD_OK)
  {
    (void)bsp_canfd_deinit(instance_id);
  }
  return result;
}
