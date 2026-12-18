/*============================================================================
 * File: BSP/Drivers/SPI/Inc/bsp_spi.h
 * Description: This file implements the SPI peripheral driver and communication data transfer routines.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdint.h>

/**
 * @file bsp_spi.h
 * @brief MCXA175 LPSPI1主机同步及异步传输BSP。
 *
 * 当前BSP主要面向编码器读取：
 *
 * - 固定使用LPSPI1主机；
 * - 固定使用SPI Mode 0；
 * - 固定使用8位数据宽度；
 * - 固定使用MSB First；
 * - 固定使用PCS0低电平有效；
 * - 主要使用中断驱动的异步传输；
 * - 保留同步阻塞接口作为备用。
 *
 * 读取两个字节时，可以将tx_data设置为NULL。LPSPI主机将自动
 * 发送bsp_spi_cfg.h中配置的Dummy字节，同时产生SCK并接收两个字节。
 *
 * @note 异步接口返回成功只表示传输已经启动，不表示传输已经完成。
 * @note 异步传输完成后，BSP通过回调函数通知应用层。
 * @note 回调函数运行在LPSPI1中断上下文中，执行状态记录。
 */

/** @brief SPI操作成功。 */
#define BSP_SPI_OK (0)

/**
 * @brief SPI BSP错误码。
 *
 * 所有接口成功时返回BSP_SPI_OK；失败时返回对应枚举值的负数。
 */
typedef enum
{
  BSP_SPI_ERR_PARAM = 1,    /**< 指针、长度、回调或固定配置不合法。 */
  BSP_SPI_ERR_NOT_INIT = 2, /**< SPI BSP尚未完成初始化。 */
  BSP_SPI_ERR_DRIVER = 3,   /**< NXP LPSPI底层驱动执行失败。 */
  BSP_SPI_ERR_BUSY = 4      /**< LPSPI1当前存在未完成的传输。 */
} bsp_spi_error_t;

/**
 * @brief SPI asynchronous transfer completion callback type. / SPI 异步传输完成回调函数类型。
 *
 *
 * @param result 本次传输结果：
 *               - BSP_SPI_OK表示传输完成；
 *               - 负数表示传输发生错误。
 * @param user_data 调用bsp_spi_transfer_async()时传入的用户参数，
 *                  允许为NULL。
 *
 * @note 回调函数处于中断上下文中，建议只完成以下操作：
 */
typedef void (*bsp_spi_callback_t)(int32_t result,
                                   void *user_data);

/**
 * @brief Initialize the LPSPI1 master and asynchronous transfer handle. / 初始化 LPSPI1 主机和异步传输句柄。
 *
 * BSP将按照bsp_spi_cfg.h中的固定配置完成：
 *
 * - 初始化LPSPI1主机；
 * - 设置通信速率；
 * - 设置SPI Mode 0；
 * - 设置8位数据宽度；
 * - 设置MSB First；
 * - 设置PCS0低电平有效；
 * - 设置只读传输使用的Dummy字节；
 * - 创建NXP LPSPI异步传输Handle；
 * - 注册BSP内部完成回调。
 *
 * 重复调用本函数时，如果SPI已经初始化，则直接返回成功，不重复修改
 * 外设寄存器和异步Handle。
 *
 * @retval BSP_SPI_OK 初始化成功或此前已经初始化。
 * @retval -BSP_SPI_ERR_PARAM SPI输入时钟或固定配置不合法。
 * @retval -BSP_SPI_ERR_DRIVER LPSPI1初始化后未进入预期硬件状态。
 */
int32_t bsp_spi_init(void);

/**
 * @brief Deinitialize LPSPI1 when no transfer is active. / 无传输进行时反初始化 LPSPI1。
 *
 * 当前存在同步或异步传输时，本函数不会强制关闭LPSPI1，而是返回Busy
 * 错误。异步传输可等待完成回调，或者先调用bsp_spi_abort()中止。
 *
 * @retval BSP_SPI_OK 反初始化成功。
 * @retval -BSP_SPI_ERR_NOT_INIT SPI BSP尚未初始化。
 * @retval -BSP_SPI_ERR_BUSY 当前仍存在未完成的传输。
 */
int32_t bsp_spi_deinit(void);

/**
 * @brief Perform one synchronous blocking SPI transfer. / 执行一次同步阻塞 SPI 传输。
 *
 * 本接口作为备用接口保留。函数会等待全部发送、接收、最后一个SCK和
 * PCS0释放完成后才返回。
 *
 * 参数组合：
 *
 * - tx_data非NULL、rx_data为NULL：只发送；
 * - tx_data为NULL、rx_data非NULL：发送Dummy字节并接收；
 * - tx_data和rx_data均非NULL：全双工发送和接收；
 * - tx_data和rx_data均为NULL：参数错误。
 *
 * @param tx_data 发送缓冲区；只读取编码器时允许为NULL。
 * @param rx_data 接收缓冲区；只发送时允许为NULL。
 * @param length 传输字节数，必须大于0。
 *
 * @retval BSP_SPI_OK 传输成功。
 * @retval -BSP_SPI_ERR_PARAM 参数不合法。
 * @retval -BSP_SPI_ERR_NOT_INIT SPI BSP尚未初始化。
 * @retval -BSP_SPI_ERR_BUSY 当前存在未完成的异步传输。
 * @retval -BSP_SPI_ERR_DRIVER LPSPI底层传输失败。
 *
 * @note tx_data和rx_data同时非NULL时，二者不能指向同一缓冲区。
 */
int32_t bsp_spi_transfer(const uint8_t *tx_data,
                         uint8_t *rx_data,
                         uint32_t length);

/**
 * @brief Start one interrupt-driven non-blocking SPI transfer. / 启动一次中断驱动的非阻塞 SPI 传输。
 *
 * 本函数完成参数和Busy检查后，调用NXP底层非阻塞接口启动LPSPI1传输，
 * 然后立即返回。后续数据由LPSPI1中断继续发送和接收，全部完成后调用
 * callback。
 *
 * 每次调用表示一次完整SPI事务：
 *
 * - PCS0在第一个字节前拉低；
 * - 多字节传输期间PCS0保持低电平；
 * - 最后一个字节完成后PCS0释放。
 *
 * 参数组合：
 *
 * - tx_data非NULL、rx_data为NULL：异步只发送；
 * - tx_data为NULL、rx_data非NULL：发送Dummy字节并异步接收；
 * - tx_data和rx_data均非NULL：异步全双工发送和接收；
 * - tx_data和rx_data均为NULL：参数错误。
 *
 *
 * @param tx_data 发送缓冲区；只读取编码器时允许为NULL。
 * @param rx_data 接收缓冲区；只发送时允许为NULL。
 * @param length 传输字节数，编码器读取时通常为2。
 * @param callback 完成回调，不能为空。
 * @param user_data 回调的用户参数，允许为NULL。
 *
 * @retval BSP_SPI_OK 异步传输成功启动。
 * @retval -BSP_SPI_ERR_PARAM 参数或回调不合法。
 * @retval -BSP_SPI_ERR_NOT_INIT SPI BSP尚未初始化。
 * @retval -BSP_SPI_ERR_BUSY 上一笔传输尚未完成。
 * @retval -BSP_SPI_ERR_DRIVER NXP异步传输启动失败。
 *
 * @note BSP_SPI_OK只表示传输已经启动，实际结果以callback为准。
 * @note tx_data和rx_data同时非NULL时，二者不能指向同一缓冲区。
 * @note tx_data和rx_data必须保持有效，直到完成回调被调用。
 * @note 不允许使用函数退出后就失效的局部数组作为异步缓冲区。
 */
int32_t bsp_spi_transfer_async(const uint8_t *tx_data,
                               uint8_t *rx_data,
                               uint32_t length,
                               bsp_spi_callback_t callback,
                               void *user_data);

/**
 * @brief Abort the active asynchronous SPI transfer. / 中止当前异步 SPI 传输。
 *
 * 当前存在异步传输时，本函数停止LPSPI中断传输，清理BSP Busy状态和
 * 保存的用户回调信息。由于NXP Abort接口会复位LPSPI寄存器，本函数
 * 自动重新初始化LPSPI1，使下一笔传输可以直接启动。
 *
 * @retval BSP_SPI_OK 中止并恢复成功，或者当前本来就处于空闲状态。
 * @retval -BSP_SPI_ERR_NOT_INIT SPI BSP尚未初始化。
 * @retval -BSP_SPI_ERR_BUSY 当前Busy来自同步阻塞接口，不能由本接口中止。
 * @retval -BSP_SPI_ERR_PARAM 中止后的固定配置或输入时钟不合法。
 * @retval -BSP_SPI_ERR_DRIVER 中止后的LPSPI1重新初始化失败。
 *
 * @note 本接口只用于中止异步传输，不用于打断正在执行的阻塞接口。
 */
int32_t bsp_spi_abort(void);

#endif /* BSP_SPI_H */
