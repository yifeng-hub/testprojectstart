/*============================================================================
 * File: BSP/Drivers/FLASH/Inc/bsp_flash.h
 * Description: This file provides flash read/write/erase driver functions and flash protection logic.
 * Description (Chinese): 该文件提供 Flash 读写、擦除操作和相关驱动逻辑。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include <stdint.h>

/**
 * @file bsp_flash.h
 * @brief MCXA175内部程序Flash基础接口。
 *
 * 向上层提供初始化、擦除、写入和读取四项基础功能。
 * 地址范围、操作粒度和程序区保护均由BSP内部检查。
 *
 * @note MCXA175为单Bank Flash，擦除和写入均为同步阻塞操作。
 * @note 擦除和写入期间会暂时关闭全局中断，禁止在中断函数中调用。
 * @note 数据手册给出的单个8KB扇区擦除最长时间为22ms。
 */

/** @brief Flash操作成功。 */
#define BSP_FLASH_OK (0)

/** @brief Flash擦除后的默认字节值。 */
#define BSP_FLASH_ERASED_VALUE (0xFFU)

/** @brief MCXA175最小擦除单位，单位为字节。 */
#define BSP_FLASH_ERASE_SIZE (8192U)

/** @brief MCXA175最小写入单位，单位为字节。 */
#define BSP_FLASH_WRITE_SIZE (16U)

/** @brief Flash BSP简化错误码，接口失败时返回对应枚举值的负数。 */
typedef enum
{
  BSP_FLASH_ERR_PARAM = 1,    /**< 空指针、零长度、越界、未对齐或保护区错误。 */
  BSP_FLASH_ERR_NOT_INIT = 2, /**< Flash BSP尚未初始化。 */
  BSP_FLASH_ERR_DRIVER = 3    /**< NXP ROM Flash驱动执行失败。 */
} bsp_flash_error_t;

/**
 * @brief Initialize the MCXA175 internal flash driver. / 初始化 MCXA175 内部 Flash 驱动。
 *
 * 该函数通过芯片ROM 查询的Flash的只读信息。
 * 并检查BSP配置的允许写入区域是否合法。重复调用时直接返回成功。
 *
 * @retval BSP_FLASH_OK 初始化成功。
 * @retval -BSP_FLASH_ERR_PARAM Flash参数或允许写入区域配置不合法。
 * @retval -BSP_FLASH_ERR_DRIVER ROM Flash驱动初始化或属性查询失败。
 */
int32_t bsp_flash_init(void);

/**
 * @brief Erase complete flash sectors in the requested range. / 擦除指定范围内的完整 Flash 扇区。
 *
 * @param address Start address, aligned to BSP_FLASH_ERASE_SIZE. / 擦除起始地址，必须按 BSP_FLASH_ERASE_SIZE 对齐。
 * @param length  Erase length, a multiple of BSP_FLASH_ERASE_SIZE. / 擦除长度，必须为 BSP_FLASH_ERASE_SIZE 的整数倍。
 *
 */
int32_t bsp_flash_erase(uint32_t address, uint32_t length);

/**
 * @brief Program data into an already-erased internal flash range. / 向已擦除的内部 Flash 区域写入数据。
 *
 * @param address 写入起始地址，必须按BSP_FLASH_WRITE_SIZE对齐。
 * @param data    待写入数据缓冲区。
 * @param length  写入长度，必须是BSP_FLASH_WRITE_SIZE的整数倍。
 *
 * @note 本接口不会自动擦除Flash，调用应先擦除目标扇区。
 */
int32_t bsp_flash_write(uint32_t address,
                        const uint8_t *data,
                        uint32_t length);

/**
 * @brief Read the requested number of bytes from internal flash. / 从内部 Flash 读取指定长度的数据。
 *
 * @param address 读取起始地址。
 * @param data    用于保存读取数据的缓冲区。
 * @param length  读取长度，单位为字节，不要求对齐。
 */
int32_t bsp_flash_read(uint32_t address,
                       uint8_t *data,
                       uint32_t length);

#endif /* BSP_FLASH_H */
