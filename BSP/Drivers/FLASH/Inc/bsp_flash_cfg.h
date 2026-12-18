/*============================================================================
 * File: BSP/Drivers/FLASH/Inc/bsp_flash_cfg.h
 * Description: This file provides flash read/write/erase driver functions and flash protection logic.
 * Description (Chinese): 该文件提供 Flash 读写、擦除操作和相关驱动逻辑。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_FLASH_CFG_H
#define BSP_FLASH_CFG_H
#include <stdint.h>
#include <stdbool.h>

/* 主控 App 只能写 Update 和两个升级记录扇区；Bootloader 可额外写 App。
 * 0x00000000~0x0000FFFF 的 Bootloader 与末端保留区均不可擦写。
 */
#if defined(BOOTLOADER_BUILD)
#define BSP_FLASH_WRITE_REGION_START 0x00010000UL
#define BSP_FLASH_WRITE_REGION_SIZE 0x00064000UL
#else
#define BSP_FLASH_WRITE_REGION_START 0x00040000UL
#define BSP_FLASH_WRITE_REGION_SIZE 0x00034000UL
#endif
#endif