/*============================================================================
 * File: BSP/Drivers/FLASH/Src/bsp_flash.c
 * Description: This file provides flash read/write/erase driver functions and flash protection logic.
 * Description (Chinese): 该文件提供 Flash 读写、擦除操作和相关驱动逻辑。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "bsp_flash.h"

#include <stdbool.h>
#include <stddef.h>

#include "bsp_flash_cfg.h"
#include "fsl_common.h"
#include "fsl_romapi.h"

/**
 * @file bsp_flash.c
 * @brief MCXA175内部程序Flash基础接口实现。
 */

/** @brief NXP ROM Flash驱动使用的运行时配置结构。 */
static flash_config_t s_flash_config;

/** @brief ROM驱动查询到的程序Flash起始地址。 */
static uint32_t s_flash_base_address;

/** @brief ROM驱动查询到的程序Flash可访问总容量。 */
static uint32_t s_flash_total_size;

/** @brief ROM驱动查询到的最小扇区擦除大小。 */
static uint32_t s_flash_sector_size;

/** @brief ROM驱动查询到的Page编程大小。 */
static uint32_t s_flash_page_size;

/** @brief true表示Flash BSP已经初始化成功。 */
static bool s_flash_initialized;

/**
 * @brief 安全计算地址区间的右边界。
 */
/** @brief Safely calculate the exclusive end of an address range. / 安全计算地址范围的右开边界。 */
static bool calculate_range_end(uint32_t address,
                                uint32_t length,
                                uint32_t *range_end)
{
  /* 空输出指针和零长度都不是有效地址区间。 */
  if ((range_end == NULL) || (length == 0U))
  {
    return false;
  }

  /* 防止address与length相加后发生32位无符号溢出。 */
  if (address > (UINT32_MAX - length))
  {
    return false;
  }

  /* 使用左闭右开区间，右边界指向最后一个有效字节之后。 */
  *range_end = address + length;

  return true;
}

/** @brief Check whether an address range is wholly inside physical program flash. / 检查地址范围是否完全位于程序 Flash 物理范围内。 */
static bool flash_range_is_valid(uint32_t address, uint32_t length)
{
  /* Exclusive end address of the requested range. / 请求地址范围的右开边界。 */
  uint32_t range_end;
  /* Exclusive end address of the physical program-flash region. / 程序 Flash 物理区域的右开边界。 */
  uint32_t flash_end;

  /* 目标区间必须能够安全计算右边界。 */
  if (!calculate_range_end(address, length, &range_end))
  {
    return false;
  }

  /* Flash起始地址和总容量相加时也必须避免溢出。 */
  if (s_flash_base_address > (UINT32_MAX - s_flash_total_size))
  {
    return false;
  }

  /* 计算程序Flash物理区域的右边界。 */
  flash_end = s_flash_base_address + s_flash_total_size;

  /* 目标起点和终点都必须处于程序Flash范围内。 */
  if ((address < s_flash_base_address) || (range_end > flash_end))
  {
    return false;
  }

  return true;
}

/**
 * @brief Check whether an address range lies inside the BSP write-allowed region. / 检查地址范围是否位于 BSP 允许擦写的区域内。
 */
static bool write_range_is_allowed(uint32_t address, uint32_t length)
{
  /* Exclusive end address of the requested write range. / 请求写入范围的右开边界。 */
  uint32_t range_end;
  /* Exclusive end address of the configured allowed region. / 配置允许区域的右开边界。 */
  uint32_t allowed_end;

  /* 调用参数必须能够安全计算右边界。 */
  if (!calculate_range_end(address, length, &range_end))
  {
    return false;
  }

  /* 防止错误配置导致允许写入区右边界发生溢出。 */
  if (BSP_FLASH_WRITE_REGION_START >
      (UINT32_MAX - BSP_FLASH_WRITE_REGION_SIZE))
  {
    return false;
  }

  /* 计算允许写入区域的右边界。 */
  allowed_end = BSP_FLASH_WRITE_REGION_START +
                BSP_FLASH_WRITE_REGION_SIZE;

  /* 目标范围必须完全包含在允许写入区域中。 */
  if ((address < BSP_FLASH_WRITE_REGION_START) ||
      (range_end > allowed_end))
  {
    return false;
  }

  return true;
}

/**
 * @brief Flush the flash instruction and data speculation buffers. / 刷新 Flash 指令和数据推测读取缓冲。
 *
 * NXP官方MCXA mflash驱动在擦除和编程后执行相同处理，避免CPU继续
 * 使用擦写前已经推测读取的旧Flash内容。
 */
static void clear_flash_speculation_buffer(void)
{
  /* ECC错误检测正常启用时才刷新Flash推测读取配置。 */
  if (((SYSCON->NVM_CTRL &
        SYSCON_NVM_CTRL_DIS_MBECC_ERR_INST_MASK) == 0U) &&
      ((SYSCON->NVM_CTRL &
        SYSCON_NVM_CTRL_DIS_MBECC_ERR_DATA_MASK) == 0U))
  {
    /* 通过关闭再开启指令推测读取完成指令缓冲刷新。 */
    if ((SYSCON->NVM_CTRL &
         SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK) == 0U)
    {
      SYSCON->NVM_CTRL |= SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK;
      SYSCON->NVM_CTRL &= ~SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK;
    }

    /* 通过关闭再开启数据推测读取完成数据缓冲刷新。 */
    if ((SYSCON->NVM_CTRL &
         SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK) == 0U)
    {
      SYSCON->NVM_CTRL |= SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK;
      SYSCON->NVM_CTRL &= ~SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK;
    }
  }
}

/** @brief Initialize the ROM flash driver and validate the writable region. / 初始化 ROM Flash 驱动并校验允许写入区域。 */
int32_t bsp_flash_init(void)
{
  /* Status returned by ROM flash initialization and property queries. / ROM Flash 初始化及属性查询返回的状态。 */
  status_t status;

  /* 重复初始化时不再调用ROM驱动，直接返回成功。 */
  if (s_flash_initialized)
  {
    return BSP_FLASH_OK;
  }

  /* 初始化芯片ROM中的Flash驱动运行配置。 */
  status = FLASH_Init(&s_flash_config);

  if (status != kStatus_Success)
  {
    return -(int32_t)BSP_FLASH_ERR_DRIVER;
  }

  /* 查询当前器件的程序Flash起始地址。 */
  status = FLASH_GetProperty(&s_flash_config,
                             kFLASH_PropertyPflashBlockBaseAddr,
                             &s_flash_base_address);

  if (status != kStatus_Success)
  {
    return -(int32_t)BSP_FLASH_ERR_DRIVER;
  }

  /* 查询当前器件普通程序Flash的可访问总容量。 */
  status = FLASH_GetProperty(&s_flash_config,
                             kFLASH_PropertyPflashTotalSize,
                             &s_flash_total_size);

  if (status != kStatus_Success)
  {
    return -(int32_t)BSP_FLASH_ERR_DRIVER;
  }

  /* 查询当前器件的最小扇区擦除大小。 */
  status = FLASH_GetProperty(&s_flash_config,
                             kFLASH_PropertyPflashSectorSize,
                             &s_flash_sector_size);

  if (status != kStatus_Success)
  {
    return -(int32_t)BSP_FLASH_ERR_DRIVER;
  }

  /* 查询当前器件的Page编程大小。 */
  status = FLASH_GetProperty(&s_flash_config,
                             kFLASH_PropertyPflashPageSize,
                             &s_flash_page_size);

  if (status != kStatus_Success)
  {
    return -(int32_t)BSP_FLASH_ERR_DRIVER;
  }

  /* 检查ROM返回的关键参数是否符合当前MCXA175配置。 */
  if ((s_flash_total_size == 0U) ||
      (s_flash_sector_size != BSP_FLASH_ERASE_SIZE) ||
      (s_flash_page_size != 128U) ||
      ((s_flash_page_size % BSP_FLASH_WRITE_SIZE) != 0U))
  {
    return -(int32_t)BSP_FLASH_ERR_PARAM;
  }

  /* 允许写入区域必须按实际扇区大小对齐。 */
  if (((BSP_FLASH_WRITE_REGION_START % s_flash_sector_size) != 0U) ||
      ((BSP_FLASH_WRITE_REGION_SIZE % s_flash_sector_size) != 0U))
  {
    return -(int32_t)BSP_FLASH_ERR_PARAM;
  }

  /* 允许写入区域必须完全位于ROM报告的程序Flash范围内。 */
  if (!flash_range_is_valid(BSP_FLASH_WRITE_REGION_START,
                            BSP_FLASH_WRITE_REGION_SIZE))
  {
    return -(int32_t)BSP_FLASH_ERR_PARAM;
  }

  /* 所有初始化和配置检查通过后才设置初始化标志。 */
  s_flash_initialized = true;

  return BSP_FLASH_OK;
}

/**
 * @brief Erase complete sectors within the allowed flash region. / 擦除允许 Flash 区域中的完整扇区。
 * @param address Start address of the erase range. / 擦除范围起始地址。
 * @param length Number of bytes to erase. / 擦除字节数。
 */
int32_t bsp_flash_erase(uint32_t address, uint32_t length)
{
  /* Status returned by the ROM erase operation. / ROM 擦除操作返回的状态。 */
  status_t status;
  /* Byte offset of the current sector within the requested range. / 当前扇区在请求范围内的字节偏移量。 */
  uint32_t offset;
  /* Saved global interrupt mask restored after each flash operation. / Flash 操作完成后恢复的全局中断屏蔽状态。 */
  uint32_t interrupt_mask;

  /* 擦除接口必须在初始化成功后调用。 */
  if (!s_flash_initialized)
  {
    return -(int32_t)BSP_FLASH_ERR_NOT_INIT;
  }

  /* 地址范围、扇区对齐和允许写入区域必须同时满足要求。 */
  if (!flash_range_is_valid(address, length) ||
      ((address % s_flash_sector_size) != 0U) ||
      ((length % s_flash_sector_size) != 0U) ||
      !write_range_is_allowed(address, length))
  {
    return -(int32_t)BSP_FLASH_ERR_PARAM;
  }

  /* 按完整扇区逐个执行ROM擦除命令。 */
  for (offset = 0U; offset < length;
       offset += s_flash_sector_size)
  {
    /* 保存原中断状态并关闭中断，避免Flash忙时执行中断代码。 */
    interrupt_mask = DisableGlobalIRQ();

    /* ROM驱动位于芯片ROM中，可以在程序Flash忙时执行。 */
    status = FLASH_EraseSector(&s_flash_config,
                               address + offset,
                               s_flash_sector_size,
                               kFLASH_ApiEraseKey);

    /* 擦除结束后刷新CPU可能缓存的旧Flash内容。 */
    clear_flash_speculation_buffer();

    /* 恢复进入擦除操作前的全局中断状态。 */
    EnableGlobalIRQ(interrupt_mask);

    if (status != kStatus_Success)
    {
      return -(int32_t)BSP_FLASH_ERR_DRIVER;
    }
  }

  return BSP_FLASH_OK;
}

/**
 * @brief Program aligned data into the allowed flash region. / 向允许的 Flash 区域写入对齐数据。
 * @param address Start address of the write. / 写入起始地址。
 * @param data Source bytes to program. / 待写入的源数据。
 * @param length Number of bytes to program. / 写入字节数。
 */
int32_t bsp_flash_write(uint32_t address,
                        const uint8_t *data,
                        uint32_t length)
{
  /* Status returned by a ROM page or phrase program operation. / ROM Page 或 Phrase 写入操作返回的状态。 */
  status_t status;
  /* Byte offset of the next data chunk to program. / 下一段待写入数据的字节偏移量。 */
  uint32_t offset;
  /* Size of the current page or phrase programming operation. / 当前 Page 或 Phrase 写入操作的长度。 */
  uint32_t program_size;
  /* Saved global interrupt mask restored after each flash operation. / Flash 操作完成后恢复的全局中断屏蔽状态。 */
  uint32_t interrupt_mask;

  /* 写入接口必须在初始化成功后调用。 */
  if (!s_flash_initialized)
  {
    return -(int32_t)BSP_FLASH_ERR_NOT_INIT;
  }

  /* 检查数据指针、地址范围、最小写入对齐和允许写入区域。 */
  if ((data == NULL) ||
      !flash_range_is_valid(address, length) ||
      ((address % BSP_FLASH_WRITE_SIZE) != 0U) ||
      ((length % BSP_FLASH_WRITE_SIZE) != 0U) ||
      !write_range_is_allowed(address, length))
  {
    return -(int32_t)BSP_FLASH_ERR_PARAM;
  }

  /* 根据地址对齐和剩余长度自动选择Page或Phrase编程。 */
  for (offset = 0U; offset < length; offset += program_size)
  {
    /* 地址按Page对齐且剩余数据不少于一页时优先使用Page编程。 */
    if ((((address + offset) % s_flash_page_size) == 0U) &&
        ((length - offset) >= s_flash_page_size))
    {
      program_size = s_flash_page_size;

      /* 编程期间关闭中断，避免从正在操作的单Bank Flash取指。 */
      interrupt_mask = DisableGlobalIRQ();

      status = FLASH_ProgramPage(&s_flash_config,
                                 address + offset,
                                 (uint8_t *)&data[offset],
                                 program_size);
    }
    else
    {
      program_size = BSP_FLASH_WRITE_SIZE;

      /* 不满足Page条件时按16字节Phrase执行编程。 */
      interrupt_mask = DisableGlobalIRQ();

      status = FLASH_ProgramPhrase(&s_flash_config,
                                   address + offset,
                                   (uint8_t *)&data[offset],
                                   program_size);
    }

    /* 写入结束后刷新CPU可能缓存的旧Flash内容。 */
    clear_flash_speculation_buffer();

    /* 恢复进入写入操作前的全局中断状态。 */
    EnableGlobalIRQ(interrupt_mask);

    if (status != kStatus_Success)
    {
      return -(int32_t)BSP_FLASH_ERR_DRIVER;
    }
  }

  return BSP_FLASH_OK;
}

/**
 * @brief Read bytes from a validated physical flash range. / 从经过校验的物理 Flash 地址范围读取数据。
 * @param address Start address of the read. / 读取起始地址。
 * @param data Destination buffer for the read bytes. / 保存读取数据的目标缓冲区。
 * @param length Number of bytes to read. / 读取字节数。
 */
int32_t bsp_flash_read(uint32_t address,
                       uint8_t *data,
                       uint32_t length)
{
  /* Status returned by the ROM flash read operation. / ROM Flash 读取操作返回的状态。 */
  status_t status;

  /* 读取接口必须在初始化成功后调用。 */
  if (!s_flash_initialized)
  {
    return -(int32_t)BSP_FLASH_ERR_NOT_INIT;
  }

  /* 读取不要求地址对齐，但指针和物理地址范围必须有效。 */
  if ((data == NULL) || !flash_range_is_valid(address, length))
  {
    return -(int32_t)BSP_FLASH_ERR_PARAM;
  }

  /* 通过ROM Flash驱动读取指定区域。 */
  status = FLASH_Read(&s_flash_config,
                      address,
                      data,
                      length);

  if (status != kStatus_Success)
  {
    return -(int32_t)BSP_FLASH_ERR_DRIVER;
  }

  return BSP_FLASH_OK;
}
