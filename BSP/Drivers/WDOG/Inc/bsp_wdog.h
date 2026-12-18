/*============================================================================
 * File: BSP/Drivers/WDOG/Inc/bsp_wdog.h
 * Description: This file implements the watchdog driver and supervision/reset logic.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_WDOG_H
#define BSP_WDOG_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @file bsp_wdog.h
 * @brief MCXA175 WWDT0基础看门狗BSP接口。
 *
 * 提供初始化、喂狗和运行状态查询三项基础功能。
 * 看门狗实例、超时时间、窗口模式和复位方式统一由bsp_wdog_cfg.h配置，
 * 应用层不需要直接操作NXP SDK的wwdt_config_t结构体。
 *
 * @note 当前固定使用WWDT0，超时时间为2000 ms。
 * @note 超时后由硬件复位系统，不使用Warning中断。
 * @note 窗口模式关闭，因此只要在超时前喂狗即可。
 */

/** @brief 看门狗操作成功。 */
#define BSP_WDOG_OK (0)

/**
 * @brief 看门狗BSP简化错误码。
 *
 * 所有接口成功时返回BSP_WDOG_OK；失败时返回对应枚举值的负数。
 * 例如初始化前调用喂狗接口时返回-(int32_t)BSP_WDOG_ERR_NOT_INIT。
 */
typedef enum
{
  BSP_WDOG_ERR_PARAM = 1,    /**< 时钟、超时时间或固定配置不合法。 */
  BSP_WDOG_ERR_NOT_INIT = 2, /**< 看门狗BSP尚未完成初始化。 */
  BSP_WDOG_ERR_DRIVER = 3    /**< WWDT0初始化后未进入预期硬件状态。 */
} bsp_wdog_error_t;

/**
 * @brief Initialize and start WWDT0. / 初始化并启动 WWDT0。
 *
 * 本函数读取WWDT0实际输入时钟，根据bsp_wdog_cfg.h中的毫秒超时时间
 * 计算24位硬件计数值，然后配置以下工作方式：
 *
 * - 启用WWDT0；
 * - 超时后复位芯片；
 * - 关闭窗口限制；
 * - 关闭Warning中断；
 * - 不锁定振荡器和超时寄存器。
 *
 *
 * @retval BSP_WDOG_OK 初始化成功或此前已经初始化。
 * @retval -BSP_WDOG_ERR_PARAM WWDT0时钟为0或超时计数超出硬件范围。
 * @retval -BSP_WDOG_ERR_DRIVER WWDT0没有进入使能和超时复位状态。
 */
int32_t bsp_wdog_init(void);

/**
 * @brief Refresh the WWDT0 counter. / 刷新 WWDT0 计数器。
 *
 * NXP底层驱动会在关闭全局中断保护下，连续写入0xAA和0x55刷新序列。
 *
 * @retval BSP_WDOG_OK 喂狗成功。
 * @retval -BSP_WDOG_ERR_NOT_INIT 看门狗BSP尚未初始化。
 * @retval -BSP_WDOG_ERR_DRIVER WWDT0硬件使能状态异常。
 *
 */
int32_t bsp_wdog_feed(void);

/**
 * @brief Check whether WWDT0 was started by this BSP and is running. / 查询 WWDT0 是否已由本 BSP 启动并处于运行状态。
 *
 * 本函数同时检查BSP软件初始化标志和WWDT0硬件使能位。
 *
 * @retval true 看门狗已经启动。
 * @retval false 看门狗尚未启动或硬件状态异常。
 */
bool bsp_wdog_is_running(void);

#endif /* BSP_WDOG_H */
