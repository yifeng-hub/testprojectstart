/*============================================================================
 * File: BSP/Drivers/ADC/Inc/bsp_adc.h
 * Description: This file implements the ADC peripheral driver and conversion helper functions.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>

/**
 * @file bsp_adc.h
 * @brief MCXA175 PWM硬件触发三路相电流ADC采样BSP接口。
 *
 * 模块固定使用ADC0 Trigger 0。每次FLEXPWM1 SM0中心点触发后，ADC依次
 * 执行Command 1、2、3，并在三路结果完成后通过ADC0中断调用用户回调。
 */

/** @brief ADC操作成功。 */
#define BSP_ADC_OK (0)

/** @brief ADC BSP错误码，接口失败时返回对应枚举值的负数。 */
typedef enum
{
  BSP_ADC_ERR_PARAM = 1,    /**< 回调或输入参数不合法。 */
  BSP_ADC_ERR_NOT_INIT = 2, /**< ADC尚未初始化。 */
  BSP_ADC_ERR_DRIVER = 3,   /**< ADC底层初始化或校准失败。 */
  BSP_ADC_ERR_BUSY = 4      /**< ADC已经完成初始化。 */
} bsp_adc_error_t;

/** @brief 一次PWM触发得到的三路ADC原始转换值。 */
typedef struct
{
  uint16_t phase_u; /**< IA_OUT，P1_3，ADC0_A19。 */
  uint16_t phase_v; /**< IB_OUT，P1_4，ADC0_A20。 */
  uint16_t phase_w; /**< IC_OUT，P1_6，ADC0_A22。 */
} bsp_adc_sample_t;

/**
 * @brief Callback type invoked after the three ADC conversions complete. / 三路 ADC 转换完成回调类型。
 *
 * 回调运行在ADC0中断上下文中，应保持执行时间短且不得阻塞。
 */
typedef void (*bsp_adc_callback_t)(const bsp_adc_sample_t *sample,
                                   void *user_data);

/**
 * @brief 初始化ADC0三路链式采样、INPUTMUX硬件触发和完成中断。
 *
 * @param callback 三路转换完成后的用户回调，不能为空。
 * @param user_data 原样传回callback的用户参数，允许为NULL。
 *
 * @retval BSP_ADC_OK 初始化成功。
 * @retval -BSP_ADC_ERR_PARAM callback为空。
 * @retval -BSP_ADC_ERR_BUSY ADC已经初始化。
 * @retval -BSP_ADC_ERR_DRIVER ADC底层初始化失败。
 */
/**
 * @brief Initialize PWM-triggered U/V/W phase-current ADC sampling. / 初始化 PWM 触发的 U/V/W 三相电流 ADC 采样。
 * @param callback Called after all three conversions complete. / 三路转换完成后调用的回调。
 * @param user_data Opaque callback context returned unchanged. / 原样传回回调的用户上下文。
 */
int32_t bsp_adc_init(bsp_adc_callback_t callback,
                     void *user_data);

/**
 * @brief Disable the ADC0 interrupt and converter. / 关闭 ADC0 中断和转换器。
 *
 * @retval BSP_ADC_OK 反初始化成功。
 * @retval -BSP_ADC_ERR_NOT_INIT ADC尚未初始化。
 */
int32_t bsp_adc_deinit(void);

#endif /* BSP_ADC_H */
