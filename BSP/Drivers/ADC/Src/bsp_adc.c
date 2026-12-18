/*============================================================================
 * File: BSP/Drivers/ADC/Src/bsp_adc.c
 * Description: This file implements the ADC peripheral driver and conversion helper functions.
 * Description (Chinese): 该文件实现对应外设的板级驱动和相关通信或控制处理。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "bsp_adc.h"

#include <stdbool.h>
#include <stddef.h>

#include "bsp_adc_cfg.h"
#include "fsl_common.h"
#include "fsl_inputmux.h"
#include "pin_mux.h"

/** @brief ADC是否已经完成初始化。 */
static bool s_adc_initialized;

/** @brief 用户三路采样完成回调及其上下文。 */
static bsp_adc_callback_t s_adc_callback;
static void *s_adc_user_data;

/** @brief 最近一次完整的U、V、W三路采样值。 */
static bsp_adc_sample_t s_adc_sample;

/** @brief 当前一组三路ADC结果的接收标志。 */
static uint8_t s_adc_received_mask;

/** @brief Clear ADC Trigger 0 completion flags. / 清除 ADC Trigger 0 完成标志。 */
static void adc_clear_completion_flags(void)
{
  LPADC_ClearTriggerStatusFlags(
      BSP_ADC_BASE,
      (uint32_t)kLPADC_Trigger0CompletedFlag);
  LPADC_ClearStatusFlags(
      BSP_ADC_BASE,
      (uint32_t)kLPADC_TriggerCompletionFlag);
}

/** @brief Configure one ADC channel and its next chained command. / 配置一路 ADC 通道及链式转换的下一条命令。 */
static void adc_configure_command(uint32_t command_id,
                                  uint32_t channel,
                                  uint32_t next_command_id)
{
  /* LPADC command settings assembled before being written to the peripheral. / 写入外设前暂存的 LPADC 命令配置。 */
  lpadc_conv_command_config_t command_config;

  LPADC_GetDefaultConvCommandConfig(&command_config);
  command_config.sampleChannelMode = kLPADC_SampleChannelSingleEndSideA;
  command_config.channelNumber = channel;
  command_config.chainedNextCommandNumber = next_command_id;
  command_config.enableAutoChannelIncrement = false;
  command_config.loopCount = 0U;
  command_config.hardwareAverageMode = kLPADC_HardwareAverageCount1;
  command_config.sampleTimeMode = kLPADC_SampleTimeADCK3;
  command_config.hardwareCompareMode = kLPADC_HardwareCompareDisabled;
  command_config.hardwareCompareValueHigh = 0U;
  command_config.hardwareCompareValueLow = 0U;
  command_config.conversionResolutionMode =
      kLPADC_ConversionResolutionStandard;
  command_config.enableWaitTrigger = false;

  LPADC_SetConvCommandConfig(BSP_ADC_BASE,
                             command_id,
                             &command_config);
}

/**
 * @brief Initialize PWM-triggered U/V/W phase-current ADC sampling. / 初始化 PWM 触发的 U/V/W 三相电流 ADC 采样。
 * @param callback Completion callback invoked after all three conversions. / 三路转换全部完成后调用的回调。
 * @param user_data Opaque value returned to the callback. / 传回回调的用户上下文。
 */
int32_t bsp_adc_init(bsp_adc_callback_t callback,
                     void *user_data)
{
  /* ADC peripheral settings initialized from the NXP defaults. / 基于 NXP 默认值初始化的 ADC 外设配置。 */
  lpadc_config_t adc_config;
  /* Hardware trigger settings for the chained conversion sequence. / 链式转换序列的硬件触发配置。 */
  lpadc_conv_trigger_config_t trigger_config;

  if (callback == NULL)
  {
    return -(int32_t)BSP_ADC_ERR_PARAM;
  }

  if (s_adc_initialized)
  {
    return -(int32_t)BSP_ADC_ERR_BUSY;
  }

  /* 配置自制板三路电流采样引脚和ADC0时钟。 */
  BOARD_InitMotorControlADCPins();
  CLOCK_SetClockDiv(kCLOCK_DivADC, BSP_ADC_CLOCK_DIVIDER);
  CLOCK_AttachClk(BSP_ADC_CLOCK_ATTACH);

  s_adc_received_mask = 0U;

  LPADC_GetDefaultConfig(&adc_config);
  adc_config.enableInDozeMode = true;
  adc_config.conversionAverageMode = kLPADC_ConversionAverage1;
  adc_config.enableAnalogPreliminary = false;
  adc_config.powerUpDelay = 0x80UL;
  adc_config.referenceVoltageSource = kLPADC_ReferenceVoltageAlt1;
  adc_config.powerLevelMode = kLPADC_PowerLevelAlt1;
  adc_config.triggerPriorityPolicy =
      kLPADC_ConvPreemptImmediatelyNotAutoResumed;
  adc_config.enableConvPause = false;
  adc_config.convPauseDelay = 0U;
  adc_config.FIFOWatermark = 0U;

  LPADC_Init(BSP_ADC_BASE, &adc_config);
  LPADC_DoAutoCalibration(BSP_ADC_BASE);

  /* 一次硬件触发依次转换IA_OUT、IB_OUT、IC_OUT。 */
  adc_configure_command(BSP_ADC_U_COMMAND_ID,
                        BSP_ADC_U_CHANNEL,
                        BSP_ADC_V_COMMAND_ID);
  adc_configure_command(BSP_ADC_V_COMMAND_ID,
                        BSP_ADC_V_CHANNEL,
                        BSP_ADC_W_COMMAND_ID);
  adc_configure_command(BSP_ADC_W_COMMAND_ID,
                        BSP_ADC_W_CHANNEL,
                        0U);

  LPADC_GetDefaultConvTriggerConfig(&trigger_config);
  trigger_config.targetCommandId = BSP_ADC_U_COMMAND_ID;
  trigger_config.delayPower = 0U;
  trigger_config.priority = 1U;
  trigger_config.enableHardwareTrigger = true;
  LPADC_SetConvTriggerConfig(BSP_ADC_BASE,
                             BSP_ADC_TRIGGER_ID,
                             &trigger_config);

  /* FLEXPWM1 SM0 OUT_TRIG0直接连接ADC0 Trigger 0。 */
  INPUTMUX_Init(INPUTMUX0);
  INPUTMUX_AttachSignal(INPUTMUX0,
                        kINPUTMUX_INDEX_ADC0_TRIGSEL0,
                        BSP_ADC_TRIGGER_CONNECTION);

  LPADC_DoResetFIFO(BSP_ADC_BASE);
  LPADC_ClearStatusFlags(BSP_ADC_BASE,
                         (uint32_t)kLPADC_ResultFIFO0OverflowFlag);
  adc_clear_completion_flags();

  s_adc_callback = callback;
  s_adc_user_data = user_data;
  s_adc_sample.phase_u = 0U;
  s_adc_sample.phase_v = 0U;
  s_adc_sample.phase_w = 0U;
  s_adc_initialized = true;

  LPADC_EnableInterrupts(
      BSP_ADC_BASE,
      (uint32_t)kLPADC_Trigger0CompletionInterruptEnable);
  NVIC_ClearPendingIRQ(BSP_ADC_IRQN);
  EnableIRQ(BSP_ADC_IRQN);

  return BSP_ADC_OK;
}

/** @brief Disable ADC sampling, its interrupt, and the input-mux route. / 关闭 ADC 采样、中断和输入复用路由。 */
int32_t bsp_adc_deinit(void)
{
  if (!s_adc_initialized)
  {
    return -(int32_t)BSP_ADC_ERR_NOT_INIT;
  }

  DisableIRQ(BSP_ADC_IRQN);
  LPADC_DisableInterrupts(
      BSP_ADC_BASE,
      (uint32_t)kLPADC_Trigger0CompletionInterruptEnable);
  LPADC_DoResetFIFO(BSP_ADC_BASE);
  adc_clear_completion_flags();
  LPADC_Deinit(BSP_ADC_BASE);
  INPUTMUX_Deinit(INPUTMUX0);

  s_adc_callback = NULL;
  s_adc_user_data = NULL;
  s_adc_received_mask = 0U;
  s_adc_initialized = false;
  return BSP_ADC_OK;
}

/** @brief Collect ADC0 conversion results and report complete phase samples. / 收集 ADC0 转换结果并上报完整的三相采样值。 */
void ADC0_IRQHandler(void)
{
  /* FIFO result currently being inspected in the ADC interrupt. / ADC 中断中当前读取的 FIFO 转换结果。 */
  lpadc_conv_result_t result;

  if (!s_adc_initialized)
  {
    adc_clear_completion_flags();
    return;
  }

  if ((LPADC_GetStatusFlags(BSP_ADC_BASE) &
       (uint32_t)kLPADC_ResultFIFO0OverflowFlag) != 0U)
  {
    s_adc_received_mask = 0U;
    LPADC_DoResetFIFO(BSP_ADC_BASE);
    LPADC_ClearStatusFlags(
        BSP_ADC_BASE,
        (uint32_t)kLPADC_ResultFIFO0OverflowFlag);
    adc_clear_completion_flags();
    return;
  }

  while (LPADC_GetConvResult(BSP_ADC_BASE, &result))
  {
    switch (result.commandIdSource)
    {
      case BSP_ADC_U_COMMAND_ID:
        s_adc_sample.phase_u = result.convValue;
        s_adc_received_mask |= 0x01U;
        break;

      case BSP_ADC_V_COMMAND_ID:
        s_adc_sample.phase_v = result.convValue;
        s_adc_received_mask |= 0x02U;
        break;

      case BSP_ADC_W_COMMAND_ID:
        s_adc_sample.phase_w = result.convValue;
        s_adc_received_mask |= 0x04U;
        break;

      default:
        break;
    }

    if (s_adc_received_mask == 0x07U)
    {
      if (s_adc_callback != NULL)
      {
        s_adc_callback(&s_adc_sample, s_adc_user_data);
      }

      s_adc_received_mask = 0U;
    }
  }

  adc_clear_completion_flags();
}
