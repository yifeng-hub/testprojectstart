/*============================================================================
 * File: BSP/Board/Inc/pin_mux.h
 * Description: This file configures pin multiplexing and board I/O routing.
 * Description (Chinese): 该文件配置引脚复用和板级 I/O 路由。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#ifndef _PIN_MUX_H_
#define _PIN_MUX_H_

#include "fsl_common.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define BOARD_INITLEDSPINS_LED_RED_GPIO GPIO3
#define BOARD_INITLEDSPINS_LED_RED_PORT PORT3
#define BOARD_INITLEDSPINS_LED_RED_PIN  9U

/* 一线通信输出：连接WTN6040的PA1，原理图网络为CLK&DATA。 */
#define BOARD_VOICE_DATA_GPIO       (GPIO0)
#define BOARD_VOICE_DATA_PIN        (17U)

/* 播放状态输入：连接WTN6040的PA2，空闲低、播放高。 */
#define BOARD_VOICE_BUSY_GPIO       (GPIO1)
#define BOARD_VOICE_BUSY_PIN        (0U)

/* 语音3.3V逻辑电源控制：低电平开启，高电平关闭。 */
#define BOARD_VOICE_POWER_GPIO      (GPIO0)
#define BOARD_VOICE_POWER_PIN       (3U)

/* 两线模式的数据脚(未配置)，配置为无上下拉输入。 */
#define BOARD_VOICE_UNUSED_GPIO     (GPIO0)
#define BOARD_VOICE_UNUSED_PIN      (16U)

/** @brief Initialize the default board boot-pin configuration. / 初始化开发板默认启动引脚配置。 */
void BOARD_InitBootPins(void);
/** @brief Configure the active-low red LED pin. / 配置低电平有效的红色 LED 引脚。 */
void BOARD_InitLEDsPins(void);
/** @brief Configure the three motor-current analog input pins. / 配置三路电机电流模拟输入引脚。 */
void BOARD_InitMotorControlADCPins(void);
/** 初始化语音模块GPIO，默认关闭语音逻辑电源。 */
void BOARD_InitVoicePins(void);

#if defined(__cplusplus)
}
#endif

#endif /* _PIN_MUX_H_ */
