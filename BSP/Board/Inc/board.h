/*============================================================================
 * File: BSP/Board/Inc/board.h
 * Description: This file contains board-level initialization and low-level peripheral setup for the target hardware.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

/* MCXA175VLH board definitions.
 **/
#ifndef _BOARD_H_
#define _BOARD_H_

#include <stdint.h>
#include <stdbool.h>

#include "clock_config.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include "pin_mux.h"

/* Initialize once before use; initialization leaves VIN-MOTOR switched off.
 * On/Off control both JP2 and JP3 supplies, not a motor motion command.
 * PowerOn asserts the switch only; it does not wait for the supply to settle.
 */
/** @brief Initialize the motor power switch in the off state. / 初始化电机电源开关并保持关闭。 */
void BOARD_InitMotorPower(void);
/** @brief Turn on the board's motor power supply. / 接通开发板电机电源。 */
void BOARD_MotorPowerOn(void);
/** @brief Turn off the board's motor power supply. / 关闭开发板电机电源。 */
void BOARD_MotorPowerOff(void);

/* Enable the onboard IMU supply and configure LPI2C2 after board startup. */
void BOARD_InitImuPins(void);


/* 指示灯引脚 */
#define BOARD_LED_RED_GPIO     BOARD_INITLEDSPINS_LED_RED_GPIO
#define BOARD_LED_RED_GPIO_PIN BOARD_INITLEDSPINS_LED_RED_PIN

#define LOGIC_LED_ON  0U
#define LOGIC_LED_OFF 1U

/* 配置P3_9为输出 */
#define LED_RED_INIT(output)                                               \
    do                                                                     \
    {                                                                      \
        GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, output); \
        BOARD_LED_RED_GPIO->PDDR |= (1U << BOARD_LED_RED_GPIO_PIN);       \
    } while (0)

#define LED_RED_ON() \
    GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, LOGIC_LED_ON)
#define LED_RED_OFF() \
    GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, LOGIC_LED_OFF)
#define LED_RED_TOGGLE() \
    GPIO_PortToggle(BOARD_LED_RED_GPIO, (1U << BOARD_LED_RED_GPIO_PIN))

#endif /* _BOARD_H_ */
