/*============================================================================
 * File: BSP/Board/Src/board.c
 * Description: This file contains board-level initialization and low-level peripheral setup for the target hardware.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include <stdint.h>
#include <stdbool.h>

#include "board.h"
#include "fsl_clock.h"
#include "fsl_port.h"
#include "fsl_reset.h"

/* X1 schematic: Motor Switch = P3_30 (LQFP64 pin 31).
 * High turns on Q5, pulling the P-channel MOSFET gates low.
 * R27 pulls Q5's base low and R28 pulls the gates high when off.
 */
#define BOARD_MOTOR_POWER_GPIO GPIO3
#define BOARD_MOTOR_POWER_PORT PORT3
#define BOARD_MOTOR_POWER_PIN 30U
#define BOARD_MOTOR_POWER_ON_LEVEL 1U
#define BOARD_MOTOR_POWER_OFF_LEVEL 0U

enum
{
    BOARD_IMU_POWER_PIN = 1U,
    BOARD_IMU_SDA_PIN = 8U,
    BOARD_IMU_SCL_PIN = 9U,
    BOARD_IMU_POWER_ON_LEVEL = 0U,
    BOARD_IMU_CLOCK_DIVIDER = 1U
};

void BOARD_InitImuPins(void)
{
    const gpio_pin_config_t power_gpio = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic = BOARD_IMU_POWER_ON_LEVEL
    };
    port_pin_config_t pin = {
        .pullSelect = kPORT_PullDisable,
        .pullValueSelect = kPORT_LowPullResistor,
        .slewRate = kPORT_SlowSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable = kPORT_OpenDrainDisable,
        .driveStrength = kPORT_LowDriveStrength,
        .driveStrength1 = kPORT_NormalDriveStrength,
        .mux = kPORT_MuxAlt0,
        .inputBuffer = kPORT_InputBufferEnable,
        .invertInput = kPORT_InputNormal,
        .lockRegister = kPORT_UnlockRegister
    };

    /* BOARD_InitHardware() enables GPIO1 and PORT1. P1_1 drives a PNP. */
    GPIO_PinInit(GPIO1, BOARD_IMU_POWER_PIN, &power_gpio);
    PORT_SetPinConfig(PORT1, BOARD_IMU_POWER_PIN, &pin);

    CLOCK_SetClockDiv(kCLOCK_DivLPI2C2, BOARD_IMU_CLOCK_DIVIDER);
    CLOCK_AttachClk(kFRO_HF_DIV_to_LPI2C2);
    RESET_ReleasePeripheralReset(kLPI2C2_RST_SHIFT_RSTn);

    pin.openDrainEnable = kPORT_OpenDrainEnable;
    pin.mux = kPORT_MuxAlt3;
    PORT_SetPinConfig(PORT1, BOARD_IMU_SDA_PIN, &pin);
    PORT_SetPinConfig(PORT1, BOARD_IMU_SCL_PIN, &pin);
}

/** @brief Initialize the motor power switch and leave it off. / 初始化电机电源开关并保持关闭。 */
void BOARD_InitMotorPower(void)
{
    /* GPIO output configuration for the inactive motor-power state. / 电机电源关闭状态的 GPIO 输出配置。 */
    const gpio_pin_config_t gpio_config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic = BOARD_MOTOR_POWER_OFF_LEVEL
    };
    /* Pad configuration for the motor power-control pin. / 电机电源控制引脚的焊盘配置。 */
    const port_pin_config_t pin_config = {
        .pullSelect = kPORT_PullDisable,
        .pullValueSelect = kPORT_LowPullResistor,
        .slewRate = kPORT_SlowSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable = kPORT_OpenDrainDisable,
        .driveStrength = kPORT_LowDriveStrength,
        .driveStrength1 = kPORT_NormalDriveStrength,
        .mux = kPORT_MuxAlt0,
        .inputBuffer = kPORT_InputBufferDisable,
        .invertInput = kPORT_InputNormal,
        .lockRegister = kPORT_UnlockRegister
    };

    CLOCK_EnableClock(kCLOCK_GateGPIO3);
    CLOCK_EnableClock(kCLOCK_GatePORT3);
    RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);

    /* Preload the off level before connecting the GPIO to the pad. */
    GPIO_PinInit(BOARD_MOTOR_POWER_GPIO, BOARD_MOTOR_POWER_PIN, &gpio_config);
    PORT_SetPinConfig(BOARD_MOTOR_POWER_PORT, BOARD_MOTOR_POWER_PIN, &pin_config);
}

/** @brief Enable the motor power supply. / 接通电机电源。 */
void BOARD_MotorPowerOn(void)
{
    GPIO_PinWrite(BOARD_MOTOR_POWER_GPIO, BOARD_MOTOR_POWER_PIN,
                  BOARD_MOTOR_POWER_ON_LEVEL);
}

/** @brief Disable the motor power supply. / 关闭电机电源。 */
void BOARD_MotorPowerOff(void)
{
    GPIO_PinWrite(BOARD_MOTOR_POWER_GPIO, BOARD_MOTOR_POWER_PIN,
                  BOARD_MOTOR_POWER_OFF_LEVEL);
}
