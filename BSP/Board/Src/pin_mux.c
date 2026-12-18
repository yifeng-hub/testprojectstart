/*============================================================================
 * File: BSP/Board/Src/pin_mux.c
 * Description: This file configures pin multiplexing and board I/O routing.
 * Description (Chinese): 该文件配置引脚复用和板级 I/O 路由。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "fsl_clock.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_reset.h"
#include "pin_mux.h"

/** @brief Initialize the board's default boot pins. / 初始化开发板默认启动引脚。 */
void BOARD_InitBootPins(void)
{
    BOARD_InitLEDsPins();
}

/* Initialize the active-low red LED pin. / 初始化低电平有效的红色 LED 引脚。 */
void BOARD_InitLEDsPins(void)
{
    /* GPIO direction and safe initial output state for the LED. / LED 的 GPIO 方向及安全初始输出状态。 */
    const gpio_pin_config_t led_config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic  = 0U /* LED off: the board LED is active-low. */
    };

    /* Electrical and mux settings for the LED pad. / LED 焊盘的电气属性及复用配置。 */
    const port_pin_config_t led_pin_config = {
        .pullSelect          = kPORT_PullDisable,
        .pullValueSelect     = kPORT_LowPullResistor,
        .slewRate            = kPORT_FastSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable     = kPORT_OpenDrainDisable,
        .driveStrength       = kPORT_LowDriveStrength,
        .driveStrength1      = kPORT_NormalDriveStrength,
        .mux                 = kPORT_MuxAlt0,
        .inputBuffer         = kPORT_InputBufferEnable,
        .invertInput         = kPORT_InputNormal,
        .lockRegister        = kPORT_UnlockRegister
    };

    CLOCK_EnableClock(kCLOCK_GateGPIO3);
    CLOCK_EnableClock(kCLOCK_GatePORT3);
    RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);

    /* P2_2 is physical pin 16 on the MCXA175VLH LQFP64 package. */
    GPIO_PinInit(BOARD_INITLEDSPINS_LED_RED_GPIO,
                 BOARD_INITLEDSPINS_LED_RED_PIN,
                 &led_config);
    PORT_SetPinConfig(BOARD_INITLEDSPINS_LED_RED_PORT,
                      BOARD_INITLEDSPINS_LED_RED_PIN,
                      &led_pin_config);
}

/* Configure the three motor-current analog inputs. / 配置三路电机电流模拟输入引脚。 */
void BOARD_InitMotorControlADCPins(void)
{
    CLOCK_EnableClock(kCLOCK_GatePORT1);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);

    /*
     * 三路电流采样模拟输入：
     * IA_OUT：P1_4，ADC0_A20；
     * IB_OUT：P1_5，ADC0_A21；
     * IC_OUT：P1_6，ADC0_A22。
     */
    PORT_SetPinMux(PORT1, 4U, kPORT_MuxAlt0); /* ADC0_A20 */
    PORT_SetPinMux(PORT1, 5U, kPORT_MuxAlt0); /* ADC0_A21 */
    PORT_SetPinMux(PORT1, 6U, kPORT_MuxAlt0); /* ADC0_A22 */

    /* 关闭数字输入缓冲。 */
    PORT1->PCR[4U] &= ~PORT_PCR_IBE_MASK;
    PORT1->PCR[5U] &= ~PORT_PCR_IBE_MASK;
    PORT1->PCR[6U] &= ~PORT_PCR_IBE_MASK;
}


/*-----------------------------------------------UART----------------------------------------*/
/** @brief Route the selected pins to LPUART1. / 将指定引脚复用为 LPUART1。 */
void LPUART1_InitPins(void)
{
    /* PORT2: Peripheral clock is enabled */
    CLOCK_EnableClock(kCLOCK_GatePORT1);
    /* LPUART2 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kLPUART1_RST_SHIFT_RSTn);
    /* GPIO2 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);
    /* PORT2 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);

    /* Pin 10 pad settings for the LPUART1 transmit signal. / P1_10 的 LPUART1 发送引脚焊盘配置。 */
    const port_pin_config_t port1_pin10_config = {/* Internal pull-up/down resistor is disabled */
                                                    .pullSelect = kPORT_PullDisable,
                                                    /* Low internal pull resistor value is selected. */
                                                    .pullValueSelect = kPORT_LowPullResistor,
                                                    /* Fast slew rate is configured */
                                                    .slewRate = kPORT_FastSlewRate,
                                                    /* Passive input filter is disabled */
                                                    .passiveFilterEnable = kPORT_PassiveFilterDisable,
                                                    /* Open drain output is disabled */
                                                    .openDrainEnable = kPORT_OpenDrainDisable,
                                                    /* Low drive strength is configured */
                                                    .driveStrength = kPORT_LowDriveStrength,
                                                    /* Normal drive strength is configured */
                                                    .driveStrength1 = kPORT_NormalDriveStrength,
                                                    /* Pin is configured as LPUART2_TXD */
                                                    .mux = kPORT_MuxAlt2,
                                                    /* Digital input enabled */
                                                    .inputBuffer = kPORT_InputBufferEnable,
                                                    /* Digital input is not inverted */
                                                    .invertInput = kPORT_InputNormal,
                                                    /* Pin Control Register fields [15:0] are not locked */
                                                    .lockRegister = kPORT_UnlockRegister};
    /* PORT1(pin 10) is configured as LPUART1_TXD */
    PORT_SetPinConfig(PORT1, 10U, &port1_pin10_config);

    /* Pin 11 pad settings for the LPUART1 receive signal. / P1_11 的 LPUART1 接收引脚焊盘配置。 */
    const port_pin_config_t port1_pin11_config = {/* Internal pull-up/down resistor is disabled */
                                                    .pullSelect = kPORT_PullDisable,
                                                    /* Low internal pull resistor value is selected. */
                                                    .pullValueSelect = kPORT_LowPullResistor,
                                                    /* Fast slew rate is configured */
                                                    .slewRate = kPORT_FastSlewRate,
                                                    /* Passive input filter is disabled */
                                                    .passiveFilterEnable = kPORT_PassiveFilterDisable,
                                                    /* Open drain output is disabled */
                                                    .openDrainEnable = kPORT_OpenDrainDisable,
                                                    /* Low drive strength is configured */
                                                    .driveStrength = kPORT_LowDriveStrength,
                                                    /* Normal drive strength is configured */
                                                    .driveStrength1 = kPORT_NormalDriveStrength,
                                                    /* Pin is configured as LPUART2_RXD */
                                                    .mux = kPORT_MuxAlt2,
                                                    /* Digital input enabled */
                                                    .inputBuffer = kPORT_InputBufferEnable,
                                                    /* Digital input is not inverted */
                                                    .invertInput = kPORT_InputNormal,
                                                    /* Pin Control Register fields [15:0] are not locked */
                                                    .lockRegister = kPORT_UnlockRegister};
    /* PORT1 (pin 11) is configured as LPUART2_RXD */
    PORT_SetPinConfig(PORT1, 11U, &port1_pin11_config);
}

/** @brief Restore LPUART1 pins to the configured GPIO state. / 将 LPUART1 引脚恢复到配置的 GPIO 状态。 */
void LPUART1_DeinitPins(void)
{
    /* PORT1: Peripheral clock is enabled */
    CLOCK_EnableClock(kCLOCK_GatePORT1);
    /* LPUART2 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kLPUART1_RST_SHIFT_RSTn);
    /* GPIO2 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);
    /* PORT2 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);

    /* Pad settings restoring P1_10 to the GPIO mux after LPUART use. / LPUART 使用后将 P1_10 恢复为 GPIO 复用的焊盘配置。 */
    const port_pin_config_t port1_pin10_config = {/* Internal pull-up/down resistor is disabled */
                                                    .pullSelect = kPORT_PullDisable,
                                                    /* Low internal pull resistor value is selected. */
                                                    .pullValueSelect = kPORT_LowPullResistor,
                                                    /* Fast slew rate is configured */
                                                    .slewRate = kPORT_FastSlewRate,
                                                    /* Passive input filter is disabled */
                                                    .passiveFilterEnable = kPORT_PassiveFilterDisable,
                                                    /* Open drain output is disabled */
                                                    .openDrainEnable = kPORT_OpenDrainDisable,
                                                    /* Low drive strength is configured */
                                                    .driveStrength = kPORT_LowDriveStrength,
                                                    /* Normal drive strength is configured */
                                                    .driveStrength1 = kPORT_NormalDriveStrength,
                                                    /* Pin is configured as P2_2 */
                                                    .mux = kPORT_MuxAlt0,
                                                    /* Digital input enabled */
                                                    .inputBuffer = kPORT_InputBufferEnable,
                                                    /* Digital input is not inverted */
                                                    .invertInput = kPORT_InputNormal,
                                                    /* Pin Control Register fields [15:0] are not locked */
                                                    .lockRegister = kPORT_UnlockRegister};
    /* PORT1 (pin 10) is configured as P2_2 */
    PORT_SetPinConfig(PORT1, 10U, &port1_pin10_config);

    /* Pad settings restoring P1_11 to GPIO/WUU input use. / 将 P1_11 恢复为 GPIO/WUU 输入用途的焊盘配置。 */
    const port_pin_config_t port1_pin11_config = {/* Internal pull-up/down resistor is disabled */
                                                    .pullSelect = kPORT_PullDisable,
                                                    /* Low internal pull resistor value is selected. */
                                                    .pullValueSelect = kPORT_LowPullResistor,
                                                    /* Fast slew rate is configured */
                                                    .slewRate = kPORT_FastSlewRate,
                                                    /* Passive input filter is disabled */
                                                    .passiveFilterEnable = kPORT_PassiveFilterDisable,
                                                    /* Open drain output is disabled */
                                                    .openDrainEnable = kPORT_OpenDrainDisable,
                                                    /* Low drive strength is configured */
                                                    .driveStrength = kPORT_LowDriveStrength,
                                                    /* Normal drive strength is configured */
                                                    .driveStrength1 = kPORT_NormalDriveStrength,
                                                    /* Pin is configured as P2_3, WUU0_IN19 */
                                                    .mux = kPORT_MuxAlt0,
                                                    /* Digital input enabled */
                                                    .inputBuffer = kPORT_InputBufferEnable,
                                                    /* Digital input is not inverted */
                                                    .invertInput = kPORT_InputNormal,
                                                    /* Pin Control Register fields [15:0] are not locked */
                                                    .lockRegister = kPORT_UnlockRegister};
    /* PORT1 (pin 11) is configured as P2_3, WUU0_IN19 */
    PORT_SetPinConfig(PORT1, 11U, &port1_pin11_config);
}

/**
 * @brief 初始化WTN6040一线通信相关引脚。
 *
 * P0_17：一线通信输出，初始为低。
 * P1_0 ：BUSY输入。
 * P0_3 ：电源控制，初始为高，即关闭。
 * P0_16：两线模式数据脚，本次配置为无上下拉输入。
 */
void BOARD_InitVoicePins(void)
{
    /* 电源控制初始输出高电平，关闭语音3.3V逻辑电源。 */
    const gpio_pin_config_t power_gpio_config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic = 1U
    };

    /* 通信输出初始为低，避免语音断电时通过数据线反向供电。 */
    const gpio_pin_config_t data_gpio_config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic = 0U
    };

    /* BUSY和未使用的数据脚均配置为输入。 */
    const gpio_pin_config_t input_gpio_config = {
        .pinDirection = kGPIO_DigitalInput,
        .outputLogic = 0U
    };

    /* GPIO输出引脚的电气配置。 */
    const port_pin_config_t output_pin_config = {
        .pullSelect          = kPORT_PullDisable,
        .pullValueSelect     = kPORT_LowPullResistor,
        .slewRate            = kPORT_FastSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable     = kPORT_OpenDrainDisable,
        .driveStrength       = kPORT_LowDriveStrength,
        .driveStrength1      = kPORT_NormalDriveStrength,
        .mux                 = kPORT_MuxAlt0,
        .inputBuffer         = kPORT_InputBufferDisable,
        .invertInput         = kPORT_InputNormal,
        .lockRegister        = kPORT_UnlockRegister
    };

    /* 输入引脚沿用上述配置，再单独开启数字输入缓冲。 */
    port_pin_config_t input_pin_config = output_pin_config;

    input_pin_config.inputBuffer = kPORT_InputBufferEnable;

    /* 打开相关GPIO和PORT时钟。 */
    CLOCK_EnableClock(kCLOCK_GateGPIO0);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    CLOCK_EnableClock(kCLOCK_GatePORT0);
    CLOCK_EnableClock(kCLOCK_GatePORT1);

    /* 释放外设复位，不执行整个端口的重新复位。 */
    RESET_ReleasePeripheralReset(kGPIO0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);

    /* 先准备电源控制的方向和输出值，再切换到GPIO功能。 */
    GPIO_PinInit(BOARD_VOICE_POWER_GPIO,
                 BOARD_VOICE_POWER_PIN,
                 &power_gpio_config);

    PORT_SetPinConfig(PORT0,
                      BOARD_VOICE_POWER_PIN,
                      &output_pin_config);

    /* P0_17：一线通信输出。 */
    GPIO_PinInit(BOARD_VOICE_DATA_GPIO,
                 BOARD_VOICE_DATA_PIN,
                 &data_gpio_config);

    PORT_SetPinConfig(PORT0,
                      BOARD_VOICE_DATA_PIN,
                      &output_pin_config);

    /* P1_0：BUSY输入，保持无上下拉。 */
    GPIO_PinInit(BOARD_VOICE_BUSY_GPIO,
                 BOARD_VOICE_BUSY_PIN,
                 &input_gpio_config);

    PORT_SetPinConfig(PORT1,
                      BOARD_VOICE_BUSY_PIN,
                      &input_pin_config);

    /* P0_16：这里只做初始化，后续无调用。 */
    GPIO_PinInit(BOARD_VOICE_UNUSED_GPIO,
                 BOARD_VOICE_UNUSED_PIN,
                 &input_gpio_config);

    PORT_SetPinConfig(PORT0,
                      BOARD_VOICE_UNUSED_PIN,
                      &input_pin_config);
}
