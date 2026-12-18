/*============================================================================
 * File: BSP/Board/Src/hardware_init.c
 * Description: This file performs hardware initialization and startup dependency setup.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include <stdint.h>
#include <stdbool.h>
#include "app.h"
#include "board.h"
#include "clock_config.h"
#include "pin_mux.h"
#include "fsl_port.h"
#include "fsl_gpio.h"
#include "fsl_edma.h"

#define BOARD_CAN0_TX_PIN 2U
#define BOARD_CAN0_RX_PIN 3U
#define BOARD_CAN0_STB_PIN 10U
#define BOARD_CAN0_NORMAL_LEVEL 0U

static const port_pin_config_t s_can0_pin_config = {
    .pullSelect = kPORT_PullDisable,
    .pullValueSelect = kPORT_LowPullResistor,
    .slewRate = kPORT_FastSlewRate,
    .passiveFilterEnable = kPORT_PassiveFilterDisable,
    .openDrainEnable = kPORT_OpenDrainDisable,
    .driveStrength = kPORT_LowDriveStrength,
    .driveStrength1 = kPORT_NormalDriveStrength,
    .mux = kPORT_MuxAlt11,
    .inputBuffer = kPORT_InputBufferEnable,
    .invertInput = kPORT_InputNormal,
    .lockRegister = kPORT_UnlockRegister,
};

/* X1_NXP_1114: TJA1042 STB is on P1_10. P1_8/P1_9 are the IMU I2C pins. */
static void init_can_pins(void)
{
    const gpio_pin_config_t standby_gpio = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic = BOARD_CAN0_NORMAL_LEVEL,
    };
    const port_pin_config_t standby_pin = {
        .pullSelect = kPORT_PullDisable,
        .pullValueSelect = kPORT_LowPullResistor,
        .slewRate = kPORT_FastSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable = kPORT_OpenDrainDisable,
        .driveStrength = kPORT_LowDriveStrength,
        .driveStrength1 = kPORT_NormalDriveStrength,
        .mux = kPORT_MuxAlt0,
        .inputBuffer = kPORT_InputBufferEnable,
        .invertInput = kPORT_InputNormal,
        .lockRegister = kPORT_UnlockRegister,
    };

    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kFLEXCAN0_RST_SHIFT_RSTn);

    PORT_SetPinConfig(PORT1, BOARD_CAN0_RX_PIN, &s_can0_pin_config);
    PORT_SetPinConfig(PORT1, BOARD_CAN0_TX_PIN, &s_can0_pin_config);
    GPIO_PinInit(GPIO1, BOARD_CAN0_STB_PIN, &standby_gpio);
    PORT_SetPinConfig(PORT1, BOARD_CAN0_STB_PIN, &standby_pin);
}

/* Keep MX-01P disabled until UART reception is ready. */
void BOARD_InitWIFIPins(void)
{
	CLOCK_EnableClock(kCLOCK_GatePORT3);
	CLOCK_EnableClock(kCLOCK_GateGPIO3);
	
	RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);
	RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);
	
    /* GPIO output state used to enable the Wi-Fi module. / 用于使能 Wi-Fi 模块的 GPIO 输出状态。 */
	const gpio_pin_config_t wifi_enable_gpio_config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic  = 0U
    };
    /* Pad settings for the Wi-Fi enable signal. / Wi-Fi 使能信号的焊盘配置。 */
	const port_pin_config_t wifi_enable_pin_config = {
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
	PORT_SetPinConfig(PORT3, 29U, &wifi_enable_pin_config);
	GPIO_PinInit(GPIO3, 29U, &wifi_enable_gpio_config);
    GPIO_PinWrite(GPIO3, 29U, 1U);
}


/** @brief Initialize clocks, pins, and board peripherals in startup order. */
void BOARD_InitHardware(void)
{
    BOARD_BootClockPLL180M();
    CLOCK_SetClockDiv(kCLOCK_DivWWDT0, 1U);

    (void)CLOCK_SetupFROHFClocking(60000000U);
    CLOCK_SetClockDiv(kCLOCK_DivFLEXCAN0, 1U);
    CLOCK_SetClockDiv(kCLOCK_DivFRO_HF, 1U);
    CLOCK_AttachClk(kFRO_HF_DIV_to_FLEXCAN0);

    /* Initialize DMA0 once before tasks configure their own channels.
     * EDMA_Init enables the clock and releases the peripheral reset. */
    static const edma_config_t dma0_config = {
        .enableMasterIdReplication = false,
        .enableGlobalChannelLink = true,
        .enableHaltOnError = true,
        .enableDebugMode = false,
        .enableRoundRobinArbitration = false
    };
    EDMA_Init(DMA0, &dma0_config);

    BOARD_InitLEDsPins();
    init_can_pins();
    BOARD_InitWIFIPins();
}
