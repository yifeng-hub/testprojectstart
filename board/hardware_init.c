/*
 * Copyright 2025 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
/*${header:start}*/
#include "pin_mux.h"
#include "peripherals.h"
#include "fsl_clock.h"
#include "fsl_port.h"
#include "fsl_reset.h"
#include "board.h"
#include <stdbool.h>
/*${header:end}*/

/** @brief Configure and enable the Wi-Fi module control pin. / 配置并使能 Wi-Fi 模块控制引脚。 */
void BOARD_InitWIFIPins(void)
{
	CLOCK_EnableClock(kCLOCK_GatePORT3);
	CLOCK_EnableClock(kCLOCK_GateGPIO3);
	
	RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);
	RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);
	
    /* GPIO output state used to enable the Wi-Fi module. / 用于使能 Wi-Fi 模块的 GPIO 输出状态。 */
	const gpio_pin_config_t wifi_enable_gpio_config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic  = 1U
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

/*${function:start}*/
void BOARD_InitHardware(void)
{
    BOARD_InitDEBUG_UARTPins();
    BOARD_InitBootClocks();
    BOARD_InitPeripherals();
    BOARD_InitDebugConsole();
    BOARD_InitWIFIPins();
}
/*${function:end}*/
