/*============================================================================
 * File: BSP/Board/Src/uart.c
 * Description: This file provides UART initialization and serial communication utility implementations.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include "uart.h"
#include "fsl_adapter_uart.h"
#include "fsl_debug_console.h"
#include "fsl_str.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_clock.h"
#include "fsl_reset.h"


/* FLEXIO UART receive ring storage. / FLEXIO UART 接收环形缓冲区。 */
static uint8_t g_rxRingBuffer[32];
/* Indicates whether the receive ring has no unread data. / 标记接收环形缓冲区是否没有待读数据。 */
volatile bool rxBufferEmpty            = true;
/* Tracks whether the transmit buffer is occupied. / 标记发送缓冲区是否正在占用。 */
volatile bool txBufferFull             = false;
/* Tracks an in-progress transmit operation. / 标记发送操作是否正在进行。 */
volatile bool txOnGoing                = false;
/* Tracks an in-progress receive operation. / 标记接收操作是否正在进行。 */
volatile bool rxOnGoing                = false;
/* FLEXIO UART peripheral routing and shifter configuration. / FLEXIO UART 外设路由及移位器配置。 */
FLEXIO_UART_Type uartDev;
/* SDK state for interrupt-driven UART transfers. / 中断驱动 UART 传输所需的 SDK 状态。 */
flexio_uart_handle_t g_uartHandle;

/** @brief Return the LPUART1 input clock frequency. / 返回 LPUART1 输入时钟频率。 */
uint32_t LPUART1_GetFreq()
{
    return DEMO_LPUART_CLK_FREQ;
}

/** @brief Configure the gyro power-enable output. / 配置陀螺仪电源使能输出。 */
void BOARD_InitGyroPower(void)
{
    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);

    /* GPIO output configuration with the gyro rail enabled. / 使陀螺仪电源有效的 GPIO 输出配置。 */
    const gpio_pin_config_t en_config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic  = 1U   // 初始高电平，使能陀螺仪供电
    };
    /* Pad electrical settings for the gyro enable signal. / 陀螺仪使能信号的焊盘电气配置。 */
    const port_pin_config_t en_pin_config = {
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

    // 先配置 PORT（复用为 GPIO），再初始化 GPIO
    PORT_SetPinConfig(PORT1, 1U, &en_pin_config);
    GPIO_PinInit(GPIO1, 1U, &en_config);
    GPIO_PinWrite(GPIO1, 1U, 1U);  // 确保拉高
}


/** @brief Enable gyro power from the screen-side board setup. / 在屏幕侧板级初始化中使能陀螺仪电源。 */
void screen_InitGyroPower(void)
{
    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);

    /* GPIO output configuration with the gyro rail enabled. / 使陀螺仪电源有效的 GPIO 输出配置。 */
    const gpio_pin_config_t en_config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic  = 1U   // 初始高电平，使能陀螺仪供电
    };
    /* Pad electrical settings for the screen-side gyro enable pin. / 屏幕侧陀螺仪使能引脚的焊盘电气配置。 */
    const port_pin_config_t en_pin_config = {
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

    // 先配置 PORT（复用为 GPIO），再初始化 GPIO
    PORT_SetPinConfig(PORT1, 7U, &en_pin_config);
    GPIO_PinInit(GPIO1, 7U, &en_config);
    GPIO_PinWrite(GPIO1, 7U, 1U);  // 确保拉高
}

/* Most recent FLEXIO UART transfer completion status. / 最近一次 FLEXIO UART 传输完成状态。 */
volatile status_t g_last_status;
/** @brief Update transfer flags from the FLEXIO UART completion callback. / 在 FLEXIO UART 完成回调中更新传输标志。 */
void FLEXIO_UART_UserCallback(FLEXIO_UART_Type *base, flexio_uart_handle_t *handle, status_t status, void *userData)
{
    /* Callback context pointer is unused by this board-level handler. / 此板级回调不使用上下文指针。 */
    userData = userData;
		g_last_status = status;
    if (kStatus_FLEXIO_UART_TxIdle == status)
    {
        txBufferFull = false;
        txOnGoing    = false;
    }

    if (kStatus_FLEXIO_UART_RxIdle == status)
    {
        rxBufferEmpty = false;
        rxOnGoing     = false;
    }
}

/** @brief Initialize FLEXIO UART and start buffered reception. / 初始化 FLEXIO UART 并启动缓冲接收。 */
uint8_t flexio_uart_Init(void)
{
	 /*陀螺仪UART通信测试*/
	 /* FLEXIO UART baud rate and enable configuration. / FLEXIO UART 波特率及使能配置。 */
	 flexio_uart_config_t config;
   /* SDK transfer descriptor used by the UART driver. / UART 驱动使用的 SDK 传输描述符。 */
   flexio_uart_transfer_t xfer;
   /* Result of FLEXIO UART hardware initialization. / FLEXIO UART 硬件初始化结果。 */
   status_t result = kStatus_Success;
	 FLEXIO_UART_GetDefaultConfig(&config);
   config.baudRate_Bps = BOARD_DEBUG_UART_BAUDRATE;
   config.enableUart   = true;
	 /* Use SDK-default synchronized access; no fast-access clock assumption. */
	 config.enableFastAccess = false;

   uartDev.flexioBase      = FLEXIO0;
   uartDev.TxPinIndex      = 18U; // 使用 FXIO_D18 作为 TX
   uartDev.RxPinIndex      = 19U; // 使用 FXIO_D19 作为 RX
   uartDev.shifterIndex[0] = 0U;  // Shifter 0 用于 TX
   uartDev.shifterIndex[1] = 1U;  // Shifter 1 用于 RX
   uartDev.timerIndex[0]   = 0U;  // Timer 0 用于 TX 波特率
   uartDev.timerIndex[1]   = 1U;  // Timer 1 用于 RX 波特率

   result = FLEXIO_UART_Init(&uartDev, &config, FLEXIO_CLOCK_FREQUENCY);
   if (result != kStatus_Success)
   {
       return -1;
   }
   /* Register the ISR handle before enabling receive interrupts. */
   FLEXIO_UART_TransferCreateHandle(&uartDev, &g_uartHandle, FLEXIO_UART_UserCallback, NULL);
   FLEXIO_UART_TransferStartRingBuffer(&uartDev, &g_uartHandle, g_rxRingBuffer, sizeof(g_rxRingBuffer));
	 
	 return 1;
}
