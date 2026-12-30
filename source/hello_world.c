#include "app.h"
#include "fsl_common.h"
#include "fsl_debug_console.h"
#include "FreeRTOS.h"
#include "task.h"
#include "panel_task.h"
#include "imu_task.h"
#include "bluetooth_task.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_cmc.h"
#include "fsl_gpio.h"
#include "fsl_wuu.h"
#include "bsp_voice.h"
#include "ext_flash_test.h"

#define POWER_MODE_PIN        4U
#define POWER_MODE_WAKE_INPUT 8U
#define POWER_MODE_HOLD_MS    1000U


/* 1. 休眠前最小化初始化：仅开启 P1_7(按键供电) 和 P1_4(WUU0_IN8 唤醒脚) */
static void Power_PreInitPins(void)
{
    const gpio_pin_config_t outLow   = {kGPIO_DigitalOutput, 0U};
    const gpio_pin_config_t inConfig = {kGPIO_DigitalInput, 0U};

    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);

    /* 拉低 P1_7 开启按键供电 +3.3V_SCREEN */
    PORT_SetPinMux(PORT1, 7U, kPORT_MuxAlt0);
    GPIO_PinInit(GPIO1, 7U, &outLow);

    /* 配置 P1_4 (WUU0_IN8) 为下拉数字输入：PE=1(使能拉动), PS=0(下拉), IBE=1(开启输入缓冲) */
    PORT_SetPinMux(PORT1, 4U, kPORT_MuxAlt0);
    PORT1->PCR[4U] = (PORT1->PCR[4U] & ~PORT_PCR_PS_MASK) | PORT_PCR_PE_MASK | PORT_PCR_IBE_MASK;
    GPIO_PinInit(GPIO1, 4U, &inConfig);
}

void WUU0_IRQHandler(void)
{
    WUU_ClearExternalWakeupPinFlag(WUU0, POWER_MODE_WAKE_INPUT);
    SDK_ISR_EXIT_BARRIER;
}

static void Power_Init(void)
{
    /* 1. 检测到调试器已连接时，跳过低功耗休眠 */
//    if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U)
//    {
//        return;
//    }

    SystemCoreClockUpdate();
    /* 2. 开发阶段上电预留 2 秒窗口，方便随时按复位重新烧录 */
    SDK_DelayAtLeastUs(2000000U, SystemCoreClock);
    const wuu_external_wakeup_pin_config_t modeWake = {
        .edge  = kWUU_ExternalPinRisingEdge,
        .event = kWUU_ExternalPinInterrupt,
        .mode  = kWUU_ExternalPinActiveAlways,
    };

    WUU_ClearExternalWakeupPinFlag(WUU0, POWER_MODE_WAKE_INPUT);
    WUU_SetExternalWakeUpPinsConfig(WUU0, POWER_MODE_WAKE_INPUT, &modeWake);
    EnableIRQ(WUU0_IRQn);
    CMC_SetPowerModeProtection(CMC, kCMC_AllowDeepSleepMode);

    while (1)
    {
        if (GPIO_PinRead(GPIO1, POWER_MODE_PIN) == 0U)
        {
            CMC_GlobalEnterLowPowerMode(CMC, kCMC_DeepSleepMode);
            SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
            continue;
        }

        uint32_t heldMs = 0U;
        while ((GPIO_PinRead(GPIO1, POWER_MODE_PIN) != 0U) && (heldMs < POWER_MODE_HOLD_MS))
        {
            SDK_DelayAtLeastUs(1000U, SystemCoreClock);
            heldMs++;
        }

        if (heldMs >= POWER_MODE_HOLD_MS)
        {
            while (GPIO_PinRead(GPIO1, POWER_MODE_PIN) != 0U)
            {
                SDK_DelayAtLeastUs(1000U, SystemCoreClock);
            }
            break;
        }
    }

    DisableIRQ(WUU0_IRQn);
    WUU_ClearExternalWakeupPinsConfig(WUU0, POWER_MODE_WAKE_INPUT);
    WUU_ClearExternalWakeupPinFlag(WUU0, POWER_MODE_WAKE_INPUT);
    NVIC_ClearPendingIRQ(WUU0_IRQn);
}

int main(void)
{

    /* 1. 保持在复位默认的 MD 低功耗电压域，仅初始化唤醒所需引脚 */
    //Power_PreInitPins();

    /* 2. 进入 Deep Sleep 循环检测 P1_4 长按（暂时屏蔽，上电直接运行） */
    //Power_Init();

    /* 3. 确认长按开机后，再初始化 180MHz 主频、UART、I2C、CANFD 等全部外设 */
    BOARD_InitHardware();
    (void)ExtFlash_RunSelfTest();
    BSP_Voice_Init();
    BSP_Voice_SetPower(true);
    BSP_Voice_SetVolume(3U);
    BSP_Voice_Play(0x01U);
	
    /* 面板任务：按键 / 显示 / 电量计 */
    if (!Panel_TaskCreate())
    {
        PRINTF("Panel task creation failed!\r\n");
        for (;;)
        {
        }
    }

    /* IMU 任务：ICM-42688-P 初始化与 100Hz 数据采集，结果写入 g_imu */
    if (!IMU_TaskCreate())
    {
        PRINTF("IMU task creation failed!\r\n");
        for (;;)
        {
        }
    }
    /* 蓝牙任务 */
    if (!Bluetooth_TaskCreate())
    {
        PRINTF("Bluetooth task creation failed!\r\n");
        for (;;)
        {
        }
    }

    vTaskStartScheduler();
    for (;;)
    {
    }
}
