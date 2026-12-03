#include "app.h"
#include "fsl_debug_console.h"
#include "FreeRTOS.h"
#include "task.h"
#include "panel_task.h"
#include "imu_task.h"
#include "canfd_task.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_cmc.h"
#include "fsl_gpio.h"
#include "fsl_wuu.h"
#include "bsp_voice.h"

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

/*============================================================================
 * WUU0（Wake-Up Unit 0）中断服务程序
 * P1_4 复用为 WUU0_IN8；MODE 按键按下产生上升沿时，WUU 把 MCU 从
 * Deep Sleep 唤醒并触发本中断。这里只需清掉唤醒标志，避免中断重复触发。
 *============================================================================*/
void WUU0_IRQHandler(void)
{
    /* 清除 WUU0 外部唤醒输入 8（对应 P1_4 / MODE 键）的唤醒标志 */
    WUU_ClearExternalWakeupPinFlag(WUU0, POWER_MODE_WAKE_INPUT);

    /* ISR 退出屏障：确保上面的寄存器写操作完成后再返回中断 */
    SDK_ISR_EXIT_BARRIER;
}

/*============================================================================
 * power_Init：开机门禁
 * 只有 MODE 键（P1_4）被持续按住达到 POWER_MODE_HOLD_MS，函数才返回；
 * 否则 MCU 一直停留在 Deep Sleep，由 WUU0 上升沿唤醒后重新判断。
 *============================================================================*/
static void Power_Init(void)
{
    /* 1. 调试器已连接时跳过低功耗休眠（目前注释掉，开发下载阶段可按需打开） */
//    if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U)
//    {
//        return;
//    }

    SystemCoreClockUpdate();
    /* 2. 开发阶段上电预留 2 秒窗口，方便随时按复位重新烧录 */
    SDK_DelayAtLeastUs(2000000U, SystemCoreClock);

    /* 配置 WUU0 外部唤醒输入 8（P1_4）：
     * - 上升沿触发：按键按下为高电平
     * - 作为中断事件唤醒 CPU
     * - 在所有功耗模式下都保持有效
     */
    const wuu_external_wakeup_pin_config_t modeWake = {
        .edge  = kWUU_ExternalPinRisingEdge,
        .event = kWUU_ExternalPinInterrupt,
        .mode  = kWUU_ExternalPinActiveAlways,
    };

    /* 先清掉可能残留的唤醒标志，避免刚配置完就误触发中断 */
    WUU_ClearExternalWakeupPinFlag(WUU0, POWER_MODE_WAKE_INPUT);
    /* 把 P1_4 对应的 WUU 输入设置为上面的唤醒参数 */
    WUU_SetExternalWakeUpPinsConfig(WUU0, POWER_MODE_WAKE_INPUT, &modeWake);
    /* 使能 WUU0 中断，使唤醒事件能够进入 WUU0_IRQHandler */
    EnableIRQ(WUU0_IRQn);
    /* 允许 CMC 切换到 Deep Sleep 功耗模式 */
    CMC_SetPowerModeProtection(CMC, kCMC_AllowDeepSleepMode);

    /* 开机判定主循环：没按住 MODE 就睡，按住够久才退出 */
    while (1)
    {
        /* MODE 未按下（低电平）：进入 Deep Sleep，等待 WUU 上升沿唤醒 */
        if (GPIO_PinRead(GPIO1, POWER_MODE_PIN) == 0U)
        {
            /* 请求内核进入 Deep Sleep，WUU 中断唤醒后从这里继续 */
            CMC_GlobalEnterLowPowerMode(CMC, kCMC_DeepSleepMode);
            /* 唤醒后清掉 SLEEPDEEP，恢复到普通 Sleep 配置，防止后续异常休眠 */
            SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
            /* 回到循环开头，重新判断 MODE 是否被按住 */
            continue;
        }

        /* MODE 已按下：开始计时，确认是否持续按住足够时间 */
        uint32_t heldMs = 0U;
        while ((GPIO_PinRead(GPIO1, POWER_MODE_PIN) != 0U) && (heldMs < POWER_MODE_HOLD_MS))
        {
            /* 以 1ms 为单位延时并累加按住时间 */
            SDK_DelayAtLeastUs(1000U, SystemCoreClock);
            heldMs++;
        }

        /* 按住时间达到设定值：本次长按有效，准备开机 */
        if (heldMs >= POWER_MODE_HOLD_MS)
        {
            /* 等待用户松开按键，避免长按状态影响后续面板按键扫描 */
            while (GPIO_PinRead(GPIO1, POWER_MODE_PIN) != 0U)
            {
                SDK_DelayAtLeastUs(1000U, SystemCoreClock);
            }
            /* 退出开机判定循环，继续执行 main() 后面的初始化和任务创建 */
            break;
        }

        /* 按住时间不足（短按）：不做处理，回到循环继续休眠等待 */
    }

    /* 开机成功：后续不再需要 WUU 唤醒，关闭并清理 WUU0 中断状态 */
    DisableIRQ(WUU0_IRQn);
    WUU_ClearExternalWakeupPinsConfig(WUU0, POWER_MODE_WAKE_INPUT);
    WUU_ClearExternalWakeupPinFlag(WUU0, POWER_MODE_WAKE_INPUT);
    NVIC_ClearPendingIRQ(WUU0_IRQn);
}

int main(void)
{

    /* 1. 保持在复位默认的 MD 低功耗电压域，仅初始化唤醒所需引脚 */
    Power_PreInitPins();

    /* 2. 进入 Deep Sleep 循环检测 P1_4 长按，未达到长按时间前一直停留在此函数内 */
    Power_Init();

    /* 3. 确认长按开机后，再初始化 180MHz 主频、UART、I2C、CANFD 等全部外设 */
    BOARD_InitHardware();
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

    /* CANFD 任务：周期发送 48 字节 CANFD 测试报文 */
    if (!CANFD_TaskCreate())
    {
        PRINTF("CANFD task creation failed!\r\n");
        for (;;)
        {
        }
    }

    vTaskStartScheduler();
    for (;;)
    {
    }
}
