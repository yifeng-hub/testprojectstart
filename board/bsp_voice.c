#include "bsp_voice.h"
#include "fsl_common.h"
#include "fsl_clock.h"
#include "fsl_port.h"
#include "fsl_gpio.h"

/* 硬件引脚映射（严格对应 X1_NXP_1114 原理图与 Config Tools 配置） */
#define VOICE_CTRL_PORT         PORT0
#define VOICE_CTRL_GPIO         GPIO0
#define VOICE_EN_PIN            3U      /* P0_3  (Pin 52): EN_3V3_Voice (0=开启, 1=关闭) */
#define VOICE_CLK_DATA_PIN      17U     /* P0_17 (Pin 55): WTN6040_CLK&DATA (接 PA1) */
#define VOICE_DATA_PIN          16U     /* P0_16 (Pin 54): WTN6040_DATA     (接 PA0) */

#define VOICE_BUSY_PORT         PORT1
#define VOICE_BUSY_GPIO         GPIO1
#define VOICE_BUSY_PIN          0U      /* P1_0  (Pin 56): WTN6040_BUSY     (接 PA2, 禁上下拉) */

#define VOICE_DELAY_US(us)      SDK_DelayAtLeastUs((us), SystemCoreClock)

static bool s_voice_powered = false;

/**
 * @brief 发送单字节串行指令（兼容一线/两线模式，位传输期间屏蔽中断保证脉宽精度）
 */
static void voice_send_byte(uint8_t data)
{
    if (!s_voice_powered)
    {
        return;
    }

#if (VOICE_USE_2WIRE == 0U)
    /* ================= 一线串口时序（PA1 = DATA） =================
     * 1. 先拉高 5ms（兼容空闲拉低状态）并拉低 5ms 作为起始引导头
     * 2. LSB 在先发送 8 位：数据 1 = 600us 高 + 200us 低；数据 0 = 200us 高 + 600us 低
     * 3. 结束后拉高数据线并保持 >= 2ms
     */
    GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 1U);
    VOICE_DELAY_US(5000U);

    GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 0U);
    VOICE_DELAY_US(5000U);

    uint32_t primask = DisableGlobalIRQ();
    for (uint8_t i = 0U; i < 8U; i++)
    {
        if ((data & 0x01U) != 0U)
        {
            GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 1U);
            VOICE_DELAY_US(600U);
            GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 0U);
            VOICE_DELAY_US(200U);
        }
        else
        {
            GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 1U);
            VOICE_DELAY_US(200U);
            GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 0U);
            VOICE_DELAY_US(600U);
        }
        data >>= 1U;
    }
    GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 1U);
    EnableGlobalIRQ(primask);

    VOICE_DELAY_US(2500U);

#else
    /* ================= 两线串口时序（PA1 = CLK, PA0 = DATA） =================
     * 1. CLK/DATA 先拉高 5ms 唤醒，再拉低 CLK 5ms 作为起始引导头
     * 2. LSB 在先发送 8 位：CLK 下降沿准备数据，延时 300us 后上升沿锁存，再延时 300us
     * 3. 结束后拉高 CLK 和 DATA >= 2ms
     */
    GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 1U);
    GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_DATA_PIN, 1U);
    VOICE_DELAY_US(5000U);

    GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 0U);
    VOICE_DELAY_US(5000U);

    uint32_t primask = DisableGlobalIRQ();
    for (uint8_t i = 0U; i < 8U; i++)
    {
        GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_DATA_PIN, (data & 0x01U));
        GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 0U);
        VOICE_DELAY_US(300U);
        GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 1U);
        VOICE_DELAY_US(300U);
        data >>= 1U;
    }
    GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_DATA_PIN, 1U);
    GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 1U);
    EnableGlobalIRQ(primask);

    VOICE_DELAY_US(2500U);
#endif
}

void BSP_Voice_SetPower(bool enable)
{
    if (enable)
    {
        if (!s_voice_powered)
        {
            /* P0_3 写 0 导通 PNP 三极管 Q6，开启 +3.3V_Voice */
            GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_EN_PIN, 0U);
            GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 1U);
            GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_DATA_PIN, 1U);

            /* 规格书要求：上电初始化约需 100ms（功放建立约 61ms），期间不响应指令 */
            VOICE_DELAY_US(120000U);
            s_voice_powered = true;
        }
    }
    else
    {
        /* 断电前将通讯脚拉低，防止通过 IO 口向断电芯片产生倒灌电流 */
        GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, 0U);
        GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_DATA_PIN, 0U);

        /* P0_3 写 1 关闭 +3.3V_Voice 供电 */
        GPIO_PinWrite(VOICE_CTRL_GPIO, VOICE_EN_PIN, 1U);
        s_voice_powered = false;
    }
}

void BSP_Voice_Init(void)
{
    const gpio_pin_config_t outHigh = {kGPIO_DigitalOutput, 1U};
    const gpio_pin_config_t outLow  = {kGPIO_DigitalOutput, 0U};
    const gpio_pin_config_t inPin   = {kGPIO_DigitalInput, 0U};

    /* 规格书严禁给 PA2(BUSY) 开启上下拉电阻，必须配置为 PullDisable */
    const port_pin_config_t busyPad = {
        .pullSelect      = kPORT_PullDisable,
        .slewRate        = kPORT_SlowSlewRate,
        .openDrainEnable = kPORT_OpenDrainDisable,
        .driveStrength   = kPORT_LowDriveStrength,
        .mux             = kPORT_MuxAlt0,
        .inputBuffer     = kPORT_InputBufferEnable,
    };

    CLOCK_EnableClock(kCLOCK_GatePORT0);
    CLOCK_EnableClock(kCLOCK_GateGPIO0);
    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    RESET_ReleasePeripheralReset(kPORT0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);

    /* 1. 配置 P0_3 (EN_3V3_Voice)，初始输出 1（先保持断电状态） */
    PORT_SetPinMux(VOICE_CTRL_PORT, VOICE_EN_PIN, kPORT_MuxAlt0);
    GPIO_PinInit(VOICE_CTRL_GPIO, VOICE_EN_PIN, &outHigh);

    /* 2. 配置 P1_0 (WTN6040_BUSY)，无上下拉数字输入 */
    PORT_SetPinConfig(VOICE_BUSY_PORT, VOICE_BUSY_PIN, &busyPad);
    GPIO_PinInit(VOICE_BUSY_GPIO, VOICE_BUSY_PIN, &inPin);

    /* 3. 配置 P0_17 (CLK&DATA) 与 P0_16 (DATA) 为推挽输出，初始低电平防倒灌 */
    PORT_SetPinMux(VOICE_CTRL_PORT, VOICE_CLK_DATA_PIN, kPORT_MuxAlt0);
    PORT_SetPinMux(VOICE_CTRL_PORT, VOICE_DATA_PIN, kPORT_MuxAlt0);
    GPIO_PinInit(VOICE_CTRL_GPIO, VOICE_CLK_DATA_PIN, &outLow);
    GPIO_PinInit(VOICE_CTRL_GPIO, VOICE_DATA_PIN, &outLow);

    /* 4. 开启语音模块电源并等待初始化稳定 */
    //BSP_Voice_SetPower(true);
}

bool BSP_Voice_IsBusy(void)
{
    if (!s_voice_powered)
    {
        return false;
    }
    /* PA2 播放时为高电平(1)，空闲为低电平(0) */
    return (GPIO_PinRead(VOICE_BUSY_GPIO, VOICE_BUSY_PIN) != 0U);
}

void BSP_Voice_Play(uint8_t addr)
{
    if (addr <= VOICE_ADDR_MAX)
    {
        voice_send_byte(addr);
        /* 规格书要求：两条地址指令时间间隔需大于 4ms */
        VOICE_DELAY_US(5000U);
    }
}

bool BSP_Voice_PlayWait(uint8_t addr, uint32_t timeout_ms)
{
    BSP_Voice_Play(addr);

    if (timeout_ms == 0U)
    {
        return true;
    }

    /* 发码后等待芯片拉高 BUSY（最多等 30ms 启动响应） */
    uint32_t wait_start = 0U;
    while (!BSP_Voice_IsBusy() && (wait_start < 30U))
    {
        VOICE_DELAY_US(1000U);
        wait_start++;
    }

    /* 等待 BUSY 恢复为低电平（播报完成） */
    uint32_t elapsed = 0U;
    while (BSP_Voice_IsBusy())
    {
        if (elapsed >= timeout_ms)
        {
            return false;
        }
        VOICE_DELAY_US(1000U);
        elapsed++;
    }

    return true;
}

void BSP_Voice_PlayCombo(const uint8_t *addr_list, uint8_t count)
{
    if ((addr_list == NULL) || (count == 0U))
    {
        return;
    }

    if (count > VOICE_COMBO_MAX_COUNT)
    {
        count = VOICE_COMBO_MAX_COUNT;
    }

    for (uint8_t i = 0U; i < count; i++)
    {
        if (addr_list[i] <= VOICE_ADDR_MAX)
        {
            voice_send_byte(VOICE_CMD_COMBO);
            VOICE_DELAY_US(2000U); /* 规格书要求：F3 与地址之间需加 2ms 延时 */
            voice_send_byte(addr_list[i]);
            VOICE_DELAY_US(5000U); /* 每组连码之后延时 5ms 再发下一组 */
        }
    }
}

void BSP_Voice_SetVolume(uint8_t vol)
{
    if (vol <= 0x0FU)
    {
        vol = (uint8_t)(VOICE_CMD_VOL_MIN + vol);
    }

    if ((vol >= VOICE_CMD_VOL_MIN) && (vol <= VOICE_CMD_VOL_MAX))
    {
        voice_send_byte(vol);
        VOICE_DELAY_US(5000U);
    }
}

void BSP_Voice_LoopCurrent(void)
{
    voice_send_byte(VOICE_CMD_LOOP);
    VOICE_DELAY_US(5000U);
}

void BSP_Voice_Stop(void)
{
    voice_send_byte(VOICE_CMD_STOP);
    VOICE_DELAY_US(5000U);
}