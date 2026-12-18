#include "bsp_voice.h"

#include "fsl_common.h"
#include "fsl_gpio.h"
#include "pin_mux.h"

/* 上电等待时间：官方100ms，这里留有余量20ms。 */
#define VOICE_POWER_ON_DELAY_US (120000U)

/* 发送前唤醒和准备：保持高电平5ms。 */
#define VOICE_WAKE_HIGH_US (5000U)

/* 起始信号为低电平5ms。 */
#define VOICE_START_LOW_US (5000U)

/* 数据位的短脉冲时间。 */
#define VOICE_SHORT_PULSE_US (200U)

/* 数据位的长脉冲时间。 */
#define VOICE_LONG_PULSE_US (600U)

/* 发送结束后保持高电平5ms，满足普通地址命令间隔大于4ms。 */
#define VOICE_COMMAND_GAP_US (5000U)

/* 停止播放命令。 */
#define VOICE_COMMAND_STOP (0xFEU)

/* 音量命令起始值：0xE0～0xEF对应0～15级音量。 */
#define VOICE_COMMAND_VOLUME_BASE (0xE0U)

static bool s_voice_initialized = false;
static bool s_voice_powered = false;

/**
 * @brief 忙等待。
 * 允许被中断和高优先级任务抢占。
 */
static void voice_delay_us(uint32_t us)
{
    SDK_DelayAtLeastUs(us, SystemCoreClock);
}

/** 设置一线通信输出电平：P0_17。 */
static void voice_set_data(uint8_t level)
{
    GPIO_PinWrite(BOARD_VOICE_DATA_GPIO,
                  BOARD_VOICE_DATA_PIN,
                  level);
}

/** 初始化语音模块连接引脚。 */
int32_t bsp_voice_init(void)
{
    /* 判断初始化状态标志位，避免重复初始化。 */
    if (s_voice_initialized)
    {
        return BSP_VOICE_OK;
    }

    /* 默认语音模块电源关闭，通信输出为低。 */
    BOARD_InitVoicePins();

    s_voice_powered = false;
    s_voice_initialized = true;

    return BSP_VOICE_OK;
}

/** 开启或关闭语音模块电源。 */
int32_t bsp_voice_power(bool enable)
{
    if (!s_voice_initialized)
    {
        return -(int32_t)BSP_VOICE_ERR_NOT_INIT;
    }

    if (enable)
    {
        /* 已开启时不重复上电。 */
        if (s_voice_powered)
        {
            return BSP_VOICE_OK;
        }

        /* 开启电源前通信输出为低。 */
        voice_set_data(0U);

        /* EN_3V3_Voice低电平有效，输出0开启。 */
        GPIO_PinWrite(BOARD_VOICE_POWER_GPIO,
                      BOARD_VOICE_POWER_PIN,
                      0U);

        /* 等待芯片完成上电初始化，此期间不发送命令。 */
        voice_delay_us(VOICE_POWER_ON_DELAY_US);

        /* 上电完成，通信线置为高电平空闲状态。 */
        voice_set_data(1U);
        s_voice_powered = true;
    }
    else
    {
        /* 先拉低通信输出。 */
        voice_set_data(0U);

        /* 输出1，关闭语音3.3V供电。 */
        GPIO_PinWrite(BOARD_VOICE_POWER_GPIO,
                      BOARD_VOICE_POWER_PIN,
                      1U);

        s_voice_powered = false;
    }

    return BSP_VOICE_OK;
}

/**
* @brief 同步发送一个一线命令字节。(阻塞，在发命令时不能被打断)
 * 顺序：唤醒高电平、起始低电平、8位数据、结束高电平。
 * 低位先发，每一位均为高电平在前、低电平在后。
 */
int32_t bsp_voice_send_command(uint8_t command)
{
    uint32_t bit_index;
    uint32_t primask;  

    if (!s_voice_initialized)
    {
        return -(int32_t)BSP_VOICE_ERR_NOT_INIT;
    }

    if (!s_voice_powered)
    {
        return -(int32_t)BSP_VOICE_ERR_POWER_OFF;
    }

    /* 保持高电平5ms，保证唤醒和发送准备时间。 */
    voice_set_data(1U);
    voice_delay_us(VOICE_WAKE_HIGH_US);

    /* 低电平5ms作为本字节的起始信号。 */
    voice_set_data(0U);
    voice_delay_us(VOICE_START_LOW_US);
    
    primask = DisableGlobalIRQ();

    /* 发送8位，从bit0开始。 */
    for (bit_index = 0U; bit_index < 8U; bit_index++)
    {
        /* 每个数据位都先输出高电平。 */
        voice_set_data(1U);

        if ((command & 0x01U) != 0U)
        {
            /* 数据1：高600us，低200us。 */
            voice_delay_us(VOICE_LONG_PULSE_US);
            voice_set_data(0U);
            voice_delay_us(VOICE_SHORT_PULSE_US);
        }
        else
        {
            /* 数据0：高200us，低600us。 */
            voice_delay_us(VOICE_SHORT_PULSE_US);
            voice_set_data(0U);
            voice_delay_us(VOICE_LONG_PULSE_US);
        }

        /* 将下一个待发送位移动到bit0。 */
        command = (uint8_t)(command >> 1U);
    }

    /* 恢复高电平空闲，并保留命令间隔。 */
    voice_set_data(1U);
    
    EnableGlobalIRQ(primask);
    
    voice_delay_us(VOICE_COMMAND_GAP_US);

    return BSP_VOICE_OK;
}

/** 播放指定地址的语音。 */
int32_t bsp_voice_play(uint8_t address)
{
    if (address > BSP_VOICE_MAX_ADDRESS)
    {
        return -(int32_t)BSP_VOICE_ERR_PARAM;
    }

    return bsp_voice_send_command(address);
}

/** 停止当前语音。 */
int32_t bsp_voice_stop(void)
{
    return bsp_voice_send_command(VOICE_COMMAND_STOP);
}

/** 设置音量。 */
int32_t bsp_voice_set_volume(uint8_t level)
{
    if (level > BSP_VOICE_MAX_VOLUME)
    {
        return -(int32_t)BSP_VOICE_ERR_PARAM;
    }

    /* 将0～15级音量转换成0xE0～0xEF命令。 */
    return bsp_voice_send_command(
        (uint8_t)(VOICE_COMMAND_VOLUME_BASE + level));
}

/** 读取语音芯片的BUSY信号。 */
bool bsp_voice_is_playing(void)
{
    if ((!s_voice_initialized) || (!s_voice_powered))
    {
        return false;
    }

    /* 高电平表示播放，低电平表示空闲。 */
    return (GPIO_PinRead(BOARD_VOICE_BUSY_GPIO,
                         BOARD_VOICE_BUSY_PIN) != 0U);
}
