#ifndef BSP_VOICE_H
#define BSP_VOICE_H

#include <stdbool.h>
#include <stdint.h>

#if defined(__cplusplus)
extern "C" {
#endif

/** 操作成功。 */
#define BSP_VOICE_OK (0)

/** 最大语音地址，对应第223段语音。 */
#define BSP_VOICE_MAX_ADDRESS (0xDFU)

/** 最大音量等级。 */
#define BSP_VOICE_MAX_VOLUME (15U)

/** 接口失败时返回对应错误码的负数。 */
typedef enum
{
    BSP_VOICE_ERR_PARAM = 1,     /**< 参数不合法。 */
    BSP_VOICE_ERR_NOT_INIT = 2,  /**< BSP尚未初始化。 */
    BSP_VOICE_ERR_POWER_OFF = 3  /**< 语音模块电源未开启。 */
} bsp_voice_error_t;

/**
 * @brief 初始化语音模块GPIO。
 *
 * 初始化后默认关闭语音模块电源，不自动播放。
 * 应在任务开始使用语音接口之前调用。
 */
int32_t bsp_voice_init(void);

/**
 * @brief 控制语音模块电源开关。
 */
int32_t bsp_voice_power(bool enable);

/**
 * @brief 同步发送一个原始命令字节。
 *不得在中断中调用。
 */
int32_t bsp_voice_send_command(uint8_t command);

/**
 * @brief 播放指定地址的语音，address范围为0x00～0xDF。
 */
int32_t bsp_voice_play(uint8_t address);

/** 停止当前播放，发送0xFE命令。 */
int32_t bsp_voice_stop(void);

/** 设置音量，level范围为0～15，0为最低，15为最高。 */
int32_t bsp_voice_set_volume(uint8_t level);

/**
 * @brief 读取语音播放状态。
 * true：BUSY为高，表示正在播放。
 * false：BUSY为低，或BSP尚未初始化、逻辑电源未开启。
 */
bool bsp_voice_is_playing(void);

#if defined(__cplusplus)
}
#endif

#endif /* BSP_VOICE_H */
