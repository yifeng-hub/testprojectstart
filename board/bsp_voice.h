#ifndef BSP_VOICE_H_
#define BSP_VOICE_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 通讯模式选择：
 * 0U = 一线串口模式（默认，仅用 P0_17 作 DATA 线）
 * 1U = 两线串口模式（P0_17 作 CLK 线，P0_16 作 DATA 线）
 */
#define VOICE_USE_2WIRE         0U

/* 语音地址与指令码定义（依据 WTN6040FP-14S 规格书） */
#define VOICE_ADDR_MAX          0xDFU   /* 最大支持 224 段语音（0x00 ~ 0xDF） */
#define VOICE_COMBO_MAX_COUNT   10U     /* 连码组合单次最多支持 10 组内容 */

#define VOICE_CMD_VOL_MIN       0xE0U   /* 最小音量（第 0 级） */
#define VOICE_CMD_VOL_MAX       0xEFU   /* 最大音量（第 15 级，共 16 级） */
#define VOICE_CMD_LOOP          0xF2U   /* 循环播放当前语音 */
#define VOICE_CMD_COMBO         0xF3U   /* 连码播放引导码 */
#define VOICE_CMD_SILENCE       0xF8U   /* 插入静音引导码（参数单位：10ms） */
#define VOICE_CMD_STOP          0xFEU   /* 停止播放当前语音 */

/**
 * @brief 初始化语音模块引脚与电源（自动开启 +3.3V_Voice 并延时 120ms 等待芯片就绪）
 */
void BSP_Voice_Init(void);

/**
 * @brief 控制语音芯片供电开关（进入 Deep Sleep 前调用 false 可彻底切断功放与芯片功耗）
 * @param enable true: 拉低 P0_3 开启供电并等待 120ms 初始化; false: 拉低通讯脚防倒灌并切断供电
 */
void BSP_Voice_SetPower(bool enable);

/**
 * @brief 查询语音芯片当前是否正在播报
 * @return true: 正在播报（BUSY 为高电平）; false: 空闲（BUSY 为低电平）
 */
bool BSP_Voice_IsBusy(void);

/**
 * @brief 异步触发播报指定地址语音（发码后立即返回，不等待播报结束）
 * @param addr 语音段地址（0x00 ~ 0xDF，对应上位机地址列表 000H ~ 0DFH）
 */
void BSP_Voice_Play(uint8_t addr);

/**
 * @brief 阻塞播报指定地址语音，直到芯片播报完成（BUSY 恢复低电平）或超时
 * @param addr 语音段地址（0x00 ~ 0xDF）
 * @param timeout_ms 最大等待时间（毫秒），传入 0 则不等待
 * @return true: 播报正常结束; false: 等待超时
 */
bool BSP_Voice_PlayWait(uint8_t addr, uint32_t timeout_ms);

/**
 * @brief 连码组合播报多段语音（芯片内部自动依次衔接播放，最多 10 段）
 * @param addr_list 语音地址数组指针（元素范围 0x00 ~ 0xDF）
 * @param count 语音段数量（1 ~ 10）
 */
void BSP_Voice_PlayCombo(const uint8_t *addr_list, uint8_t count);

/**
 * @brief 调节输出音量（共 16 级）
 * @param vol 传入 0~15（自动映射为 0xE0~0xEF），或直接传入 0xE0~0xEF
 */
void BSP_Voice_SetVolume(uint8_t vol);

/**
 * @brief 循环播放当前正在播报或刚播报完的语音（可被新播放指令或 Stop 打断）
 */
void BSP_Voice_LoopCurrent(void);

/**
 * @brief 立即停止当前语音播报
 */
void BSP_Voice_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_VOICE_H_ */