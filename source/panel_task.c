#include "panel_task.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include "battery_gauge.h"

/* ======================== 硬件引脚与显示常量 ======================== */
#define PANEL_MODE_PIN        4U              /* 模式切换按键引脚 (GPIO1_4) */
#define PANEL_PLUS_PIN        5U              /* 挡位加按键引脚 (GPIO1_5) */
#define PANEL_MINUS_PIN       6U              /* 挡位减按键引脚 (GPIO1_6) */
#define PANEL_CLOCK_PIN       1U              /* C8720 串行时钟引脚 (GPIO3_1) */
#define PANEL_DATA_PIN        6U              /* C8720 串行数据引脚 (GPIO3_6) */
#define PANEL_PAUSE_US        2U              /* 模拟串行时序半周期延时 (us) */

/* 按键位掩码 */
#define PANEL_KEY_MODE        (1U << 0U)
#define PANEL_KEY_PLUS        (1U << 1U)
#define PANEL_KEY_MINUS       (1U << 2U)

/* 显示与挡位参数 */
#define PANEL_DISPLAY_SIZE    (12U * 8U)      /* C8720 显存帧长度：96 字节 */
#define PANEL_RGB_COUNT       3U              /* 每组灯占 3 字节 (B, G, R) */
#define PANEL_MIN_GEAR        1U              /* 最小挡位 */
#define PANEL_MAX_GEAR        8U              /* 最大挡位 */
#define PANEL_DEFAULT_GEAR    5U              /* 上电默认挡位 */

/* 任务与交互周期 (ms) */
#define PANEL_PERIOD_MS       10U             /* 主任务轮询周期 */
#define PANEL_POWER_SETTLE_MS 50U             /* 上电等待面板供电稳定时间 */
#define PANEL_DEBOUNCE_MS     20U             /* 按键消抖时间 */
#define PANEL_REFRESH_MS      1000U           /* 面板保底刷新周期 */
#define BATTERY_SAMPLE_MS     1000U           /* 电量计采样周期 */

/* C8720 串行协议帧头与命令字 */
#define C8720_HEAD_FIRST      0x5AU
#define C8720_HEAD_SECOND     0xFFU
#define C8720_CMD_CONFIG      0x01U           /* 写配置寄存器 */
#define C8720_CMD_WRITE_DATA  0x02U           /* 写显存数据 */
#define C8720_CMD_UPDATE      0x04U           /* 锁存并刷新显示 */
#define C8720_CMD_RESET       0x0BU           /* 芯片软复位 */

/* C8720 初始化配置参数 */
static const uint8_t s_c8720_config[] = {
    (1U << 7U) | (1U << 6U) | 63U,                             /* SEG11/12 使能, 驱动电流 38mA */
    (7U << 2U) | (1U << 0U),                                   /* 8 路扫描, 自动更新 */
    (1U << 7U) | (3U << 4U) | (1U << 3U) | (1U << 2U) | 1U,    /* 内部 8MHz, 输出使能, 消影, 8T 消隐 */
    (1U << 1U),                                                /* 上电复位标志 */
};

/* 8 挡位与 5 格电量对应的 C8720 LED 灯组索引（与硬件布线一一对应） */
static const uint8_t s_gear_groups[PANEL_MAX_GEAR] = {2U, 10U, 6U, 8U, 16U, 12U, 4U, 0U};
static const uint8_t s_battery_groups[]            = {9U, 17U, 13U, 5U, 1U};
static const uint8_t s_battery_thresholds[]        = {0U, 40U, 60U, 80U, 90U}; /* 各格电量点亮阈值 (%) */

/* 全局状态变量：方便在 Keil Watch 窗口直接监控 */
panel_mode_t g_panel_mode = Soft_Mode;
uint8_t g_panel_gear      = PANEL_DEFAULT_GEAR;

static uint8_t s_frame[PANEL_DISPLAY_SIZE];      /* 当前待发送显示帧 */
static uint8_t s_prev_frame[PANEL_DISPLAY_SIZE]; /* 上一次已发送显示帧，用于变化检测 */

/* ======================== 底层 IO（按键 & C8720） ======================== */

/**
 * @brief 读取面板三个按键的当前电平状态
 * @return 按键位掩码组合（PANEL_KEY_MODE / PANEL_KEY_PLUS / PANEL_KEY_MINUS）
 */
static uint8_t panel_read_keys(void)
{
    const uint32_t levels = GPIO1->PDIR;
    uint8_t keys = 0U;

    if ((levels & (1UL << PANEL_MODE_PIN)) != 0U)  { keys |= PANEL_KEY_MODE; }
    if ((levels & (1UL << PANEL_PLUS_PIN)) != 0U)  { keys |= PANEL_KEY_PLUS; }
    if ((levels & (1UL << PANEL_MINUS_PIN)) != 0U) { keys |= PANEL_KEY_MINUS; }
    return keys;
}

/**
 * @brief 通过 GPIO 模拟单向串行时序，向 C8720 发送 1 个字节（高位先行）
 */
static void c8720_write_byte(uint8_t value)
{
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        GPIO_PinWrite(GPIO3, PANEL_DATA_PIN, ((value & 0x80U) != 0U) ? 1U : 0U);
        SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
        GPIO_PortSet(GPIO3, 1UL << PANEL_CLOCK_PIN);   /* 时钟上升沿锁存数据 */
        SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
        GPIO_PortClear(GPIO3, 1UL << PANEL_CLOCK_PIN);
        value <<= 1U;
    }
}

/**
 * @brief 向 C8720 发送命令帧（帧头 0x5A 0xFF + 命令字 + 校验和）
 */
static void c8720_write_cmd(uint8_t cmd)
{
    c8720_write_byte(C8720_HEAD_FIRST);
    c8720_write_byte(C8720_HEAD_SECOND);
    c8720_write_byte(cmd);
    c8720_write_byte((uint8_t)(C8720_HEAD_FIRST + C8720_HEAD_SECOND + cmd));
}

/**
 * @brief 向 C8720 发送数据块，并在末尾附加 8 位累加校验和
 */
static void c8720_write_block(const uint8_t *data, uint8_t length)
{
    uint8_t sum = 0U;
    for (uint8_t i = 0U; i < length; i++)
    {
        c8720_write_byte(data[i]);
        sum = (uint8_t)(sum + data[i]);
    }
    c8720_write_byte(sum);
}

/**
 * @brief 下发 C8720 配置参数
 */
static void c8720_write_config(void)
{
    c8720_write_cmd(C8720_CMD_CONFIG);
    c8720_write_block(s_c8720_config, (uint8_t)sizeof(s_c8720_config));
}

/**
 * @brief 复位并初始化 C8720 显示驱动芯片
 */
static void panel_init_display(void)
{
    c8720_write_cmd(C8720_CMD_RESET);
    SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
    c8720_write_config();
}

/**
 * @brief 将完整 96 字节显示帧写入 C8720 并触发刷新
 */
static void panel_write_display(const uint8_t display[PANEL_DISPLAY_SIZE])
{
    c8720_write_config();
    c8720_write_cmd(C8720_CMD_WRITE_DATA);
    c8720_write_block(display, PANEL_DISPLAY_SIZE);
    c8720_write_cmd(C8720_CMD_UPDATE);

    /* 发送更新命令后补一个时钟脉冲，确保 C8720 完成锁存 */
    SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
    GPIO_PortSet(GPIO3, 1UL << PANEL_CLOCK_PIN);
    SDK_DelayAtLeastUs(PANEL_PAUSE_US, SystemCoreClock);
    GPIO_PortClear(GPIO3, 1UL << PANEL_CLOCK_PIN);
}

/**
 * @brief 执行关机动作：熄灭面板、切断语音供电、等待按键释放后复位进入 Deep Sleep
 */
static void panel_shutdown_to_deepsleep(void)
{
    /* 1. 清空显存并复位 C8720（因为休眠时 P1_7 仍需拉低给按键供电，必须先软件关灯） */
    memset(s_frame, 0, PANEL_DISPLAY_SIZE);
    panel_write_display(s_frame);
    c8720_write_cmd(C8720_CMD_RESET);

    /* 3. 阻塞等待用户松开 Mode 键，避免系统复位后立即被 Power_Init() 判定为长按开机 */
    while ((GPIO1->PDIR & (1UL << PANEL_MODE_PIN)) != 0U)
    {
        vTaskDelay(pdMS_TO_TICKS(10U));
    }
    vTaskDelay(pdMS_TO_TICKS(50U)); /* 松手后留 50ms 消抖裕量 */

    /* 4. 触发芯片软复位：硬件自动降回 1.0V MD 模式，重新进入 main() -> Power_Init() 深睡 */
    NVIC_SystemReset();
}

/* ======================== UI 逻辑与组帧 ======================== */
/**
 * @brief 对按键输入进行 20ms 消抖，并在按下沿更新模式或挡位
 * @param keys   当前读取到的原始按键掩码
 * @param now_ms 当前系统毫秒时间戳
 * @note  - Mode 键：短按（<2s）松开时切换模式；持续按住达到 2s 立即关机
 *        - 加/减键：稳定按下沿调节挡位
 */
static void panel_process_keys(uint8_t keys, uint32_t now_ms)
{
    static uint8_t s_raw_keys         = 0U;
    static uint8_t s_stable_keys      = 0U;
    static uint32_t s_debounce        = 0U;
    static bool s_mode_pressing       = false;
    static bool s_mode_long_triggered = false;
    static uint32_t s_mode_press_ms   = 0U;

    /* 1. 原始电平变化则重置消抖计时 */
    if (keys != s_raw_keys)
    {
        s_raw_keys = keys;
        s_debounce = now_ms;
    }

    /* 2. 达到消抖时间后，处理状态边沿变化 */
    if (((uint32_t)(now_ms - s_debounce) >= PANEL_DEBOUNCE_MS) && (keys != s_stable_keys))
    {
        const uint8_t prev_keys = s_stable_keys;
        s_stable_keys = keys;

        if (keys == PANEL_KEY_MODE)
        {
            /* Mode 键刚按下：记录按下时刻，暂不切换模式 */
            s_mode_pressing       = true;
            s_mode_long_triggered = false;
            s_mode_press_ms       = now_ms;
        }
        else if ((keys == 0U) && (prev_keys == PANEL_KEY_MODE))
        {
            /* Mode 键松开：若按住时间不足 2s，则执行正常的模式切换 */
            if (s_mode_pressing && !s_mode_long_triggered)
            {
                g_panel_mode = (g_panel_mode == Soft_Mode) ? Strong : Soft_Mode;
            }
            s_mode_pressing = false;
        }
        else
        {
            /* 其他组合键或加/减键按下，取消 Mode 单键计时 */
            s_mode_pressing = false;

            if ((keys == PANEL_KEY_PLUS) && (g_panel_gear < PANEL_MAX_GEAR))
            {
                g_panel_gear++;
            }
            else if ((keys == PANEL_KEY_MINUS) && (g_panel_gear > PANEL_MIN_GEAR))
            {
                g_panel_gear--;
            }
        }
    }

    /* 3. Mode 键持续按住期间，实时判断是否达到 2000ms 关机阈值 */
    if (s_mode_pressing && !s_mode_long_triggered && (s_stable_keys == PANEL_KEY_MODE))
    {
        if ((uint32_t)(now_ms - s_mode_press_ms) >= 2000U)
        {
            s_mode_long_triggered = true;
            panel_shutdown_to_deepsleep();
        }
    }
}

/**
 * @brief 根据当前模式、挡位与电量状态构建 96 字节 LED 显示帧
 * @param display 输出缓冲区（96 字节）
 * @param now_ms  当前系统毫秒时间戳（用于低电量 500ms 闪烁控制）
 */
static void panel_build_frame(uint8_t display[PANEL_DISPLAY_SIZE], uint32_t now_ms)
{
    /* 模式颜色：Soft_Mode 为蓝色 (B=255, G=0, R=0)；Strong 为红色 (B=0, G=0, R=255) */
    const uint8_t b = (g_panel_mode == Soft_Mode) ? 255U : 0U;
    const uint8_t g = 0U;
    const uint8_t r = (g_panel_mode == Soft_Mode) ? 0U   : 255U;

    memset(display, 0, PANEL_DISPLAY_SIZE);

    /* 1. 填充挡位指示灯（按当前挡位依次点亮对应灯组） */
    for (uint8_t i = 0U; i < g_panel_gear; i++)
    {
        const uint8_t base = s_gear_groups[i] * PANEL_RGB_COUNT;
        display[base]      = b;
        display[base + 1U] = g;
        display[base + 2U] = r;
    }

    /* 2. 填充电池电量指示灯（浅绿色；电量 <10% 时以 500ms 周期闪烁） */
    const uint8_t percent = (g_battery.percent > 100U) ? 100U : g_battery.percent;
    const bool show_batt  = g_battery.valid && ((percent >= 10U) || (((now_ms / 500U) % 2U) == 0U));
    if (show_batt)
    {
        for (uint8_t i = 0U; i < sizeof(s_battery_groups); i++)
        {
            if (percent < s_battery_thresholds[i])
            {
                break;
            }
            const uint8_t base = s_battery_groups[i] * PANEL_RGB_COUNT;
            display[base]      = 25U;
            display[base + 1U] = 255U;
            display[base + 2U] = 25U;
        }
    }
}

/* ======================== FreeRTOS 主任务 ======================== */

/**
 * @brief 获取当前系统运行时间 (ms)
 */
static uint32_t panel_now_ms(void)
{
    return (uint32_t)((uint64_t)xTaskGetTickCount() * 1000U / configTICK_RATE_HZ);
}

/**
 * @brief 面板控制主任务：10ms 周期扫描按键、1s 周期采电量并按需刷新 LED 显示
 */
static void panel_task(void *argument)
{
    (void)argument;

    /* 1. 上电初始化：等待供电稳定、初始化显示与电量计并首次刷屏 */
    vTaskDelay(pdMS_TO_TICKS(PANEL_POWER_SETTLE_MS));
    panel_init_display();
    BatteryGauge_Init();
    (void)BatteryGauge_Sample();

    uint32_t last_sample  = panel_now_ms();
    uint32_t last_refresh = last_sample;
    panel_build_frame(s_frame, last_refresh);
    panel_write_display(s_frame);
    memcpy(s_prev_frame, s_frame, sizeof(s_frame));

    TickType_t wake = xTaskGetTickCount();

    /* 2. 周期主循环（固定 10ms 周期） */
    for (;;)
    {
        const uint32_t now = panel_now_ms();

        /* 每 1000ms 采样一次 BQ4050 剩余电量 */
        if ((uint32_t)(now - last_sample) >= BATTERY_SAMPLE_MS)
        {
            (void)BatteryGauge_Sample();
            last_sample = now;
        }

        /* 按键扫描消抖并生成最新显示帧 */
        panel_process_keys(panel_read_keys(), now);
        panel_build_frame(s_frame, now);

        /* 帧内容变化（按键/电量/低电闪烁）或达到 1000ms 保底周期时刷新显示 */
        if ((memcmp(s_frame, s_prev_frame, sizeof(s_frame)) != 0) || ((uint32_t)(now - last_refresh) >= PANEL_REFRESH_MS))
        {
            panel_write_display(s_frame);
            memcpy(s_prev_frame, s_frame, sizeof(s_frame));
            last_refresh = now;
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(PANEL_PERIOD_MS));
    }
}

/**
 * @brief 创建面板 FreeRTOS 任务
 * @return 创建成功返回 true，否则返回 false
 */
bool Panel_TaskCreate(void)
{
    return xTaskCreate(panel_task, "Panel", 384U, NULL, tskIDLE_PRIORITY + 1U, NULL) == pdPASS;
}
