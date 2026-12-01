/*
 * IMU 采集 FreeRTOS 任务。
 *
 * 参照 S2 的 IMU_TaskCreate 结构（初始化失败自动重连、连续错误退出采样），
 * 但移除了对 CANFD / NN 模式识别的依赖：本任务只维护 g_imu 状态。
 */
#include "imu_task.h"
#include "imu.h"

#include "FreeRTOS.h"
#include "task.h"

/* 任务参数 */
#define IMU_TASK_STACK       512U                    /* 仅需少量栈：阻塞式 I2C，无大局部数组 */
#define IMU_TASK_PRIORITY    (tskIDLE_PRIORITY + 2U) /* 高于 Panel(+1)，保证 100Hz 采样及时 */
#define IMU_TASK_PERIOD_MS   10U                     /* 100Hz 采样周期，与传感器 ODR 一致 */
#define IMU_BOOT_DELAY_MS    20U                     /* 上电后等供电稳定 */
#define IMU_RETRY_DELAY_MS   250U                    /* 初始化失败后的重连间隔 */
#define IMU_MAX_ERRORS       3U                      /* 连续错误达到阈值则重新初始化 */
#define IMU_STALE_TIMEOUT_MS 100U                    /* 超过该时间无新数据则判定断线 */

static uint32_t imu_now_ms(void)
{
    return (uint32_t)((uint64_t)xTaskGetTickCount() * 1000U / configTICK_RATE_HZ);
}

/* 采样主循环：连续出错或无数据超时则退出，交由外层重新初始化。 */
static void imu_sample_loop(void)
{
    uint32_t errors = 0U;
    uint32_t last_good_ms = imu_now_ms();
    TickType_t wake = xTaskGetTickCount();

    for (;;)
    {
        if (IMU_Sample())
        {
            errors = 0U;
            last_good_ms = imu_now_ms();
        }
        else
        {
            /* 无新数据(DRDY=0)属于正常情况，用时间戳区分「还没到帧」与「通信失败」。 */
            if ((uint32_t)(imu_now_ms() - g_imu.last_sample_ms) >= IMU_STALE_TIMEOUT_MS)
            {
                errors++;
            }
        }

        if ((errors >= IMU_MAX_ERRORS) ||
            ((uint32_t)(imu_now_ms() - last_good_ms) >= IMU_STALE_TIMEOUT_MS))
        {
            break;
        }

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_TASK_PERIOD_MS));
    }

    g_imu.valid = false;
}

static void imu_task(void *argument)
{
    (void)argument;

    /* 等电源与总线上其他设备稳定后再探测 IMU。 */
    vTaskDelay(pdMS_TO_TICKS(IMU_BOOT_DELAY_MS) + 1U);

    for (;;)
    {
        if (IMU_Init())
        {
            imu_sample_loop();
        }
        else
        {
            /* 探测失败：短暂延时后重试，避免死循环抢占 CPU。 */
            vTaskDelay(pdMS_TO_TICKS(IMU_RETRY_DELAY_MS));
        }

        g_imu.initialized = false;
        IMU_Reset();
    }
}

bool IMU_TaskCreate(void)
{
    return xTaskCreate(imu_task, "Imu", IMU_TASK_STACK, NULL, IMU_TASK_PRIORITY, NULL) == pdPASS;
}
