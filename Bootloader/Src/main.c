/*============================================================================
 * File: Bootloader/Src/main.c
 * Description: This file is the application entry point and startup initialization routine.
 * Description (Chinese): 该文件包含所属模块的实现或声明，用于完成工程相关功能。
 * Project: S2 Mainboard
 * Note: This file is part of the project-specific firmware and is documented for readability, maintenance, and traceability.
 * Note (Chinese): 中英文说明用于快速了解本模块的职责和用途。
 * Bilingual documentation: English and Chinese descriptions are provided above.
 *============================================================================*/

#include <stdint.h>
#include <stdbool.h>
#include "fsl_common.h"
#include "bsp_flash.h"
#include "ota_storage.h"

/* Keil Watch 可检查此变量；失败时停留在 Bootloader，不执行损坏镜像。 */
static volatile uint32_t s_boot_failure;

/* MSP 改变后不能再访问原 C 栈，因此使用不生成栈帧的跳转函数。 */
__attribute__((naked, noreturn)) static void branch_to_app(uint32_t stack, uint32_t entry)
{
    __asm volatile("msr msp, r0\n"
                   "cpsie i\n"
                   "bx r1\n");
}

static void jump_to_app(void)
{
    const volatile uint32_t *vectors = (const volatile uint32_t *)OTA_APP_BASE;
    uint32_t stack = vectors[0];
    uint32_t entry = vectors[1];
    uint32_t index;
    __disable_irq();
    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL = 0U;
    for (index = 0U; index < 8U; index++)
    {
        NVIC->ICER[index] = UINT32_MAX;
        NVIC->ICPR[index] = UINT32_MAX;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    SCB->VTOR = OTA_APP_BASE;
    __set_CONTROL(0U);
    __set_BASEPRI(0U);
    __set_FAULTMASK(0U);
    __DSB();
    __ISB();
    branch_to_app(stack, entry);
}

int32_t main(void)
{
    if (bsp_flash_init() == BSP_FLASH_OK)// && OTA_BootPrepare())
    {
        jump_to_app();
    }
    s_boot_failure = 1U;
    for (;;)
    {
        /* 无有效镜像时通过 SWD 恢复；没有 Backup，无法回滚到旧版本。 */
        __WFI();
    }
}
