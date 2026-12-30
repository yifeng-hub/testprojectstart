/*============================================================================
 * File   : source/ext_flash_test.c
 * 说明   : 外部 SPI Flash (ZD25WQ16C, 16Mbit / 2MB) 硬件连接与读写自检测试。
 * 引脚   :
 *   - P3_7  (Pin 43) : HOLD#     -> GPIO3_7  推挽输出高电平 (1=正常工作, 0=暂停)
 *   - P3_8  (Pin 42) : SPI1_MOSI -> ALT2 (LPSPI1_SDO)
 *   - P3_9  (Pin 41) : SPI1_MISO -> ALT2 (LPSPI1_SDI, 开启输入缓冲)
 *   - P3_10 (Pin 40) : SPI1_SCK  -> ALT2 (LPSPI1_SCK)
 *   - P3_11 (Pin 39) : SPI1_CS   -> GPIO3_11 软件片选 (空闲=1, 选中=0)
 * 驱动   : 直接使用 CMSIS LPSPI1 寄存器轮询收发，无需额外添加 fsl_lpspi.c。
 *============================================================================*/

#include "ext_flash_test.h"

#include <string.h>

#include "fsl_clock.h"
#include "fsl_common.h"
#include "fsl_debug_console.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_reset.h"

/* 硬件引脚定义 (PORT3 / GPIO3) */
#define EXT_FLASH_PORT            PORT3
#define EXT_FLASH_GPIO            GPIO3
#define EXT_FLASH_HOLD_PIN        7U   /* P3_7: HOLD# (低有效，正常通信必须拉高) */
#define EXT_FLASH_MOSI_PIN        8U   /* P3_8: LPSPI1_SDO (ALT2) */
#define EXT_FLASH_MISO_PIN        9U   /* P3_9: LPSPI1_SDI (ALT2) */
#define EXT_FLASH_SCK_PIN         10U  /* P3_10: LPSPI1_SCK (ALT2) */
#define EXT_FLASH_CS_PIN          11U  /* P3_11: 软件片选 CS# */

/* LPSPI1 通信目标速率（初期验证使用 2MHz，稳定后再按需提速） */
#define EXT_FLASH_SPI_BAUD_HZ     2000000U
#define EXT_FLASH_SPI_TIMEOUT     100000U
#define EXT_FLASH_WIP_TIMEOUT     500000U

/* ZD25WQ16C 标准 SPI 指令 */
#define FLASH_CMD_WREN            0x06U
#define FLASH_CMD_RDSR1           0x05U
#define FLASH_CMD_READ            0x03U
#define FLASH_CMD_PAGE_PROG       0x02U
#define FLASH_CMD_SECTOR_ERASE    0x20U
#define FLASH_CMD_RDSFDP          0x5AU
#define FLASH_CMD_RDID            0x9FU

/* ZD25WQ16C 预期 JEDEC ID 与测试地址（最后一个 4KB 扇区） */
#define ZD25WQ16C_MFR_ID          0xBAU
#define ZD25WQ16C_MEM_TYPE        0x60U
#define ZD25WQ16C_CAP_CODE        0x15U
#define EXT_FLASH_TEST_ADDR       0x1FF000U
#define EXT_FLASH_SECTOR_SIZE     4096U

ext_flash_test_t g_ext_flash_test;

static inline void flash_cs_low(void)
{
    GPIO_PinWrite(EXT_FLASH_GPIO, EXT_FLASH_CS_PIN, 0U);
}

static inline void flash_cs_high(void)
{
    uint32_t timeout = EXT_FLASH_SPI_TIMEOUT;
    /* 等待 LPSPI1 移位器完全空闲后再拉高 CS# */
    while (((LPSPI1->SR & LPSPI_SR_MBF_MASK) != 0U) && (timeout > 0U))
    {
        timeout--;
    }
    GPIO_PinWrite(EXT_FLASH_GPIO, EXT_FLASH_CS_PIN, 1U);
}

static uint8_t spi1_xfer_byte(uint8_t tx_byte)
{
    uint32_t timeout = EXT_FLASH_SPI_TIMEOUT;
    while (((LPSPI1->SR & LPSPI_SR_TDF_MASK) == 0U) && (timeout > 0U))
    {
        timeout--;
    }
    LPSPI1->TDR = (uint32_t)tx_byte;

    timeout = EXT_FLASH_SPI_TIMEOUT;
    while (((LPSPI1->SR & LPSPI_SR_RDF_MASK) == 0U) && (timeout > 0U))
    {
        timeout--;
    }
    return (uint8_t)(LPSPI1->RDR & 0xFFU);
}

static uint8_t flash_read_sr1(void)
{
    uint8_t sr1;
    flash_cs_low();
    (void)spi1_xfer_byte(FLASH_CMD_RDSR1);
    sr1 = spi1_xfer_byte(0xFFU);
    flash_cs_high();
    return sr1;
}

static bool flash_wait_ready(void)
{
    uint32_t timeout = EXT_FLASH_WIP_TIMEOUT;
    while (timeout > 0U)
    {
        if ((flash_read_sr1() & 0x01U) == 0U)
        {
            return true;
        }
        timeout--;
    }
    return false;
}

static void flash_write_enable(void)
{
    flash_cs_low();
    (void)spi1_xfer_byte(FLASH_CMD_WREN);
    flash_cs_high();
}

static void flash_read_data(uint32_t addr, uint8_t *buf, size_t len)
{
    flash_cs_low();
    (void)spi1_xfer_byte(FLASH_CMD_READ);
    (void)spi1_xfer_byte((uint8_t)((addr >> 16U) & 0xFFU));
    (void)spi1_xfer_byte((uint8_t)((addr >> 8U) & 0xFFU));
    (void)spi1_xfer_byte((uint8_t)(addr & 0xFFU));
    for (size_t i = 0U; i < len; i++)
    {
        buf[i] = spi1_xfer_byte(0xFFU);
    }
    flash_cs_high();
}

static bool flash_sector_erase_4k(uint32_t addr)
{
    flash_write_enable();

    flash_cs_low();
    (void)spi1_xfer_byte(FLASH_CMD_SECTOR_ERASE);
    (void)spi1_xfer_byte((uint8_t)((addr >> 16U) & 0xFFU));
    (void)spi1_xfer_byte((uint8_t)((addr >> 8U) & 0xFFU));
    (void)spi1_xfer_byte((uint8_t)(addr & 0xFFU));
    flash_cs_high();

    return flash_wait_ready();
}

static bool flash_page_program(uint32_t addr, const uint8_t *data, size_t len)
{
    if ((data == NULL) || (len == 0U) || (len > 256U))
    {
        return false;
    }

    flash_write_enable();

    flash_cs_low();
    (void)spi1_xfer_byte(FLASH_CMD_PAGE_PROG);
    (void)spi1_xfer_byte((uint8_t)((addr >> 16U) & 0xFFU));
    (void)spi1_xfer_byte((uint8_t)((addr >> 8U) & 0xFFU));
    (void)spi1_xfer_byte((uint8_t)(addr & 0xFFU));
    for (size_t i = 0U; i < len; i++)
    {
        (void)spi1_xfer_byte(data[i]);
    }
    flash_cs_high();

    return flash_wait_ready();
}

bool ExtFlash_Init(void)
{
    const gpio_pin_config_t out_high = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic  = 1U,
    };
    const port_pin_config_t gpio_pin_cfg = {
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
        .lockRegister        = kPORT_UnlockRegister,
    };
    const port_pin_config_t spi_out_cfg = {
        .pullSelect          = kPORT_PullDisable,
        .pullValueSelect     = kPORT_LowPullResistor,
        .slewRate            = kPORT_FastSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable     = kPORT_OpenDrainDisable,
        .driveStrength       = kPORT_LowDriveStrength,
        .driveStrength1      = kPORT_NormalDriveStrength,
        .mux                 = kPORT_MuxAlt2,
        .inputBuffer         = kPORT_InputBufferDisable,
        .invertInput         = kPORT_InputNormal,
        .lockRegister        = kPORT_UnlockRegister,
    };
    const port_pin_config_t spi_miso_cfg = {
        .pullSelect          = kPORT_PullUp,
        .pullValueSelect     = kPORT_LowPullResistor,
        .slewRate            = kPORT_FastSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable     = kPORT_OpenDrainDisable,
        .driveStrength       = kPORT_LowDriveStrength,
        .driveStrength1      = kPORT_NormalDriveStrength,
        .mux                 = kPORT_MuxAlt2,
        .inputBuffer         = kPORT_InputBufferEnable,
        .invertInput         = kPORT_InputNormal,
        .lockRegister        = kPORT_UnlockRegister,
    };

    /* 1. 使能 PORT3 / GPIO3 时钟并释放复位 */
    CLOCK_EnableClock(kCLOCK_GatePORT3);
    CLOCK_EnableClock(kCLOCK_GateGPIO3);
    RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);

    /* 2. 配置 P3_7 (HOLD#) 与 P3_11 (CS#) 为 GPIO 输出高电平 */
    PORT_SetPinConfig(EXT_FLASH_PORT, EXT_FLASH_HOLD_PIN, &gpio_pin_cfg);
    GPIO_PinInit(EXT_FLASH_GPIO, EXT_FLASH_HOLD_PIN, &out_high);
    GPIO_PinWrite(EXT_FLASH_GPIO, EXT_FLASH_HOLD_PIN, 1U);

    PORT_SetPinConfig(EXT_FLASH_PORT, EXT_FLASH_CS_PIN, &gpio_pin_cfg);
    GPIO_PinInit(EXT_FLASH_GPIO, EXT_FLASH_CS_PIN, &out_high);
    GPIO_PinWrite(EXT_FLASH_GPIO, EXT_FLASH_CS_PIN, 1U);

    /* 3. 配置 P3_8(MOSI) / P3_9(MISO) / P3_10(SCK) 为 ALT2 (LPSPI1) */
    PORT_SetPinConfig(EXT_FLASH_PORT, EXT_FLASH_MOSI_PIN, &spi_out_cfg);
    PORT_SetPinConfig(EXT_FLASH_PORT, EXT_FLASH_MISO_PIN, &spi_miso_cfg);
    PORT_SetPinConfig(EXT_FLASH_PORT, EXT_FLASH_SCK_PIN, &spi_out_cfg);

    /* 4. 配置 LPSPI1 时钟源与复位 */
    RESET_ReleasePeripheralReset(kLPSPI1_RST_SHIFT_RSTn);
    CLOCK_AttachClk(kFRO_HF_DIV_to_LPSPI1);
    CLOCK_SetClockDiv(kCLOCK_DivLPSPI1, 1U);
    CLOCK_EnableClock(kCLOCK_GateLPSPI1);

    uint32_t src_clk = CLOCK_GetLpspiClkFreq(1U);
    if (src_clk == 0U)
    {
        return false;
    }

    /* 计算 SCKDIV: f_SCK = src_clk / (4 * (SCKDIV + 2))，PRESCALE=2 表示 4 分频 */
    uint32_t div_total = (src_clk + (4U * EXT_FLASH_SPI_BAUD_HZ) - 1U) / (4U * EXT_FLASH_SPI_BAUD_HZ);
    uint32_t sckdiv    = (div_total > 2U) ? (div_total - 2U) : 0U;
    if (sckdiv > 255U)
    {
        sckdiv = 255U;
    }

    /* 5. 软件复位并配置 LPSPI1 为主机模式、Mode 0 (CPOL=0, CPHA=0)、8-bit MSB First */
    LPSPI1->CR    = LPSPI_CR_RST_MASK;
    LPSPI1->CR    = 0U;
    LPSPI1->CFGR1 = LPSPI_CFGR1_MASTER(1U) | LPSPI_CFGR1_NOSTALL(1U);
    LPSPI1->CCR   = LPSPI_CCR_SCKDIV(sckdiv) |
                    LPSPI_CCR_DBT(2U) |
                    LPSPI_CCR_PCSSCK(2U) |
                    LPSPI_CCR_SCKPCS(2U);
    LPSPI1->FCR   = LPSPI_FCR_TXWATER(0U) | LPSPI_FCR_RXWATER(0U);
    LPSPI1->CR    = LPSPI_CR_MEN(1U) | LPSPI_CR_DBGEN(1U) | LPSPI_CR_RTF(1U) | LPSPI_CR_RRF(1U);

    uint32_t timeout = EXT_FLASH_SPI_TIMEOUT;
    while (((LPSPI1->SR & LPSPI_SR_TDF_MASK) == 0U) && (timeout > 0U))
    {
        timeout--;
    }

    LPSPI1->TCR = LPSPI_TCR_CPOL(0U) |
                  LPSPI_TCR_CPHA(0U) |
                  LPSPI_TCR_PRESCALE(2U) |
                  LPSPI_TCR_PCS(0U) |
                  LPSPI_TCR_LSBF(0U) |
                  LPSPI_TCR_FRAMESZ(7U) |
                  LPSPI_TCR_WIDTH(0U);

    /* 等待 Flash 上电稳定 (tVSL >= 0.3ms，这里保守延时 2ms) */
    SDK_DelayAtLeastUs(2000U, SystemCoreClock);
    return true;
}

bool ExtFlash_RunSelfTest(void)
{
    (void)memset(&g_ext_flash_test, 0, sizeof(g_ext_flash_test));

    g_ext_flash_test.init_ok = ExtFlash_Init();
    if (!g_ext_flash_test.init_ok)
    {
        return false;
    }

    /* 1. 读取 JEDEC ID (0x9F)，ZD25WQ16C 预期为 0xBA, 0x60, 0x15 */
    flash_cs_low();
    (void)spi1_xfer_byte(FLASH_CMD_RDID);
    g_ext_flash_test.jedec_id[0] = spi1_xfer_byte(0xFFU);
    g_ext_flash_test.jedec_id[1] = spi1_xfer_byte(0xFFU);
    g_ext_flash_test.jedec_id[2] = spi1_xfer_byte(0xFFU);
    flash_cs_high();

    g_ext_flash_test.id_ok = (g_ext_flash_test.jedec_id[0] == ZD25WQ16C_MFR_ID) &&
                             (g_ext_flash_test.jedec_id[1] == ZD25WQ16C_MEM_TYPE) &&
                             (g_ext_flash_test.jedec_id[2] == ZD25WQ16C_CAP_CODE);

    /* 根据容量码计算总容量与地址范围 (0x15 -> 2^21 = 2MB, 0x000000 ~ 0x1FFFFF) */
    if ((g_ext_flash_test.jedec_id[2] >= 12U) && (g_ext_flash_test.jedec_id[2] <= 28U))
    {
        g_ext_flash_test.capacity_bytes = 1UL << g_ext_flash_test.jedec_id[2];
        g_ext_flash_test.start_addr     = 0x000000U;
        g_ext_flash_test.end_addr       = g_ext_flash_test.capacity_bytes - 1U;
        g_ext_flash_test.sector_count   = g_ext_flash_test.capacity_bytes / EXT_FLASH_SECTOR_SIZE;
    }

    /* 2. 读取 SFDP 签名 (0x5A + 3B地址 0x000000 + 1B dummy)，预期 "SFDP" */
    flash_cs_low();
    (void)spi1_xfer_byte(FLASH_CMD_RDSFDP);
    (void)spi1_xfer_byte(0x00U);
    (void)spi1_xfer_byte(0x00U);
    (void)spi1_xfer_byte(0x00U);
    (void)spi1_xfer_byte(0xFFU); /* dummy byte */
    for (size_t i = 0U; i < 4U; i++)
    {
        g_ext_flash_test.sfdp_sig[i] = spi1_xfer_byte(0xFFU);
    }
    flash_cs_high();

    g_ext_flash_test.sfdp_ok = (g_ext_flash_test.sfdp_sig[0] == (uint8_t)'S') &&
                               (g_ext_flash_test.sfdp_sig[1] == (uint8_t)'F') &&
                               (g_ext_flash_test.sfdp_sig[2] == (uint8_t)'D') &&
                               (g_ext_flash_test.sfdp_sig[3] == (uint8_t)'P');

    /* 3. 读取状态寄存器 SR1 (0x05) */
    g_ext_flash_test.sr1 = flash_read_sr1();

    /* 4. 仅在识别到有效容量时执行最后一个 4KB 扇区 (0x1FF000) 的擦-写-读验证 */
    if (g_ext_flash_test.id_ok)
    {
        uint8_t verify_ff[16];
        if (flash_sector_erase_4k(EXT_FLASH_TEST_ADDR))
        {
            flash_read_data(EXT_FLASH_TEST_ADDR, verify_ff, sizeof(verify_ff));
            g_ext_flash_test.erase_ok = true;
            for (size_t i = 0U; i < sizeof(verify_ff); i++)
            {
                if (verify_ff[i] != 0xFFU)
                {
                    g_ext_flash_test.erase_ok = false;
                    break;
                }
            }
        }

        if (g_ext_flash_test.erase_ok)
        {
            static const uint8_t kPattern[16] = {
                0x5AU, 0xA5U, 0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0x06U,
                0x07U, 0x08U, 0x09U, 0x0AU, 0x0BU, 0x0CU, 0x0DU, 0x0EU
            };
            (void)memcpy(g_ext_flash_test.tx_buf, kPattern, sizeof(kPattern));

            if (flash_page_program(EXT_FLASH_TEST_ADDR, g_ext_flash_test.tx_buf, sizeof(g_ext_flash_test.tx_buf)))
            {
                flash_read_data(EXT_FLASH_TEST_ADDR, g_ext_flash_test.rx_buf, sizeof(g_ext_flash_test.rx_buf));
                g_ext_flash_test.rw_ok = (memcmp(g_ext_flash_test.tx_buf, g_ext_flash_test.rx_buf, sizeof(kPattern)) == 0);
            }
        }
    }

    g_ext_flash_test.all_pass = g_ext_flash_test.init_ok &&
                                g_ext_flash_test.id_ok &&
                                g_ext_flash_test.sfdp_ok &&
                                g_ext_flash_test.erase_ok &&
                                g_ext_flash_test.rw_ok;

    PRINTF("ExtFlash ID: 0x%02X 0x%02X 0x%02X, Size: %lu KB (0x%06lX~0x%06lX), SR1: 0x%02X, PASS: %u\r\n",
           g_ext_flash_test.jedec_id[0],
           g_ext_flash_test.jedec_id[1],
           g_ext_flash_test.jedec_id[2],
           (unsigned long)(g_ext_flash_test.capacity_bytes / 1024U),
           (unsigned long)g_ext_flash_test.start_addr,
           (unsigned long)g_ext_flash_test.end_addr,
           g_ext_flash_test.sr1,
           g_ext_flash_test.all_pass ? 1U : 0U);

    return g_ext_flash_test.all_pass;
}
