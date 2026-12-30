#ifndef EXT_FLASH_TEST_H_
#define EXT_FLASH_TEST_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 外部 Flash (ZD25WQ16C) 测试结果结构体，可在 Keil Watch 窗口直接查看 */
typedef struct
{
    bool     init_ok;          /* LPSPI1 与引脚初始化是否成功 */
    bool     id_ok;            /* JEDEC ID 是否匹配 ZD25WQ16C (0xBA, 0x60, 0x15) */
    bool     sfdp_ok;          /* SFDP 签名是否为 "SFDP" (53 46 44 50) */
    bool     erase_ok;         /* 擦除测试扇区后读回是否全为 0xFF */
    bool     rw_ok;            /* 写入并读回校验是否完全一致 */
    bool     all_pass;         /* 全部测试是否通过 */

    uint8_t  jedec_id[3];      /* 0x9F 读回的 3 字节: [0]=厂商ID, [1]=类型, [2]=容量码 */
    uint8_t  sfdp_sig[4];      /* 0x5A 读回的前 4 字节签名 */
    uint8_t  sr1;              /* 0x05 读回的状态寄存器 SR1 */

    uint32_t capacity_bytes;   /* 由 JEDEC 容量码换算的总字节数 (ZD25WQ16C = 2097152) */
    uint32_t start_addr;       /* 起始地址 (0x000000) */
    uint32_t end_addr;         /* 结束地址 (0x1FFFFF) */
    uint32_t sector_count;     /* 4KB 扇区总数 (512) */

    uint8_t  tx_buf[16];       /* 写入测试扇区的样本数据 */
    uint8_t  rx_buf[16];       /* 从测试扇区读回的样本数据 */
} ext_flash_test_t;

extern ext_flash_test_t g_ext_flash_test;

/**
 * @brief 初始化 LPSPI1 与 ZD25WQ16C 引脚 (P3_7~P3_11)
 * @return true: 初始化成功; false: 时钟无效
 */
bool ExtFlash_Init(void);

/**
 * @brief 执行 ZD25WQ16C 连接验证：读 ID / 算容量范围 / 读 SFDP / 擦写读校验
 * @return true: 全部测试通过; false: 存在失败项（详情看 g_ext_flash_test）
 */
bool ExtFlash_RunSelfTest(void);

#ifdef __cplusplus
}
#endif

#endif /* EXT_FLASH_TEST_H_ */
