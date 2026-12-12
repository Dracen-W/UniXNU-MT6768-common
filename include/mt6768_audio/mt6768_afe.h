/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * mt6768_afe.h - OS-agnostic MT6768 AFE (DL1 DMA + I2S3 + ADDA) & audio clock API.
 */
#ifndef MT6768_AFE_H
#define MT6768_AFE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* MT6768 physical MMIO bases */
#define MT6768_AUDIO_TOPCKGEN_PA         0x10000000ULL
#define MT6768_AUDIO_INFRACFG_PA         0x10001000ULL
#define MT6768_AUDIO_GPIO_PA             0x10005000ULL
#define MT6768_AUDIO_APMIXED_PA          0x1000C000ULL
#define MT6768_AUDIO_AFE_PA              0x11220000ULL
#define MT6768_AUDIO_MMIO_PAGE_SIZE      0x1000ULL

/* INFRA clock gate clear registers */
#define MT6768_INFRA_CG1_CLR             0x008CU /* bit 25 = ifr_audio */
#define MT6768_INFRA_CG2_CLR             0x00A8U /* bit 4 = ifr_audio26m, bit 10 = ifr_spi3 */
#define MT6768_INFRA_CG1_AUDIO_BIT       (1U << 25)
#define MT6768_INFRA_CG2_AUDIO26M_BIT    (1U << 4)
#define MT6768_INFRA_CG2_SPI3_BIT        (1U << 10)

/* APMIXED APLL1 registers */
#define MT6768_APMIXED_APLL1_CON0        0x0308U
#define MT6768_APMIXED_APLL1_CON1        0x030CU
#define MT6768_APMIXED_APLL1_CON2        0x0310U
#define MT6768_APMIXED_APLL1_CON4        0x0318U

/* TOPCKGEN audio mux & I2S3 divider registers */
#define MT6768_TOPCK_CLK_CFG_UPDATE      0x0004U
#define MT6768_TOPCK_CLK_CFG3_SET        0x0074U
#define MT6768_TOPCK_CLK_CFG3_CLR        0x0078U
#define MT6768_TOPCK_CLK_CFG4_SET        0x0084U
#define MT6768_TOPCK_CLK_CFG4_CLR        0x0088U
#define MT6768_TOPCK_CLK_AUDDIV_0        0x0320U
#define MT6768_TOPCK_CLK_AUDDIV_1        0x0324U

/* MT6768 GPIO registers (base 0x10005000) */
#define MT6768_GPIO_DIR_SET_BASE         0x0004U
#define MT6768_GPIO_DOUT_SET_BASE        0x0104U
#define MT6768_GPIO_DOUT_CLR_BASE        0x0108U
#define MT6768_GPIO_MODE_BASE            0x0300U

/* MT6768 AFE registers (base 0x11220000) */
#define MT6768_AFE_AUDIO_TOP_CON0        0x0000U
#define MT6768_AFE_AUDIO_TOP_CON1        0x0004U
#define MT6768_AFE_DAC_CON0              0x0010U
#define MT6768_AFE_DAC_CON1              0x0014U
#define MT6768_AFE_CONN0                 0x0020U
#define MT6768_AFE_CONN1                 0x0024U
#define MT6768_AFE_CONN3                 0x002CU
#define MT6768_AFE_CONN4                 0x0030U
#define MT6768_AFE_DL1_BASE              0x0040U
#define MT6768_AFE_DL1_CUR               0x0044U
#define MT6768_AFE_DL1_END               0x0048U
#define MT6768_AFE_I2S_CON3              0x004CU
#define MT6768_AFE_ADDA_DL_SRC2_CON0     0x0108U
#define MT6768_AFE_ADDA_DL_SRC2_CON1     0x010CU
#define MT6768_AFE_ADDA_UL_DL_CON0       0x0124U
#define MT6768_AFE_APLL1_TUNER_CFG       0x03F0U

/* Verified standard AFE clock mode for I2S3 master: HD_EN=0, 48 kHz (10<<8), I2S (1<<3), 16-bit (0<<1), EN=1 */
#define MT6768_AFE_I2S_CON3_48K_16BIT_STD 0x00000A09U

typedef struct mt6768_afe_ops {
    void     *ctx;
    uintptr_t topckgen_base;
    uintptr_t infracfg_base;
    uintptr_t gpio_base;
    uintptr_t apmixed_base;
    uintptr_t afe_base;
    uint32_t (*mmio_read32)(void *ctx, uintptr_t base, uint32_t off);
    void     (*mmio_write32)(void *ctx, uintptr_t base, uint32_t off, uint32_t val);
    void     (*udelay)(void *ctx, uint32_t us);
} mt6768_afe_ops_t;

typedef struct mt6768_afe_board_cfg {
    uint32_t infra_cg2_extra_mask; /* Board-specific INFRA CG2 bits to un-gate (e.g. SPI3) */
    uint32_t i2s3_con3_val;        /* 0 -> default MT6768_AFE_I2S_CON3_48K_16BIT_STD (0x0A09) */
    bool     enable_i2s3_pins;     /* Pinmux GPIO 36, 37, 38 -> mode 2 (I2S3 BCK/LRCK/DO) */
    bool     enable_adda_pins;     /* Pinmux GPIO 136..139 -> mode 1 (ADDA MOSI) */
    bool     enable_i2s3_out;      /* Route DL1 -> O00/O01 and enable AFE_I2S_CON3 */
    bool     enable_adda_out;      /* Route DL1 -> O03/O04 and enable ADDA DL SRC2 */
} mt6768_afe_board_cfg_t;

void     mt6768_gpio_set_mode(const mt6768_afe_ops_t *ops, uint32_t pin, uint32_t mode);
void     mt6768_gpio_set_output(const mt6768_afe_ops_t *ops, uint32_t pin, bool high);

void     mt6768_afe_enable_clocks(const mt6768_afe_ops_t *ops, const mt6768_afe_board_cfg_t *cfg);
void     mt6768_afe_start_dl1(const mt6768_afe_ops_t *ops, const mt6768_afe_board_cfg_t *cfg,
                              uint32_t ring_pa, uint32_t ring_bytes);
void     mt6768_afe_stop_dl1(const mt6768_afe_ops_t *ops);
uint32_t mt6768_afe_read_dl1_cur(const mt6768_afe_ops_t *ops);

#ifdef __cplusplus
}
#endif

#endif /* MT6768_AFE_H */
