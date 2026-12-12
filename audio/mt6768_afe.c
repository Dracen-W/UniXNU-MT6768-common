/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * mt6768_afe.c - OS-agnostic MT6768 AFE (DL1 DMA, I2S3, ADDA) and audio clock core.
 */
#include "mt6768_audio/mt6768_afe.h"

static inline uint32_t afe_rd32(const mt6768_afe_ops_t *ops, uintptr_t base, uint32_t off)
{
    return ops->mmio_read32(ops->ctx, base, off);
}

static inline void afe_wr32(const mt6768_afe_ops_t *ops, uintptr_t base, uint32_t off, uint32_t val)
{
    ops->mmio_write32(ops->ctx, base, off, val);
}

static inline void afe_udelay(const mt6768_afe_ops_t *ops, uint32_t us)
{
    if (ops->udelay) {
        ops->udelay(ops->ctx, us);
    }
}

void mt6768_gpio_set_mode(const mt6768_afe_ops_t *ops, uint32_t pin, uint32_t mode)
{
    if (!ops || !ops->gpio_base || !ops->mmio_read32 || !ops->mmio_write32) {
        return;
    }
    uint32_t reg_off = MT6768_GPIO_MODE_BASE + (pin / 8U) * 0x10U;
    uint32_t shift = (pin % 8U) * 4U;
    uint32_t v = afe_rd32(ops, ops->gpio_base, reg_off);
    v = (v & ~(0x7U << shift)) | ((mode & 0x7U) << shift);
    afe_wr32(ops, ops->gpio_base, reg_off, v);
}

void mt6768_gpio_set_output(const mt6768_afe_ops_t *ops, uint32_t pin, bool high)
{
    if (!ops || !ops->gpio_base || !ops->mmio_write32) {
        return;
    }
    uint32_t bank = (pin / 32U) * 0x10U;
    uint32_t bit = 1U << (pin % 32U);
    afe_wr32(ops, ops->gpio_base, MT6768_GPIO_DIR_SET_BASE + bank, bit);
    afe_wr32(ops, ops->gpio_base,
             (high ? MT6768_GPIO_DOUT_SET_BASE : MT6768_GPIO_DOUT_CLR_BASE) + bank, bit);
}

void mt6768_afe_enable_clocks(const mt6768_afe_ops_t *ops, const mt6768_afe_board_cfg_t *cfg)
{
    if (!ops || !ops->mmio_read32 || !ops->mmio_write32) {
        return;
    }

    /* Un-gate INFRA audio AXI (bit 25), audio 26M (bit 4), plus optional board peripherals */
    if (ops->infracfg_base) {
        uint32_t extra = cfg ? cfg->infra_cg2_extra_mask : 0U;
        afe_wr32(ops, ops->infracfg_base, MT6768_INFRA_CG1_CLR, MT6768_INFRA_CG1_AUDIO_BIT);
        afe_wr32(ops, ops->infracfg_base, MT6768_INFRA_CG2_CLR,
                 MT6768_INFRA_CG2_AUDIO26M_BIT | extra);
    }

    /* Power on APMIXED APLL1 (196.608 MHz default for 48 kHz audio family) */
    if (ops->apmixed_base) {
        uint32_t con0 = afe_rd32(ops, ops->apmixed_base, MT6768_APMIXED_APLL1_CON0);
        if ((con0 & 1U) == 0U) {
            uint32_t con4 = afe_rd32(ops, ops->apmixed_base, MT6768_APMIXED_APLL1_CON4);
            afe_wr32(ops, ops->apmixed_base, MT6768_APMIXED_APLL1_CON4, con4 | 1U);
            afe_udelay(ops, 30U);
            afe_wr32(ops, ops->apmixed_base, MT6768_APMIXED_APLL1_CON4, (con4 | 1U) & ~(1U << 1));
            afe_udelay(ops, 10U);
            if (afe_rd32(ops, ops->apmixed_base, MT6768_APMIXED_APLL1_CON2) == 0U) {
                afe_wr32(ops, ops->apmixed_base, MT6768_APMIXED_APLL1_CON1, (2U << 24));
                afe_wr32(ops, ops->apmixed_base, MT6768_APMIXED_APLL1_CON2, 0x3C7EA932U);
            }
            afe_wr32(ops, ops->apmixed_base, MT6768_APMIXED_APLL1_CON0, con0 | 1U);
            afe_udelay(ops, 60U);
        }
    }

    /* TOPCKGEN: audio_sel = syspll3_d4 (1), aud_intbus = syspll1_d4 (1),
     * aud_1 = apll1_ck (1), aud_engen1 = apll1_d8 (3 -> 24.576 MHz). */
    if (ops->topckgen_base) {
        afe_wr32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_CFG3_CLR, (1U << 31) | (3U << 24));
        afe_wr32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_CFG3_SET, (1U << 24));
        afe_wr32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_CFG4_CLR,
                 (1U << 7) | (3U << 0) | (1U << 15) | (1U << 8) | (1U << 23) | (3U << 16));
        afe_wr32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_CFG4_SET,
                 (1U << 0) | (1U << 8) | (3U << 16));
        afe_wr32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_CFG_UPDATE,
                 (1U << 15) | (1U << 16) | (1U << 17) | (1U << 18));

        /* I2S3 MCLK = APLL1 / 16 = 12.288 MHz */
        uint32_t div0 = afe_rd32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_AUDDIV_0);
        div0 &= ~((1U << 5) | (1U << 11));
        afe_wr32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_AUDDIV_0, div0);
        uint32_t div1 = afe_rd32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_AUDDIV_1);
        div1 = (div1 & 0x00FFFFFFU) | (15U << 24);
        afe_wr32(ops, ops->topckgen_base, MT6768_TOPCK_CLK_AUDDIV_1, div1);
    }

    /* Optional board pinmuxes */
    if (ops->gpio_base && cfg) {
        if (cfg->enable_i2s3_pins) {
            mt6768_gpio_set_mode(ops, 36U, 2U);
            mt6768_gpio_set_mode(ops, 37U, 2U);
            mt6768_gpio_set_mode(ops, 38U, 2U);
        }
        if (cfg->enable_adda_pins) {
            mt6768_gpio_set_mode(ops, 136U, 1U);
            mt6768_gpio_set_mode(ops, 137U, 1U);
            mt6768_gpio_set_mode(ops, 138U, 1U);
            mt6768_gpio_set_mode(ops, 139U, 1U);
        }
    }
}

void mt6768_afe_start_dl1(const mt6768_afe_ops_t *ops, const mt6768_afe_board_cfg_t *cfg,
                          uint32_t ring_pa, uint32_t ring_bytes)
{
    if (!ops || !ops->afe_base || !ops->mmio_read32 || !ops->mmio_write32 || ring_bytes == 0U) {
        return;
    }
    bool en_i2s3 = cfg ? cfg->enable_i2s3_out : true;
    bool en_adda = cfg ? cfg->enable_adda_out : true;
    uint32_t i2s3_val = (cfg && cfg->i2s3_con3_val != 0U)
        ? cfg->i2s3_con3_val : MT6768_AFE_I2S_CON3_48K_16BIT_STD;

    /* Clear AFE clock gates (AUDIO_TOP_CON0: AFE/22M/24M/TUNER/DAC/PREDIS/TML) */
    uint32_t top0 = afe_rd32(ops, ops->afe_base, MT6768_AFE_AUDIO_TOP_CON0);
    top0 &= ~((1U << 2) | (1U << 8) | (1U << 9) | (1U << 19) | (1U << 25) | (1U << 26) | (1U << 27));
    afe_wr32(ops, ops->afe_base, MT6768_AFE_AUDIO_TOP_CON0, top0);

    /* Clear PDN for I2S1/2/3/4 BCLK (AFE_I2S_CON3 uses bit 7 = I2S4_BCLK) */
    uint32_t top1 = afe_rd32(ops, ops->afe_base, MT6768_AFE_AUDIO_TOP_CON1);
    top1 &= ~(0xFU << 4);
    afe_wr32(ops, ops->afe_base, MT6768_AFE_AUDIO_TOP_CON1, top1);

    /* Enable APLL1 tuner */
    afe_wr32(ops, ops->afe_base, MT6768_AFE_APLL1_TUNER_CFG, 0x00000832U);
    afe_wr32(ops, ops->afe_base, MT6768_AFE_APLL1_TUNER_CFG, 0x00000833U);

    /* Configure DL1 DMA ring (48 kHz, stereo 16-bit) */
    afe_wr32(ops, ops->afe_base, MT6768_AFE_DL1_BASE, ring_pa);
    afe_wr32(ops, ops->afe_base, MT6768_AFE_DL1_END, ring_pa + ring_bytes - 1U);

    uint32_t dac1 = afe_rd32(ops, ops->afe_base, MT6768_AFE_DAC_CON1);
    dac1 = (dac1 & ~((0xFU << 0) | (1U << 21))) | (10U << 0); /* 10 = 48 kHz, stereo */
    afe_wr32(ops, ops->afe_base, MT6768_AFE_DAC_CON1, dac1);

    /* Interconnect & output DAI enable */
    if (en_i2s3) {
        afe_wr32(ops, ops->afe_base, MT6768_AFE_CONN0,
                 afe_rd32(ops, ops->afe_base, MT6768_AFE_CONN0) | (1U << 5));
        afe_wr32(ops, ops->afe_base, MT6768_AFE_CONN1,
                 afe_rd32(ops, ops->afe_base, MT6768_AFE_CONN1) | (1U << 6));
        afe_wr32(ops, ops->afe_base, MT6768_AFE_I2S_CON3, i2s3_val);
    }

    if (en_adda) {
        afe_wr32(ops, ops->afe_base, MT6768_AFE_CONN3,
                 afe_rd32(ops, ops->afe_base, MT6768_AFE_CONN3) | (1U << 5));
        afe_wr32(ops, ops->afe_base, MT6768_AFE_CONN4,
                 afe_rd32(ops, ops->afe_base, MT6768_AFE_CONN4) | (1U << 6));
        afe_wr32(ops, ops->afe_base, MT6768_AFE_ADDA_DL_SRC2_CON1, 0xF74F0000U);
        afe_wr32(ops, ops->afe_base, MT6768_AFE_ADDA_DL_SRC2_CON0,
                 (8U << 28) | (3U << 11) | (1U << 1) | 1U);
        afe_wr32(ops, ops->afe_base, MT6768_AFE_ADDA_UL_DL_CON0,
                 afe_rd32(ops, ops->afe_base, MT6768_AFE_ADDA_UL_DL_CON0) | 1U);
    }

    /* Enable AFE + DL1 */
    uint32_t dac0 = afe_rd32(ops, ops->afe_base, MT6768_AFE_DAC_CON0);
    afe_wr32(ops, ops->afe_base, MT6768_AFE_DAC_CON0, dac0 | (1U << 1) | 1U);
}

void mt6768_afe_stop_dl1(const mt6768_afe_ops_t *ops)
{
    if (!ops || !ops->afe_base || !ops->mmio_read32 || !ops->mmio_write32) {
        return;
    }
    uint32_t dac0 = afe_rd32(ops, ops->afe_base, MT6768_AFE_DAC_CON0);
    afe_wr32(ops, ops->afe_base, MT6768_AFE_DAC_CON0, dac0 & ~((1U << 1) | 1U));
    uint32_t i2s3 = afe_rd32(ops, ops->afe_base, MT6768_AFE_I2S_CON3);
    afe_wr32(ops, ops->afe_base, MT6768_AFE_I2S_CON3, i2s3 & ~1U);
}

uint32_t mt6768_afe_read_dl1_cur(const mt6768_afe_ops_t *ops)
{
    if (!ops || !ops->afe_base || !ops->mmio_read32) {
        return 0U;
    }
    return afe_rd32(ops, ops->afe_base, MT6768_AFE_DL1_CUR);
}
