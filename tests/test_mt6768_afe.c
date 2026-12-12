/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host-side unit tests for MT6768 AFE clock, GPIO, DL1 DMA, and I2S3 driver. */
#include "mt6768_audio/mt6768_afe.h"
#include "mt6768_audio/mt6768_audio_abi.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct mock_afe_hw {
    uint32_t topckgen[0x400 / 4];
    uint32_t infracfg[0x100 / 4];
    uint32_t gpio[0x500 / 4];
    uint32_t apmixed[0x400 / 4];
    uint32_t afe[0x400 / 4];
    uint32_t total_udelay;
} mock_afe_hw_t;

enum {
    MOCK_BASE_TOPCKGEN = 1,
    MOCK_BASE_INFRACFG = 2,
    MOCK_BASE_GPIO     = 3,
    MOCK_BASE_APMIXED  = 4,
    MOCK_BASE_AFE      = 5,
};

static uint32_t *resolve_reg(mock_afe_hw_t *hw, uintptr_t base, uint32_t off)
{
    assert((off & 3U) == 0U);
    switch (base) {
    case MOCK_BASE_TOPCKGEN: assert(off < sizeof(hw->topckgen)); return &hw->topckgen[off / 4];
    case MOCK_BASE_INFRACFG: assert(off < sizeof(hw->infracfg)); return &hw->infracfg[off / 4];
    case MOCK_BASE_GPIO:     assert(off < sizeof(hw->gpio));     return &hw->gpio[off / 4];
    case MOCK_BASE_APMIXED:  assert(off < sizeof(hw->apmixed));  return &hw->apmixed[off / 4];
    case MOCK_BASE_AFE:      assert(off < sizeof(hw->afe));      return &hw->afe[off / 4];
    default: assert(0 && "unexpected mock MMIO base"); return NULL;
    }
}

static uint32_t mock_rd32(void *ctx, uintptr_t base, uint32_t off)
{
    return *resolve_reg((mock_afe_hw_t *)ctx, base, off);
}

static void mock_wr32(void *ctx, uintptr_t base, uint32_t off, uint32_t val)
{
    *resolve_reg((mock_afe_hw_t *)ctx, base, off) = val;
}

static void mock_udelay(void *ctx, uint32_t us)
{
    ((mock_afe_hw_t *)ctx)->total_udelay += us;
}

int main(void)
{
    mock_afe_hw_t hw;
    memset(&hw, 0, sizeof(hw));

    /* Simulate AFE clock gates initially powered down (PDN=1) */
    hw.afe[MT6768_AFE_AUDIO_TOP_CON0 / 4] = 0xFFFFFFFFU;
    hw.afe[MT6768_AFE_AUDIO_TOP_CON1 / 4] = 0x000000F0U;

    mt6768_afe_ops_t ops = {
        .ctx = &hw,
        .topckgen_base = MOCK_BASE_TOPCKGEN,
        .infracfg_base = MOCK_BASE_INFRACFG,
        .gpio_base = MOCK_BASE_GPIO,
        .apmixed_base = MOCK_BASE_APMIXED,
        .afe_base = MOCK_BASE_AFE,
        .mmio_read32 = mock_rd32,
        .mmio_write32 = mock_wr32,
        .udelay = mock_udelay,
    };
    mt6768_afe_board_cfg_t cfg = {
        .infra_cg2_extra_mask = MT6768_INFRA_CG2_SPI3_BIT,
        .i2s3_con3_val = 0U, /* use default 0x0A09 */
        .enable_i2s3_pins = true,
        .enable_adda_pins = true,
        .enable_i2s3_out = true,
        .enable_adda_out = true,
    };

    mt6768_afe_enable_clocks(&ops, &cfg);
    assert(hw.infracfg[MT6768_INFRA_CG1_CLR / 4] == MT6768_INFRA_CG1_AUDIO_BIT);
    assert(hw.infracfg[MT6768_INFRA_CG2_CLR / 4] == (MT6768_INFRA_CG2_AUDIO26M_BIT | MT6768_INFRA_CG2_SPI3_BIT));
    assert((hw.apmixed[MT6768_APMIXED_APLL1_CON0 / 4] & 1U) == 1U);
    assert(hw.apmixed[MT6768_APMIXED_APLL1_CON2 / 4] == 0x3C7EA932U);
    /* GPIO 36, 37, 38 -> mode 2 in MODE4 (offset 0x340, nibbles 4, 5, 6) */
    uint32_t gpio36_mode = hw.gpio[(MT6768_GPIO_MODE_BASE + 4U * 0x10U) / 4];
    assert(((gpio36_mode >> 16) & 0x7U) == 2U);
    assert(((gpio36_mode >> 20) & 0x7U) == 2U);
    assert(((gpio36_mode >> 24) & 0x7U) == 2U);

    mt6768_afe_start_dl1(&ops, &cfg, 0x886D8000U, MT6768_AUDIO_RING_BYTES);
    assert((hw.afe[MT6768_AFE_AUDIO_TOP_CON1 / 4] & (0xFU << 4)) == 0U);
    assert(hw.afe[MT6768_AFE_DL1_BASE / 4] == 0x886D8000U);
    assert(hw.afe[MT6768_AFE_DL1_END / 4] == 0x886D8000U + MT6768_AUDIO_RING_BYTES - 1U);
    assert(hw.afe[MT6768_AFE_I2S_CON3 / 4] == MT6768_AFE_I2S_CON3_48K_16BIT_STD);
    assert((hw.afe[MT6768_AFE_CONN0 / 4] & (1U << 5)) != 0U);
    assert((hw.afe[MT6768_AFE_CONN1 / 4] & (1U << 6)) != 0U);
    assert((hw.afe[MT6768_AFE_DAC_CON0 / 4] & 0x3U) == 0x3U);

    hw.afe[MT6768_AFE_DL1_CUR / 4] = 0x886D8470U;
    assert(mt6768_afe_read_dl1_cur(&ops) == 0x886D8470U);

    mt6768_afe_stop_dl1(&ops);
    assert((hw.afe[MT6768_AFE_DAC_CON0 / 4] & 0x3U) == 0U);
    assert((hw.afe[MT6768_AFE_I2S_CON3 / 4] & 1U) == 0U);

    printf("PASS: test_mt6768_afe (udelay=%u us)\n", hw.total_udelay);
    return 0;
}
