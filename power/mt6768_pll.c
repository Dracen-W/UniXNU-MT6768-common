/* SPDX-License-Identifier: MIT */
/*
 * mt6768_pll.c - Glitch-free APMIXSYS PLL frequency programming for MT6768.
 *
 * Ordering guarantees no transient over-clocking when changing POSDIV + DDS:
 *   - Increasing output freq (or decreasing divider): update DDS first (while divider
 *     is still large), wait 20 us, then write smaller POSDIV.
 *   - Decreasing output freq (or increasing divider): write larger POSDIV first
 *     (immediately lowering output freq), wait 2 us, then update DDS with PCW_CHG.
 */
#include "dw_power/dw_pmic_mt6358.h"

static uint32_t domain_con1_offset(dw_power_domain_t domain)
{
    switch (domain) {
    case DW_DOMAIN_CPU_LITTLE: return MT6768_ARMPLL_LL_CON1;
    case DW_DOMAIN_CPU_BIG:    return MT6768_ARMPLL_L_CON1;
    case DW_DOMAIN_CCI:        return MT6768_CCIPLL_CON1;
    case DW_DOMAIN_GPU:        return MT6768_GPUPLL_CON1;
    default:                   return 0U;
    }
}

static uint32_t pll_con1_to_khz(uint32_t con1)
{
    uint32_t posdiv = 1U << ((con1 >> 24) & 7U);
    uint64_t dds = (uint64_t)(con1 & 0x3FFFFFU);
    /* fin = 26000 kHz; f_out = (dds * 26000) / (2^14 * posdiv) */
    return (uint32_t)((dds * 26000ULL) / ((1ULL << 14) * posdiv));
}

static uint32_t pll_khz_to_dds(uint32_t vco_khz)
{
    return (uint32_t)((((uint64_t)vco_khz << 14) + 13000ULL) / 26000ULL) & 0x3FFFFFU;
}

uint32_t dw_pll_read_khz(const dw_dvfs_platform_ops_t *ops, dw_power_domain_t domain)
{
    if (!ops || !ops->apmixed_base) {
        return 0U;
    }
    uint32_t off = domain_con1_offset(domain);
    if (off == 0U) {
        return 0U;
    }
    return pll_con1_to_khz(ops->mmio_read32(ops->ctx, ops->apmixed_base, off));
}

bool dw_pll_set_freq_khz(const dw_dvfs_platform_ops_t *ops,
                         dw_power_domain_t domain,
                         uint32_t freq_khz,
                         uint8_t posdiv_sel,
                         bool scaling_up)
{
    if (!ops || !ops->apmixed_base || freq_khz == 0U) {
        return false;
    }
    uint32_t off = domain_con1_offset(domain);
    if (off == 0U) {
        return false;
    }

    /* Ensure GPUPLL power & enable bits are active before programming GPUPLL_CON1 */
    if (domain == DW_DOMAIN_GPU) {
        uint32_t pwr = ops->mmio_read32(ops->ctx, ops->apmixed_base, MT6768_GPUPLL_PWR_CON0);
        if ((pwr & 1U) == 0U) {
            ops->mmio_write32(ops->ctx, ops->apmixed_base, MT6768_GPUPLL_PWR_CON0, pwr | 1U);
            ops->udelay(ops->ctx, 2U);
            ops->mmio_write32(ops->ctx, ops->apmixed_base, MT6768_GPUPLL_PWR_CON0, (pwr | 1U) & ~2U);
            ops->udelay(ops->ctx, 2U);
        }
        uint32_t con0 = ops->mmio_read32(ops->ctx, ops->apmixed_base, MT6768_GPUPLL_CON0);
        if ((con0 & 1U) == 0U) {
            ops->mmio_write32(ops->ctx, ops->apmixed_base, MT6768_GPUPLL_CON0, con0 | 1U);
            ops->udelay(ops->ctx, 20U);
        }
    }

    uint32_t con1 = ops->mmio_read32(ops->ctx, ops->apmixed_base, off);
    uint32_t cur_posdiv_sel = (con1 >> 24) & 7U;
    uint32_t new_posdiv_sel = posdiv_sel & 7U;
    uint32_t vco_khz = freq_khz << new_posdiv_sel;
    uint32_t new_dds = pll_khz_to_dds(vco_khz);

    if (new_posdiv_sel == cur_posdiv_sel) {
        /* Single atomic DDS + PCW_CHG write when divider is unchanged */
        uint32_t next = (con1 & ~0x3FFFFFU) | new_dds | (1U << 31);
        ops->mmio_write32(ops->ctx, ops->apmixed_base, off, next);
        ops->udelay(ops->ctx, 20U);
        return true;
    }

    if (scaling_up && new_posdiv_sel < cur_posdiv_sel) {
        /* Divider shrinks: update DDS first while divider is larger, then shrink POSDIV */
        uint32_t step1 = (con1 & ~0x3FFFFFU) | new_dds | (1U << 31);
        ops->mmio_write32(ops->ctx, ops->apmixed_base, off, step1);
        ops->udelay(ops->ctx, 20U);
        uint32_t step2 = (ops->mmio_read32(ops->ctx, ops->apmixed_base, off) & ~(7U << 24)) |
                         (new_posdiv_sel << 24);
        ops->mmio_write32(ops->ctx, ops->apmixed_base, off, step2);
        ops->udelay(ops->ctx, 2U);
    } else {
        /* Divider grows (or scaling down): increase POSDIV first to drop freq, then update DDS */
        uint32_t step1 = (con1 & ~(7U << 24)) | (new_posdiv_sel << 24);
        ops->mmio_write32(ops->ctx, ops->apmixed_base, off, step1);
        ops->udelay(ops->ctx, 2U);
        uint32_t step2 = (ops->mmio_read32(ops->ctx, ops->apmixed_base, off) & ~0x3FFFFFU) |
                         new_dds | (1U << 31);
        ops->mmio_write32(ops->ctx, ops->apmixed_base, off, step2);
        ops->udelay(ops->ctx, 20U);
    }
    return true;
}

bool dw_pll_set_opp(const dw_dvfs_platform_ops_t *ops,
                    dw_power_domain_t domain,
                    const dw_opp_entry_t *opp,
                    bool scaling_up)
{
    if (!opp) {
        return false;
    }
    return dw_pll_set_freq_khz(ops, domain, opp->freq_khz, opp->posdiv_sel, scaling_up);
}
