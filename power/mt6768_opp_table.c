/* SPDX-License-Identifier: MIT */
/*
 * mt6768_opp_table.c - Verified MT6768 (Helio G85 / merlinx) OPP tables.
 *
 * Frequencies and voltages match android_kernel_xiaomi_mt6768_S (4.19) and
 * mt6768-kernel-6.18 (6.18). Entries are ordered strictly ascending by freq_khz
 * (index 0 = lowest idle OPP, last index = highest turbo OPP).
 *
 * VCO range safety: MT6768 APMIXSYS PLL VCO must stay in [1500, 3800] MHz:
 *   posdiv_sel = 0 (/1) for freq >= 1500 MHz
 *   posdiv_sel = 1 (/2) for 750..1499 MHz (and A55-LL up to 1700 MHz -> VCO 3400 MHz)
 *   posdiv_sel = 2 (/4) for 375..749 MHz (and Mali-G52 400..950 MHz -> VCO 1600..3800 MHz)
 *   posdiv_sel = 3 (/8) for 299..399 MHz (VCO 2392..3192 MHz)
 */
#include "dw_power/dw_pmic_mt6358.h"

#define OPP_STEP(uv) ((uint8_t)(((uv) - MT6358_VOLT_BASE_UV) / MT6358_VOLT_STEP_UV))
#define MT6358_VSRAM_MAX_UV 1118750U
#define VSRAM_RAW(uv) (((uv) + 100000U) < MT6358_VSRAM_MIN_UV ? MT6358_VSRAM_MIN_UV : ((uv) + 100000U))
#define VSRAM_FOR(uv) (VSRAM_RAW(uv) > MT6358_VSRAM_MAX_UV ? MT6358_VSRAM_MAX_UV : VSRAM_RAW(uv))
#define MAKE_OPP(f_khz, v_uv, pdiv) \
    { (f_khz), (v_uv), VSRAM_FOR(v_uv), (pdiv), OPP_STEP(v_uv), OPP_STEP(VSRAM_FOR(v_uv)), 0U }

/* 6x Cortex-A55 little cluster (ARMPLL_LL, VPROC12) — 16 levels, 500..1700 MHz */
static const dw_opp_entry_t kMt6768LittleOpps[] = {
    MAKE_OPP( 500000U,  650000U, 2U), /* VCO 2000 MHz */
    MAKE_OPP( 774000U,  675000U, 1U), /* VCO 1548 MHz */
    MAKE_OPP( 850000U,  700000U, 1U),
    MAKE_OPP( 900000U,  718750U, 1U),
    MAKE_OPP( 950000U,  731250U, 1U),
    MAKE_OPP( 999000U,  743750U, 1U),
    MAKE_OPP(1050000U,  762500U, 1U),
    MAKE_OPP(1100000U,  775000U, 1U),
    MAKE_OPP(1175000U,  800000U, 1U),
    MAKE_OPP(1275000U,  831250U, 1U),
    MAKE_OPP(1325000U,  843750U, 1U),
    MAKE_OPP(1375000U,  856250U, 1U), /* Efficiency knee */
    MAKE_OPP(1450000U,  881250U, 1U),
    MAKE_OPP(1500000U,  893750U, 1U),
    MAKE_OPP(1625000U,  931250U, 1U),
    MAKE_OPP(1700000U,  962500U, 1U), /* VCO 3400 MHz (matches merlinx bring-up) */
};

/* 2x Cortex-A75 big cluster (ARMPLL_L, VPROC11) — 16 levels, 850..2000 MHz */
static const dw_opp_entry_t kMt6768BigOpps[] = {
    MAKE_OPP( 850000U,  675000U, 1U), /* VCO 1700 MHz */
    MAKE_OPP( 909000U,  700000U, 1U),
    MAKE_OPP( 998000U,  731250U, 1U),
    MAKE_OPP(1087000U,  768750U, 1U),
    MAKE_OPP(1176000U,  800000U, 1U),
    MAKE_OPP(1295000U,  843750U, 1U),
    MAKE_OPP(1354000U,  868750U, 1U),
    MAKE_OPP(1443000U,  900000U, 1U),
    MAKE_OPP(1532000U,  931250U, 0U), /* VCO 1532 MHz */
    MAKE_OPP(1621000U,  968750U, 0U), /* Efficiency knee */
    MAKE_OPP(1710000U, 1000000U, 0U),
    MAKE_OPP(1800000U, 1031250U, 0U),
    MAKE_OPP(1850000U, 1050000U, 0U),
    MAKE_OPP(1900000U, 1062500U, 0U),
    MAKE_OPP(1950000U, 1075000U, 0U),
    MAKE_OPP(2000000U, 1087500U, 0U), /* VCO 2000 MHz */
};

/* CCI bus (CCIPLL, shares VPROC12 with A55-LL) — 16 levels, 500..1187 MHz (4.19 safe cap) */
static const dw_opp_entry_t kMt6768CciOpps[] = {
    MAKE_OPP( 500000U,  650000U, 2U), /* VCO 2000 MHz */
    MAKE_OPP( 558000U,  675000U, 2U),
    MAKE_OPP( 593000U,  693750U, 2U),
    MAKE_OPP( 628000U,  706250U, 2U),
    MAKE_OPP( 663000U,  718750U, 2U),
    MAKE_OPP( 698000U,  731250U, 2U),
    MAKE_OPP( 733000U,  750000U, 2U),
    MAKE_OPP( 768000U,  762500U, 1U), /* VCO 1536 MHz */
    MAKE_OPP( 821000U,  781250U, 1U),
    MAKE_OPP( 856000U,  800000U, 1U),
    MAKE_OPP( 909000U,  818750U, 1U),
    MAKE_OPP( 961000U,  837500U, 1U),
    MAKE_OPP(1014000U,  862500U, 1U),
    MAKE_OPP(1049000U,  875000U, 1U),
    MAKE_OPP(1120000U,  900000U, 1U),
    MAKE_OPP(1187000U,  943750U, 1U), /* VCO 2374 MHz */
};

/* Mali-G52 MC2 (GPUPLL/MFGPLL, VGPU + VSRAM_GPU) — 32 levels, 299..1000 MHz */
static const dw_opp_entry_t kMt6768GpuOpps[] = {
    MAKE_OPP( 299000U,  612500U, 3U), /* VCO 2392 MHz */
    MAKE_OPP( 315000U,  618750U, 3U),
    MAKE_OPP( 332000U,  625000U, 3U),
    MAKE_OPP( 349000U,  631250U, 3U),
    MAKE_OPP( 366000U,  637500U, 3U),
    MAKE_OPP( 383000U,  643750U, 3U),
    MAKE_OPP( 400000U,  643750U, 2U), /* VCO 1600 MHz */
    MAKE_OPP( 417000U,  650000U, 2U),
    MAKE_OPP( 434000U,  656250U, 2U),
    MAKE_OPP( 450000U,  662500U, 2U),
    MAKE_OPP( 467000U,  668750U, 2U),
    MAKE_OPP( 484000U,  668750U, 2U),
    MAKE_OPP( 509000U,  681250U, 2U),
    MAKE_OPP( 535000U,  687500U, 2U),
    MAKE_OPP( 560000U,  693750U, 2U),
    MAKE_OPP( 586000U,  700000U, 2U),
    MAKE_OPP( 611000U,  706250U, 2U),
    MAKE_OPP( 637000U,  712500U, 2U),
    MAKE_OPP( 663000U,  725000U, 2U),
    MAKE_OPP( 690000U,  737500U, 2U),
    MAKE_OPP( 716000U,  750000U, 2U),
    MAKE_OPP( 743000U,  756250U, 2U),
    MAKE_OPP( 769000U,  768750U, 2U),
    MAKE_OPP( 796000U,  781250U, 2U),
    MAKE_OPP( 823000U,  793750U, 2U),
    MAKE_OPP( 850000U,  800000U, 2U), /* VCO 3400 MHz */
    MAKE_OPP( 875000U,  825000U, 2U),
    MAKE_OPP( 900000U,  850000U, 2U),
    MAKE_OPP( 925000U,  875000U, 2U),
    MAKE_OPP( 950000U,  900000U, 2U),
    MAKE_OPP( 975000U,  925000U, 1U), /* VCO 1950 MHz */
    MAKE_OPP(1000000U,  950000U, 1U), /* VCO 2000 MHz */
};

const dw_opp_entry_t *dw_dvfs_get_opp_table(dw_power_domain_t domain, size_t *out_count)
{
    switch (domain) {
    case DW_DOMAIN_CPU_LITTLE:
        if (out_count) *out_count = sizeof(kMt6768LittleOpps) / sizeof(kMt6768LittleOpps[0]);
        return kMt6768LittleOpps;
    case DW_DOMAIN_CPU_BIG:
        if (out_count) *out_count = sizeof(kMt6768BigOpps) / sizeof(kMt6768BigOpps[0]);
        return kMt6768BigOpps;
    case DW_DOMAIN_CCI:
        if (out_count) *out_count = sizeof(kMt6768CciOpps) / sizeof(kMt6768CciOpps[0]);
        return kMt6768CciOpps;
    case DW_DOMAIN_GPU:
        if (out_count) *out_count = sizeof(kMt6768GpuOpps) / sizeof(kMt6768GpuOpps[0]);
        return kMt6768GpuOpps;
    default:
        if (out_count) *out_count = 0U;
        return NULL;
    }
}

/*
 * Resolve a safe continuous OPP envelope for any arbitrary freq_khz.
 * Uses the lowest verified discrete OPP entry with freq_khz >= requested frequency
 * for safe Vcore/Vsram/POSDIV bounds while preserving the exact requested freq_khz.
 * On MT6768 GPU, 400..950 MHz shares posdiv_sel=2 (/4, VCO 1600..3800 MHz), so
 * continuous DDS stepping stays glitch-free without divider changes.
 */
bool dw_opp_envelope_for_freq(dw_power_domain_t domain,
                              uint32_t freq_khz,
                              dw_opp_entry_t *out_opp)
{
    if (!out_opp) {
        return false;
    }
    size_t count = 0U;
    const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table(domain, &count);
    if (!tbl || count == 0U) {
        return false;
    }
    if (freq_khz <= tbl[0].freq_khz) {
        *out_opp = tbl[0];
    } else if (freq_khz >= tbl[count - 1U].freq_khz) {
        *out_opp = tbl[count - 1U];
    } else {
        *out_opp = tbl[count - 1U];
        for (size_t i = 0U; i < count; ++i) {
            if (tbl[i].freq_khz >= freq_khz) {
                *out_opp = tbl[i];
                out_opp->freq_khz = freq_khz;
                break;
            }
        }
    }
    /* Keep Vgpu/Vproc within MT6358 Vsram-Vcore <= 200 mV tracking invariant (Vsram_min=850 mV -> Vcore>=650 mV). */
    const uint32_t min_tracked_uv = MT6358_VSRAM_MIN_UV - 200000U;
    if (out_opp->volt_uv < min_tracked_uv) {
        out_opp->volt_uv = min_tracked_uv;
        out_opp->volt_step = OPP_STEP(min_tracked_uv);
    }
    return true;
}
