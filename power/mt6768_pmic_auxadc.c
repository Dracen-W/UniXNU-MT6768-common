/* SPDX-License-Identifier: MIT */
/*
 * mt6768_pmic_auxadc.c - MT6358 PMIC AUXADC single-shot reader & NTC conversion.
 */
#include "dw_power/mt6768_pmic_auxadc.h"
#include <stddef.h>

typedef struct auxadc_ch_desc {
    uint16_t mask;
    uint16_t avg_delay_us;
    uint8_t  res_bits;
    uint8_t  r_num;
    uint8_t  r_den;
} auxadc_ch_desc_t;

static bool auxadc_get_desc(mt6358_auxadc_ch_t ch, auxadc_ch_desc_t *out)
{
    switch (ch) {
    case MT6358_AUXADC_CH_BATADC:
        out->mask         = 0x7fffU;
        out->avg_delay_us = 1280U; /* 128 samples * 10 us */
        out->res_bits     = 15U;
        out->r_num        = 3U;
        out->r_den        = 1U;
        return true;
    case MT6358_AUXADC_CH_VCDT:
        out->mask         = 0x0fffU;
        out->avg_delay_us = 80U; /* 8 samples * 10 us */
        out->res_bits     = 12U;
        out->r_num        = 1U;
        out->r_den        = 1U;
        return true;
    case MT6358_AUXADC_CH_BAT_TEMP:
        out->mask         = 0x0fffU;
        out->avg_delay_us = 80U; /* 8 samples * 10 us */
        out->res_bits     = 12U;
        out->r_num        = 2U;
        out->r_den        = 1U;
        return true;
    default:
        return false;
    }
}

bool mt6358_auxadc_read_mv(const mt6358_auxadc_ops_t *ops,
                           mt6358_auxadc_ch_t ch,
                           uint32_t *out_mv,
                           uint16_t *out_raw)
{
    if (!ops || !ops->pmic_read || !ops->pmic_write || !ops->udelay || !out_mv) {
        return false;
    }

    auxadc_ch_desc_t desc;
    if (!auxadc_get_desc(ch, &desc)) {
        return false;
    }

    const uint32_t req_mask = 1U << (uint32_t)ch;
    const uint32_t data_reg = MT6358_AUXADC_ADC0 + ((uint32_t)ch << 1);

    if (!ops->pmic_write(ops->ctx, MT6358_AUXADC_RQST0, req_mask)) {
        return false;
    }

    ops->udelay(ops->ctx, desc.avg_delay_us);

    uint32_t val = 0U;
    bool ready = false;
    for (uint32_t tries = 0U; tries < 320U; ++tries) {
        if (!ops->pmic_read(ops->ctx, data_reg, &val)) {
            break;
        }
        if ((val & MT6358_AUXADC_RDY_BIT) != 0U) {
            ready = true;
            break;
        }
        ops->udelay(ops->ctx, 100U);
    }

    /* Always stop sampling request even on timeout */
    (void)ops->pmic_write(ops->ctx, MT6358_AUXADC_RQST0, 0U);

    if (!ready) {
        return false;
    }

    const uint16_t raw = (uint16_t)(val & desc.mask);
    if (out_raw) {
        *out_raw = raw;
    }

    const uint32_t full_scale = 1U << desc.res_bits;
    const uint64_t num = (uint64_t)raw * (uint64_t)desc.r_num * (uint64_t)MT6358_AUXADC_VREF_MV;
    const uint64_t den = (uint64_t)full_scale * (uint64_t)desc.r_den;
    *out_mv = (uint32_t)(num / den);
    return true;
}

/*
 * Murata NCP03WF104 (100 kOhm @ 25 C, B25/50 = 4250 K) resistance table in Ohms
 * from -20 C to +85 C in 5 C steps (descending resistance, ascending temperature).
 */
typedef struct ntc_point {
    int32_t  temp_mc;
    uint32_t ohm;
} ntc_point_t;

static const ntc_point_t kNcp03wf104Table[] = {
    { -20000, 1113367U },
    { -15000,  810861U },
    { -10000,  596800U },
    {  -5000,  443740U },
    {      0,  333118U },
    {   5000,  252360U },
    {  10000,  192857U },
    {  15000,  148612U },
    {  20000,  115423U },
    {  25000,  100000U },
    {  30000,   79222U },
    {  35000,   63167U },
    {  40000,   50677U },
    {  45000,   40904U },
    {  50000,   33195U },
    {  55000,   27091U },
    {  60000,   22224U },
    {  65000,   18323U },
    {  70000,   15184U },
    {  75000,   12635U },
    {  80000,   10566U },
    {  85000,    8873U },
};

bool mt6358_ntc_ncp03wf104_mcelsius(uint32_t adc_mv,
                                    uint32_t pullup_mv,
                                    uint32_t pullup_ohm,
                                    int32_t *out_mc)
{
    if (!out_mc || pullup_mv == 0U || pullup_ohm == 0U || adc_mv == 0U || adc_mv >= pullup_mv) {
        return false;
    }

    const uint64_t r_ntc64 = ((uint64_t)pullup_ohm * (uint64_t)adc_mv) / (uint64_t)(pullup_mv - adc_mv);
    if (r_ntc64 > 0xffffffffULL) {
        return false;
    }
    const uint32_t r_ntc = (uint32_t)r_ntc64;
    const size_t n = sizeof(kNcp03wf104Table) / sizeof(kNcp03wf104Table[0]);

    if (r_ntc >= kNcp03wf104Table[0].ohm) {
        *out_mc = kNcp03wf104Table[0].temp_mc;
        return true;
    }
    if (r_ntc <= kNcp03wf104Table[n - 1U].ohm) {
        *out_mc = kNcp03wf104Table[n - 1U].temp_mc;
        return true;
    }

    for (size_t i = 0U; i + 1U < n; ++i) {
        const uint32_t r_hi = kNcp03wf104Table[i].ohm;
        const uint32_t r_lo = kNcp03wf104Table[i + 1U].ohm;
        if (r_ntc <= r_hi && r_ntc >= r_lo) {
            const uint32_t span_r = r_hi - r_lo;
            const int32_t span_t  = kNcp03wf104Table[i + 1U].temp_mc - kNcp03wf104Table[i].temp_mc;
            if (span_r == 0U) {
                *out_mc = kNcp03wf104Table[i].temp_mc;
            } else {
                const int64_t delta = ((int64_t)(r_hi - r_ntc) * (int64_t)span_t) / (int64_t)span_r;
                *out_mc = kNcp03wf104Table[i].temp_mc + (int32_t)delta;
            }
            return true;
        }
    }
    return false;
}
