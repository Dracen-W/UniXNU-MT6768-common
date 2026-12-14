/* SPDX-License-Identifier: MIT */
/*
 * mt6768_thermal.c - MT6768 8-sensor die thermal controller (MTK V1.5) & DVFS cap policy.
 */
#include "dw_power/mt6768_thermal.h"
#include "dw_power/dw_pmic_mt6358.h"
#include <string.h>

/* INFRACFG_AO clock gate & reset registers */
#define INFRA_CG2_CLR_OFS            0x084U
#define INFRA_CG3_CLR_OFS            0x08cU
#define INFRA_CG2_THERM_BIT          (1U << 10)
#define INFRA_CG3_AUXADC_BIT         (1U << 10)
#define INFRA_RST0_SET_OFS           0x120U
#define INFRA_RST0_CLR_OFS           0x124U
#define INFRA_RST0_THERM_SWRST_BIT   (1U << 0)

/* APMIXEDSYS thermal buffer control */
#define APMIXED_TS_CON0              0x600U
#define APMIXED_TS_CON1              0x604U
#define APMIXED_TS_CON0_CLR_MASK     0x30000000U
#define APMIXED_TS_CON0_SET_BITS     0x00000003U

/* AUXADC registers (channel 11 for thermal) */
#define AUXADC_THERM_CH              11U
#define AUXADC_CON1_SET_V            0x008U
#define AUXADC_CON1_CLR_V            0x00cU
#define AUXADC_DATA_CH(ch)           (0x014U + ((ch) * 4U))

/* Thermal controller per-controller registers */
#define TEMP_MONCTL0                 0x000U
#define TEMP_MONCTL1                 0x004U
#define TEMP_MONCTL2                 0x008U
#define TEMP_MONIDET0                0x014U
#define TEMP_MONIDET1                0x018U
#define TEMP_MSRCTL0                 0x038U
#define TEMP_MSRCTL1                 0x03cU
#define TEMP_AHBPOLL                 0x040U
#define TEMP_AHBTO                   0x044U
#define TEMP_ADCMUX                  0x054U
#define TEMP_ADCEN                   0x060U
#define TEMP_PNPMUXADDR              0x064U
#define TEMP_ADCMUXADDR              0x068U
#define TEMP_ADCENADDR               0x074U
#define TEMP_ADCVALIDADDR            0x078U
#define TEMP_ADCVOLTADDR             0x07cU
#define TEMP_RDCTRL                  0x080U
#define TEMP_ADCVALIDMASK            0x084U
#define TEMP_ADCVOLTAGESHIFT         0x088U
#define TEMP_ADCWRITECTRL            0x08cU

#define TEMP_ADCWRITECTRL_PNP_WRITE  (1U << 0)
#define TEMP_ADCWRITECTRL_MUX_WRITE  (1U << 1)
#define TEMP_ADCVALIDMASK_HIGH       (1U << 5)
#define TEMP_MSRCTL1_PAUSE_MASK      0x0000010eU

static const uint32_t kControllerOffsets[MT6768_THERM_NUM_CONTROLLERS] = {
    0x000U, 0x100U, 0x200U
};

static const uint8_t kControllerSensors[MT6768_THERM_NUM_CONTROLLERS] = {
    3U, 3U, 2U
};

static const uint32_t kSensorAdcpnpOffsets[MT6768_THERM_NUM_SENSORS] = {
    0x048U, 0x04cU, 0x050U,
    0x148U, 0x14cU, 0x150U,
    0x248U, 0x24cU
};

static const uint32_t kSensorMsrOffsets[MT6768_THERM_NUM_SENSORS] = {
    0x090U, 0x094U, 0x098U,
    0x190U, 0x194U, 0x198U,
    0x290U, 0x294U
};

void mt6768_thermal_default_cal(mt6768_thermal_cal_t *cal)
{
    if (!cal) {
        return;
    }
    cal->efuse_valid  = false;
    cal->adc_ge       = 512;
    cal->adc_oe       = 512;
    cal->degc_cali    = 40;
    cal->o_slope      = 0;
    cal->o_slope_sign = 0;
    volatile int32_t *vts = cal->vts;
    for (uint32_t i = 0U; i < MT6768_THERM_NUM_SENSORS; ++i) {
        vts[i] = 260;
    }
}

bool mt6768_thermal_parse_efuse(const uint32_t buf[MT6768_EFUSE_THERM_WORDS],
                                mt6768_thermal_cal_t *cal)
{
    if (!buf || !cal) {
        return false;
    }

    mt6768_thermal_default_cal(cal);
    if ((buf[0] & 1U) == 0U) {
        return false;
    }

    cal->efuse_valid  = true;
    cal->adc_ge       = (int32_t)((buf[1] >> 22) & 0x3ffU);
    cal->adc_oe       = (int32_t)((buf[1] >> 12) & 0x3ffU);
    cal->degc_cali    = (int32_t)((buf[0] >> 1) & 0x3fU);
    cal->o_slope_sign = (int32_t)((buf[0] >> 7) & 0x1U);
    if (((buf[1] >> 9) & 0x1U) != 0U) {
        cal->o_slope = (int32_t)((buf[0] >> 26) & 0x3fU);
    } else {
        cal->o_slope = 0;
    }

    cal->vts[0] = (int32_t)((buf[0] >> 17) & 0x1ffU);
    cal->vts[1] = (int32_t)((buf[0] >> 8) & 0x1ffU);
    cal->vts[2] = (int32_t)(buf[1] & 0x1ffU);
    cal->vts[3] = (int32_t)((buf[2] >> 23) & 0x1ffU);
    cal->vts[4] = (int32_t)((buf[2] >> 5) & 0x1ffU);
    cal->vts[5] = (int32_t)(buf[14] & 0x1ffU);
    cal->vts[6] = (int32_t)((buf[14] >> 9) & 0x1ffU);
    cal->vts[7] = (int32_t)((buf[14] >> 18) & 0x1ffU);
    return true;
}

int32_t mt6768_thermal_raw_to_mcelsius(const mt6768_thermal_cal_t *cal,
                                       uint32_t sensor_idx,
                                       uint16_t raw)
{
    if (!cal || sensor_idx >= MT6768_THERM_NUM_SENSORS || raw == 0U) {
        return 0;
    }

    const int32_t raw_i   = (int32_t)(raw & 0x0fffU);
    const int32_t g_gain  = 10000 + (((cal->adc_ge - 512) * 10000) >> 12);
    const int32_t g_oe    = cal->adc_oe - 512;
    const int32_t fmt1    = cal->vts[sensor_idx] + 3350 - g_oe;
    const int32_t fmt2    = (cal->degc_cali * 10) >> 1;
    if (g_gain == 0) {
        return 0;
    }

    const int32_t x_roomt = (((fmt1 * 10000) >> 12) * 10000) / g_gain;
    int32_t tmp = (((((raw_i - g_oe) * 10000) >> 12) * 10000) / g_gain) - x_roomt;
    tmp = (tmp * 15) / 18;

    const int32_t denom = (cal->o_slope_sign == 0)
                              ? (1528 + cal->o_slope * 10)
                              : (1528 - cal->o_slope * 10);
    if (denom == 0) {
        return 0;
    }
    tmp = (tmp * 1000) / denom;
    tmp = -tmp;
    return (fmt2 + tmp) * 100;
}

static void init_controller(const mt6768_thermal_ops_t *ops, uint32_t ctrl_id)
{
    const uintptr_t ctrl_base = ops->thermal_base + kControllerOffsets[ctrl_id];
    const uint32_t auxadc_ch_bit = 1U << AUXADC_THERM_CH;
    const uint32_t auxadc_pa  = (uint32_t)MT6768_AUXADC_PA;
    const uint32_t apmixed_pa = (uint32_t)MT6768_APMIXED_PA;

    /* 66 MHz bus clock: period unit = 12 * 15.15 ns * 256 = 46.54 us */
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_MONCTL1, 12U);
    /* Filter interval = 1 unit (46.54 us), sensor interval = 429 units (~20 ms) */
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_MONCTL2, (1U << 16) | 429U);
    /* AHB poll interval = 768 (~10 us), 1 sample per measurement, max timeout */
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_AHBPOLL, 768U);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_MSRCTL0, 0U);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_AHBTO, 0xffffffffU);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_MONIDET0, 0U);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_MONIDET1, 0U);

    /* Program AHB transaction target physical addresses for AUXADC & APMIXEDSYS */
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCMUX, auxadc_ch_bit);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCMUXADDR, auxadc_pa + AUXADC_CON1_CLR_V);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_PNPMUXADDR, apmixed_pa + APMIXED_TS_CON1);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCEN, auxadc_ch_bit);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCENADDR, auxadc_pa + AUXADC_CON1_SET_V);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCVALIDADDR, auxadc_pa + AUXADC_DATA_CH(AUXADC_THERM_CH));
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCVOLTADDR, auxadc_pa + AUXADC_DATA_CH(AUXADC_THERM_CH));

    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_RDCTRL, 0U);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCVALIDMASK, TEMP_ADCVALIDMASK_HIGH | 12U);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCVOLTAGESHIFT, 0U);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCWRITECTRL, TEMP_ADCWRITECTRL_MUX_WRITE);

    const uint32_t monctl0 = (1U << kControllerSensors[ctrl_id]) - 1U;
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_MONCTL0, monctl0);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_ADCWRITECTRL,
                      TEMP_ADCWRITECTRL_PNP_WRITE | TEMP_ADCWRITECTRL_MUX_WRITE);

    uint32_t msrctl1 = ops->mmio_read32(ops->ctx, ctrl_base, TEMP_MSRCTL1);
    ops->mmio_write32(ops->ctx, ctrl_base, TEMP_MSRCTL1, msrctl1 & ~TEMP_MSRCTL1_PAUSE_MASK);
}

bool mt6768_thermal_init(mt6768_thermal_state_t *st, const mt6768_thermal_ops_t *ops)
{
    if (!st || !ops || !ops->mmio_read32 || !ops->mmio_write32 || !ops->udelay) {
        return false;
    }
    if (!ops->thermal_base || !ops->auxadc_base || !ops->apmixed_base) {
        return false;
    }

    memset(st, 0, sizeof(*st));
    st->ops = *ops;
    mt6768_thermal_default_cal(&st->cal);

    /* 1. Ungate AUXADC + Thermal clocks and pulse thermal controller soft reset */
    if (ops->infracfg_base) {
        ops->mmio_write32(ops->ctx, ops->infracfg_base, INFRA_CG3_CLR_OFS, INFRA_CG3_AUXADC_BIT);
        ops->mmio_write32(ops->ctx, ops->infracfg_base, INFRA_CG2_CLR_OFS, INFRA_CG2_THERM_BIT);
        ops->mmio_write32(ops->ctx, ops->infracfg_base, INFRA_RST0_SET_OFS, INFRA_RST0_THERM_SWRST_BIT);
        ops->udelay(ops->ctx, 10U);
        ops->mmio_write32(ops->ctx, ops->infracfg_base, INFRA_RST0_CLR_OFS, INFRA_RST0_THERM_SWRST_BIT);
    }

    /* 2. Read factory eFuse calibration if mapped */
    if (ops->efuse_base) {
        uint32_t buf[MT6768_EFUSE_THERM_WORDS];
        for (uint32_t i = 0U; i < MT6768_EFUSE_THERM_WORDS; ++i) {
            buf[i] = ops->mmio_read32(ops->ctx, ops->efuse_base, MT6768_EFUSE_THERM_OFFSET + (i * 4U));
        }
        (void)mt6768_thermal_parse_efuse(buf, &st->cal);
    }

    /* 3. Enable APMIXEDSYS thermal buffer */
    uint32_t ts_con0 = ops->mmio_read32(ops->ctx, ops->apmixed_base, APMIXED_TS_CON0);
    ts_con0 = (ts_con0 & ~APMIXED_TS_CON0_CLR_MASK) | APMIXED_TS_CON0_SET_BITS;
    ops->mmio_write32(ops->ctx, ops->apmixed_base, APMIXED_TS_CON0, ts_con0);
    ops->udelay(ops->ctx, 200U);

    /* 4. Configure sensor mux IDs (0..7) in ADCPNP registers */
    for (uint32_t i = 0U; i < MT6768_THERM_NUM_SENSORS; ++i) {
        ops->mmio_write32(ops->ctx, ops->thermal_base, kSensorAdcpnpOffsets[i], i);
    }

    /* 5. Initialize all 3 thermal controllers */
    for (uint32_t c = 0U; c < MT6768_THERM_NUM_CONTROLLERS; ++c) {
        init_controller(ops, c);
    }

    /* 6. Enable AUXADC channel 11 immediate sampling */
    ops->mmio_write32(ops->ctx, ops->auxadc_base, AUXADC_CON1_SET_V, 1U << AUXADC_THERM_CH);

    st->initialized = true;
    return true;
}

bool mt6768_thermal_read_all(const mt6768_thermal_state_t *st, mt6768_thermal_sample_t *out)
{
    if (!st || !st->initialized || !out) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->max_mc = MT6768_THERM_MIN_VALID_MC;

    for (uint32_t i = 0U; i < MT6768_THERM_NUM_SENSORS; ++i) {
        const uint32_t reg = st->ops.mmio_read32(st->ops.ctx, st->ops.thermal_base, kSensorMsrOffsets[i]);
        const uint16_t raw = (uint16_t)(reg & 0x0fffU);
        out->raw[i] = raw;
        if (raw == 0U) {
            continue;
        }
        const int32_t mc = mt6768_thermal_raw_to_mcelsius(&st->cal, i, raw);
        if (mc < MT6768_THERM_MIN_VALID_MC || mc > MT6768_THERM_MAX_VALID_MC) {
            continue;
        }
        out->temp_mc[i] = mc;
        out->valid_mask |= (uint8_t)(1U << i);
        if (mc >= out->max_mc) {
            out->max_mc = mc;
            out->hottest_sensor = (uint8_t)i;
        }
    }

    return out->valid_mask != 0U;
}

bool mt6768_thermal_eval_caps(mt6768_thermal_state_t *st,
                              int32_t max_mc,
                              mt6768_thermal_caps_t *out_caps)
{
    if (!st || !out_caps) {
        return false;
    }

    /* Conservative tiered thresholds with 5 C release hysteresis */
    static const int32_t kTripUpMc[3]   = { 70000, 80000, 90000 };
    static const int32_t kTripDownMc[3] = { 65000, 75000, 85000 };

    uint8_t level = st->throttle_level;
    while (level < 3U && max_mc >= kTripUpMc[level]) {
        level++;
    }
    while (level > 0U && max_mc < kTripDownMc[level - 1U]) {
        level--;
    }

    const bool changed = (level != st->throttle_level);
    st->throttle_level = level;

    static const uint32_t kLevelCaps[4][DW_DOMAIN_COUNT] = {
        /* CPU_LITTLE, CPU_BIG,   CCI,       GPU (0 = governor configured max) */
        {  0U,         0U,        0U,        0U       }, /* L0: Normal (<70 C) */
        {  1500000U,   1750000U,  1100000U,  750000U  }, /* L1: Warm (>=70 C) */
        {  1200000U,   1400000U,   900000U,  600000U  }, /* L2: Hot (>=80 C) */
        {   900000U,   1000000U,   700000U,  400000U  }, /* L3: Critical (>=90 C) */
    };

    out_caps->level = level;
    for (uint32_t d = 0U; d < DW_DOMAIN_COUNT; ++d) {
        out_caps->cap_khz[d] = kLevelCaps[level][d];
    }
    return changed;
}
