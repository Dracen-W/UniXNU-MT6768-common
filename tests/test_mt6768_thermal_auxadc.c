/* SPDX-License-Identifier: MIT */
/*
 * test_mt6768_thermal_auxadc.c - Host unit tests for MT6358 AUXADC and MT6768 thermal.
 */
#include "dw_power/mt6768_pmic_auxadc.h"
#include "dw_power/mt6768_thermal.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct fake_pmic {
    uint32_t last_rqst0;
    uint32_t rqst_writes;
    uint16_t adc_raw[16];
    bool     ready;
    uint32_t delay_us_total;
} fake_pmic_t;

static bool fake_pmic_read(void *ctx, uint32_t reg, uint32_t *out_val)
{
    fake_pmic_t *p = (fake_pmic_t *)ctx;
    if (reg >= MT6358_AUXADC_ADC0 && reg < MT6358_AUXADC_ADC0 + 32U) {
        uint32_t ch = (reg - MT6358_AUXADC_ADC0) >> 1;
        *out_val = (uint32_t)p->adc_raw[ch] | (p->ready ? MT6358_AUXADC_RDY_BIT : 0U);
        return true;
    }
    *out_val = 0U;
    return true;
}

static bool fake_pmic_write(void *ctx, uint32_t reg, uint32_t val)
{
    fake_pmic_t *p = (fake_pmic_t *)ctx;
    if (reg == MT6358_AUXADC_RQST0) {
        p->last_rqst0 = val;
        p->rqst_writes++;
    }
    return true;
}

static void fake_udelay(void *ctx, uint32_t us)
{
    fake_pmic_t *p = (fake_pmic_t *)ctx;
    p->delay_us_total += us;
}

static void test_pmic_auxadc(void)
{
    fake_pmic_t pmic;
    memset(&pmic, 0, sizeof(pmic));
    pmic.ready = true;
    /* BATADC: 4000 mV -> raw = 4000 * 32768 / (3 * 1800) = 24272 */
    pmic.adc_raw[MT6358_AUXADC_CH_BATADC] = 24272U;
    /* VCDT: 500 mV -> raw = 500 * 4096 / 1800 = 1138 */
    pmic.adc_raw[MT6358_AUXADC_CH_VCDT] = 1138U;
    /* BAT_TEMP: 1400 mV (half of 2800 mV pullup -> 100kOhm = 25 C) -> raw = 1400 * 4096 / 3600 = 1593 */
    pmic.adc_raw[MT6358_AUXADC_CH_BAT_TEMP] = 1593U;

    mt6358_auxadc_ops_t ops = {
        .pmic_read  = fake_pmic_read,
        .pmic_write = fake_pmic_write,
        .udelay     = fake_udelay,
        .ctx        = &pmic,
    };

    uint32_t mv = 0U;
    uint16_t raw = 0U;
    assert(mt6358_auxadc_read_mv(&ops, MT6358_AUXADC_CH_BATADC, &mv, &raw));
    assert(raw == 24272U);
    assert(mv >= 3999U && mv <= 4001U);
    assert(pmic.last_rqst0 == 0U); /* always cleared after read */

    assert(mt6358_auxadc_read_mv(&ops, MT6358_AUXADC_CH_VCDT, &mv, NULL));
    assert(mv >= 499U && mv <= 501U);

    assert(mt6358_auxadc_read_mv(&ops, MT6358_AUXADC_CH_BAT_TEMP, &mv, NULL));
    assert(mv >= 1399U && mv <= 1401U);

    int32_t ntc_mc = 0;
    assert(mt6358_ntc_ncp03wf104_mcelsius(mv, 2800U, 100000U, &ntc_mc));
    assert(ntc_mc >= 24500 && ntc_mc <= 25500);

    /* Timeout test: ready=false must still clear RQST0 and return false */
    pmic.ready = false;
    assert(!mt6358_auxadc_read_mv(&ops, MT6358_AUXADC_CH_BATADC, &mv, NULL));
    assert(pmic.last_rqst0 == 0U);
}

typedef struct fake_therm_hw {
    uint32_t thermal[0x400 / 4];
    uint32_t auxadc[0x100 / 4];
    uint32_t apmixed[0x800 / 4];
    uint32_t infracfg[0x200 / 4];
    uint32_t efuse[0x200 / 4];
    uint32_t udelay_us;
} fake_therm_hw_t;

static uint32_t fake_mmio_read32(void *ctx, uintptr_t base, uint32_t offset)
{
    (void)ctx;
    return *(const uint32_t *)(base + offset);
}

static void fake_mmio_write32(void *ctx, uintptr_t base, uint32_t offset, uint32_t val)
{
    (void)ctx;
    *(uint32_t *)(base + offset) = val;
}

static void fake_therm_udelay(void *ctx, uint32_t us)
{
    fake_therm_hw_t *hw = (fake_therm_hw_t *)ctx;
    hw->udelay_us += us;
}

static void test_thermal_driver(void)
{
    fake_therm_hw_t hw;
    memset(&hw, 0, sizeof(hw));

    /* Populate a valid synthetic eFuse calibration block:
     * valid=1, degc_cali=50 (25.0 C), o_slope_sign=0, o_slope=0,
     * adc_ge=512, adc_oe=512, vts[0..7]=260. */
    uint32_t *ef = &hw.efuse[MT6768_EFUSE_THERM_OFFSET / 4U];
    ef[0]  = 1U | (50U << 1) | (260U << 8) | (260U << 17);
    ef[1]  = (260U << 0) | (512U << 12) | (512U << 22);
    ef[2]  = (260U << 5) | (260U << 23);
    ef[14] = (260U << 0) | (260U << 9) | (260U << 18);

    mt6768_thermal_ops_t ops = {
        .mmio_read32   = fake_mmio_read32,
        .mmio_write32  = fake_mmio_write32,
        .udelay        = fake_therm_udelay,
        .ctx           = &hw,
        .thermal_base  = (uintptr_t)hw.thermal,
        .auxadc_base   = (uintptr_t)hw.auxadc,
        .apmixed_base  = (uintptr_t)hw.apmixed,
        .infracfg_base = (uintptr_t)hw.infracfg,
        .efuse_base    = (uintptr_t)hw.efuse,
    };

    mt6768_thermal_state_t st;
    assert(mt6768_thermal_init(&st, &ops));
    assert(st.initialized);
    assert(st.cal.efuse_valid);
    assert(st.cal.degc_cali == 50);
    assert(st.cal.adc_ge == 512 && st.cal.adc_oe == 512);
    for (uint32_t i = 0U; i < MT6768_THERM_NUM_SENSORS; ++i) {
        assert(st.cal.vts[i] == 260);
    }

    /* Check AUXADC CH11 kick and APMIXEDSYS buffer enable */
    assert((hw.auxadc[0x008 / 4] & (1U << 11)) != 0U);
    assert((hw.apmixed[0x600 / 4] & 0x3U) == 0x3U);

    /* When raw == vts + 3350 = 3610, temp should equal degc_cali * 500 mC = 25000 mC */
    hw.thermal[0x090 / 4] = 3610U; /* TS1 = 25.0 C */
    hw.thermal[0x190 / 4] = 3400U; /* TS4 hotter than 25.0 C (lower raw -> higher temp) */

    mt6768_thermal_sample_t samp;
    assert(mt6768_thermal_read_all(&st, &samp));
    assert((samp.valid_mask & 0x09U) == 0x09U);
    assert(samp.temp_mc[0] == 25000);
    assert(samp.temp_mc[3] > 50000 && samp.temp_mc[3] < 60000);
    assert(samp.hottest_sensor == 3U);
    assert(samp.max_mc == samp.temp_mc[3]);

    /* Hysteresis policy tests */
    mt6768_thermal_caps_t caps;
    assert(!mt6768_thermal_eval_caps(&st, 68000, &caps));
    assert(caps.level == 0U && caps.cap_khz[DW_DOMAIN_GPU] == 0U);

    assert(mt6768_thermal_eval_caps(&st, 71000, &caps));
    assert(caps.level == 1U && caps.cap_khz[DW_DOMAIN_CPU_BIG] == 1750000U && caps.cap_khz[DW_DOMAIN_GPU] == 750000U);

    /* Stay at L1 while at 66 C (above 65 C release threshold) */
    assert(!mt6768_thermal_eval_caps(&st, 66000, &caps));
    assert(caps.level == 1U);

    /* Jump straight to L3 at 91 C */
    assert(mt6768_thermal_eval_caps(&st, 91000, &caps));
    assert(caps.level == 3U && caps.cap_khz[DW_DOMAIN_CPU_BIG] == 1000000U && caps.cap_khz[DW_DOMAIN_GPU] == 400000U);

    /* Drop to 84 C -> L2 */
    assert(mt6768_thermal_eval_caps(&st, 84000, &caps));
    assert(caps.level == 2U && caps.cap_khz[DW_DOMAIN_GPU] == 600000U);

    /* Drop to 60 C -> L0 */
    assert(mt6768_thermal_eval_caps(&st, 60000, &caps));
    assert(caps.level == 0U && caps.cap_khz[DW_DOMAIN_CPU_BIG] == 0U);
}

int main(void)
{
    test_pmic_auxadc();
    test_thermal_driver();
    printf("PASS: test_mt6768_thermal_auxadc\n");
    return 0;
}
