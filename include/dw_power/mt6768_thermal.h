/* SPDX-License-Identifier: MIT */
/*
 * mt6768_thermal.h - MT6768 8-sensor die thermal controller (V1.5) & DVFS cap policy.
 *
 * OS-agnostic, integer-only (-mgeneral-regs-only safe) driver for MediaTek MT6768
 * thermal@1100b000 (3 controllers, 8 sensors TS1..TS8) backed by AUXADC channel 11,
 * APMIXEDSYS thermal buffer, INFRACFG_AO clocks/reset, and eFuse calibration.
 */
#ifndef DW_POWER_MT6768_THERMAL_H
#define DW_POWER_MT6768_THERMAL_H

#include "dw_dvfs_abi.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Physical base addresses on MT6768 */
#define MT6768_INFRACFG_AO_PA         0x10001000ULL
#define MT6768_AUXADC_PA              0x11001000ULL
#define MT6768_THERMAL_PA             0x1100b000ULL
#define MT6768_EFUSE_PA               0x11ce0000ULL
#define MT6768_EFUSE_THERM_OFFSET     0x0180U
#define MT6768_EFUSE_THERM_WORDS      15U

#define MT6768_THERM_NUM_SENSORS      8U
#define MT6768_THERM_NUM_CONTROLLERS  3U

/* Sanity bounds for calibrated die temperature (millidegrees C) */
#define MT6768_THERM_MIN_VALID_MC     (-20000)
#define MT6768_THERM_MAX_VALID_MC     150000

typedef struct mt6768_thermal_ops {
    uint32_t (*mmio_read32)(void *ctx, uintptr_t base, uint32_t offset);
    void     (*mmio_write32)(void *ctx, uintptr_t base, uint32_t offset, uint32_t val);
    void     (*udelay)(void *ctx, uint32_t us);
    void     *ctx;
    uintptr_t thermal_base;  /* Mapped 0x1100b000 (size >= 0x1000) */
    uintptr_t auxadc_base;   /* Mapped 0x11001000 (size >= 0x1000) */
    uintptr_t apmixed_base;  /* Mapped 0x1000c000 (size >= 0x1000) */
    uintptr_t infracfg_base; /* Mapped 0x10001000 (optional, 0 to skip clk/rst) */
    uintptr_t efuse_base;    /* Mapped 0x11ce0000 (optional, 0 to use defaults) */
} mt6768_thermal_ops_t;

typedef struct mt6768_thermal_cal {
    bool    efuse_valid;
    int32_t adc_ge;
    int32_t adc_oe;
    int32_t degc_cali;
    int32_t o_slope;
    int32_t o_slope_sign;
    int32_t vts[MT6768_THERM_NUM_SENSORS];
} mt6768_thermal_cal_t;

typedef struct mt6768_thermal_state {
    mt6768_thermal_ops_t ops;
    mt6768_thermal_cal_t cal;
    uint8_t              throttle_level; /* 0 = normal, 1 = warm, 2 = hot, 3 = critical */
    bool                 initialized;
} mt6768_thermal_state_t;

typedef struct mt6768_thermal_sample {
    uint8_t  valid_mask; /* Bit i set when sensor i produced a valid reading */
    uint8_t  hottest_sensor;
    uint16_t raw[MT6768_THERM_NUM_SENSORS];
    int32_t  temp_mc[MT6768_THERM_NUM_SENSORS];
    int32_t  max_mc;
} mt6768_thermal_sample_t;

typedef struct mt6768_thermal_caps {
    uint8_t  level;
    uint32_t cap_khz[DW_DOMAIN_COUNT]; /* 0 means no thermal cap (use governor default) */
} mt6768_thermal_caps_t;

/* Pure calibration & conversion helpers (also unit-testable on host) */
void    mt6768_thermal_default_cal(mt6768_thermal_cal_t *cal);
bool    mt6768_thermal_parse_efuse(const uint32_t buf[MT6768_EFUSE_THERM_WORDS],
                                   mt6768_thermal_cal_t *cal);
int32_t mt6768_thermal_raw_to_mcelsius(const mt6768_thermal_cal_t *cal,
                                       uint32_t sensor_idx,
                                       uint16_t raw);

/* Hardware initialization & sensor polling */
bool mt6768_thermal_init(mt6768_thermal_state_t *st, const mt6768_thermal_ops_t *ops);
bool mt6768_thermal_read_all(const mt6768_thermal_state_t *st, mt6768_thermal_sample_t *out);

/*
 * Conservative 4-level hysteresis DVFS throttling policy:
 *   L0 (<70 C, rel <65 C): uncapped (governor default, GPU 850 MHz ceiling)
 *   L1 (>=70 C, rel <65 C): A75 1750 MHz, A55 1500 MHz, CCI 1100 MHz, GPU 750 MHz
 *   L2 (>=80 C, rel <75 C): A75 1400 MHz, A55 1200 MHz, CCI  900 MHz, GPU 600 MHz
 *   L3 (>=90 C, rel <85 C): A75 1000 MHz, A55  900 MHz, CCI  700 MHz, GPU 400 MHz
 * Returns true if the throttle level changed.
 */
bool mt6768_thermal_eval_caps(mt6768_thermal_state_t *st,
                              int32_t max_mc,
                              mt6768_thermal_caps_t *out_caps);

#ifdef __cplusplus
}
#endif

#endif /* DW_POWER_MT6768_THERMAL_H */
