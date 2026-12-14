/* SPDX-License-Identifier: MIT */
/*
 * mt6768_pmic_auxadc.h - MT6358 PMIC AUXADC reader and NTC thermistor helpers.
 *
 * Designed for OS-agnostic use over the MT6768 PMIC Wrapper (PWRAP) arbiter.
 * Uses integer-only arithmetic (-mgeneral-regs-only safe).
 */
#ifndef DW_POWER_MT6768_PMIC_AUXADC_H
#define DW_POWER_MT6768_PMIC_AUXADC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* MT6358 PMIC AUXADC register offsets (PWRAP 16-bit register space) */
#define MT6358_AUXADC_ADC0          0x1088U /* Channel N data: 0x1088 + (N << 1) */
#define MT6358_AUXADC_RQST0         0x1108U /* Channel 0..15 request bitmask */
#define MT6358_AUXADC_RDY_BIT       0x8000U /* Bit 15: conversion ready */
#define MT6358_AUXADC_VREF_MV       1800U   /* 1.8 V internal reference */

/* MT6358 AUXADC channel indices */
typedef enum mt6358_auxadc_ch {
    MT6358_AUXADC_CH_BATADC   = 0U, /* Battery voltage (VBAT), 15-bit, ratio 3:1 */
    MT6358_AUXADC_CH_VCDT     = 2U, /* Charger VBUS detect divider, 12-bit, ratio 1:1 */
    MT6358_AUXADC_CH_BAT_TEMP = 3U  /* Battery NTC thermistor voltage, 12-bit, ratio 2:1 */
} mt6358_auxadc_ch_t;

/* Minimal platform callbacks for serialized MT6358 PMIC access */
typedef struct mt6358_auxadc_ops {
    bool (*pmic_read)(void *ctx, uint32_t reg, uint32_t *out_val);
    bool (*pmic_write)(void *ctx, uint32_t reg, uint32_t val);
    void (*udelay)(void *ctx, uint32_t us);
    void *ctx;
} mt6358_auxadc_ops_t;

/*
 * Trigger a single MT6358 AUXADC conversion and return scaled millivolts.
 * Always clears RQST0 before returning so no channel stays latched.
 * out_raw is optional (may be NULL).
 */
bool mt6358_auxadc_read_mv(const mt6358_auxadc_ops_t *ops,
                           mt6358_auxadc_ch_t ch,
                           uint32_t *out_mv,
                           uint16_t *out_raw);

/*
 * Convert a Murata NCP03WF104 (100 kOhm @ 25 C) NTC divider voltage to millidegrees C.
 * pullup_mv: bias rail in mV (e.g. 2800 on merlinx).
 * pullup_ohm: series pull-up resistor in Ohms (e.g. 100000 on merlinx).
 */
bool mt6358_ntc_ncp03wf104_mcelsius(uint32_t adc_mv,
                                    uint32_t pullup_mv,
                                    uint32_t pullup_ohm,
                                    int32_t *out_mc);

#ifdef __cplusplus
}
#endif

#endif /* DW_POWER_MT6768_PMIC_AUXADC_H */
