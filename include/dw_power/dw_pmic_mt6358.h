/* SPDX-License-Identifier: MIT */
/*
 * dw_pmic_mt6358.h - MT6768 PWRAP + MT6358 PMIC rail registers and tracking API.
 *
 * Register offsets verified against merlinx hardware bring-up and MT6768 kernels.
 */
#ifndef DW_POWER_PMIC_MT6358_H
#define DW_POWER_PMIC_MT6358_H

#include "dw_dvfs_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* MT6768 physical base addresses (informational for platform mappers) */
#define MT6768_APMIXED_PA          0x1000c000ULL
#define MT6768_PWRAP_PA            0x1000d000ULL

/* PWRAP WACS2 registers */
#define MT6768_PWRAP_WACS2_CMD     0x0c20U
#define MT6768_PWRAP_WACS2_RDATA   0x0c24U
#define MT6768_PWRAP_WACS2_VLDCLR  0x0c28U
#define MT6768_PWRAP_FSM_IDLE      0U
#define MT6768_PWRAP_FSM_WFVLDCLR  6U

/* APMIXSYS PLL registers */
#define MT6768_ARMPLL_L_CON1       0x020cU /* Cortex-A75 big cores (VPROC11) */
#define MT6768_ARMPLL_LL_CON1      0x021cU /* Cortex-A55 little cores (VPROC12) */
#define MT6768_CCIPLL_CON1         0x022cU /* CCI bus (shares VPROC12) */
#define MT6768_GPUPLL_CON0         0x0248U /* MFGPLL / GPUPLL CON0 (bit 0 = EN) */
#define MT6768_GPUPLL_CON1         0x024cU /* MFGPLL / GPUPLL CON1 (CHG|POSDIV|DDS) */
#define MT6768_GPUPLL_PWR_CON0     0x0254U /* MFGPLL / GPUPLL PWR_CON0 (PWR_ON|ISO) */

/* MT6358 PMIC buck & SRAM LDO registers */
#define MT6358_VPROC11_DBG0        0x139eU /* Actual VPROC11 step [6:0] */
#define MT6358_VPROC11_ELR0        0x13a6U /* Target VPROC11 step [6:0] */
#define MT6358_VPROC12_DBG0        0x141eU /* Actual VPROC12 step [6:0] */
#define MT6358_VPROC12_ELR0        0x1426U /* Target VPROC12 step [6:0] */
#define MT6358_VGPU_DBG0           0x151eU /* Actual VGPU step [6:0] */
#define MT6358_VGPU_ELR0           0x1526U /* Target VGPU step [6:0] */

#define MT6358_VSRAM_PROC11_DBG0   0x1b60U /* Actual VSRAM_PROC11 step [14:8] */
#define MT6358_VSRAM_PROC11_TRACK  0x1b64U /* Bit 0 = HW tracking enable */
#define MT6358_VSRAM_PROC12_TRACK  0x1b6cU
#define MT6358_VSRAM_PROC12_DBG0   0x1ba2U /* Actual VSRAM_PROC12 step [14:8] */
#define MT6358_VSRAM_GPU_DBG0      0x1be2U /* Actual VSRAM_GPU step [14:8] */
#define MT6358_VSRAM_PROC11_CON0   0x1beeU /* Target VSRAM_PROC11 step [6:0] */
#define MT6358_VSRAM_PROC12_CON1   0x1bf0U /* Target VSRAM_PROC12 step [6:0] */
#define MT6358_VSRAM_GPU_CON3      0x1bf4U /* Target VSRAM_GPU step [6:0] */

/* MT6358 linear voltage encoding: 500000 uV + step * 6250 uV */
#define MT6358_VOLT_BASE_UV        500000U
#define MT6358_VOLT_STEP_UV        6250U
#define MT6358_VOLT_STEP_MAX       99U     /* 1118.75 mV safe ceiling */
#define MT6358_VSRAM_MIN_UV        850000U /* Step 56 */
#define MT6358_VSRAM_MIN_STEP      56U
#define MT6358_TRACK_MIN_DELTA_UV  100000U /* 16 steps: VSRAM - VPROC >= 100 mV */
#define MT6358_TRACK_MAX_DELTA_UV  200000U /* 32 steps: VSRAM - VPROC <= 200 mV (strict 6.18 bound) */
#define MT6358_TRACK_MIN_STEPS     16U
#define MT6358_TRACK_MAX_STEPS     32U

typedef enum dw_pmic_rail {
    DW_RAIL_VPROC11 = 0, /* A75-L + VSRAM_PROC11 */
    DW_RAIL_VPROC12 = 1, /* A55-LL + CCI + VSRAM_PROC12 */
    DW_RAIL_VGPU    = 2  /* Mali-G52 + VSRAM_GPU */
} dw_pmic_rail_t;

static inline uint32_t dw_mt6358_step_to_uv(uint8_t step)
{
    return MT6358_VOLT_BASE_UV + ((uint32_t)step * MT6358_VOLT_STEP_UV);
}

static inline uint8_t dw_mt6358_uv_to_step(uint32_t uv)
{
    if (uv <= MT6358_VOLT_BASE_UV) {
        return 0U;
    }
    uint32_t step = (uv - MT6358_VOLT_BASE_UV + MT6358_VOLT_STEP_UV - 1U) / MT6358_VOLT_STEP_UV;
    if (step > MT6358_VOLT_STEP_MAX) {
        step = MT6358_VOLT_STEP_MAX;
    }
    return (uint8_t)step;
}

/* Raw PWRAP PMIC accessors (caller must hold platform lock or use arbiter API) */
bool dw_pmic_read_unlocked(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint32_t *out_val);
bool dw_pmic_write_unlocked(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint32_t val);

/* Serialized PWRAP accessors for external callers sharing PWRAP (e.g. legacy display) */
bool dw_pmic_read(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint32_t *out_val);
bool dw_pmic_write(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint32_t val);

/*
 * Safe multi-step voltage transition respecting MT6358 VSRAM/VPROC tracking:
 *   - Scaling UP:   VSRAM steps up first, then VPROC/VGPU.
 *   - Scaling DOWN: VPROC/VGPU steps down first, then VSRAM.
 *   - Every step preserves: 100 mV <= (VSRAM - VPROC) <= 200 mV and VSRAM >= 850 mV.
 */
bool dw_pmic_read_rail_steps(const dw_dvfs_platform_ops_t *ops,
                             dw_pmic_rail_t rail,
                             uint8_t *out_vproc_step,
                             uint8_t *out_vsram_step);

bool dw_pmic_set_rail_tracked(const dw_dvfs_platform_ops_t *ops,
                              dw_pmic_rail_t rail,
                              uint8_t target_vproc_step,
                              uint8_t target_vsram_step);

/* Internal APMIXSYS PLL & continuous OPP envelope helpers */
uint32_t dw_pll_read_khz(const dw_dvfs_platform_ops_t *ops, dw_power_domain_t domain);
bool     dw_pll_set_freq_khz(const dw_dvfs_platform_ops_t *ops,
                             dw_power_domain_t domain,
                             uint32_t freq_khz,
                             uint8_t posdiv_sel,
                             bool scaling_up);
bool     dw_pll_set_opp(const dw_dvfs_platform_ops_t *ops,
                        dw_power_domain_t domain,
                        const dw_opp_entry_t *opp,
                        bool scaling_up);
bool     dw_opp_envelope_for_freq(dw_power_domain_t domain,
                                  uint32_t freq_khz,
                                  dw_opp_entry_t *out_opp);

#ifdef __cplusplus
}
#endif

#endif /* DW_POWER_PMIC_MT6358_H */
