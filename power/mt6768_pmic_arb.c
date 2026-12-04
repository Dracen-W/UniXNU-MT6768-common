/* SPDX-License-Identifier: MIT */
/*
 * mt6768_pmic_arb.c - Serialized PWRAP WACS2 access and MT6358 VSRAM/VPROC tracking.
 *
 * Enforces hardware voltage-tracking invariants on every step:
 *   1. VSRAM >= 850 mV (step 56)
 *   2. 100 mV (16 steps) <= (VSRAM - VPROC) <= 200 mV (32 steps)
 *   3. Scaling UP raises VSRAM before VPROC; scaling DOWN lowers VPROC before VSRAM.
 */
#include "dw_power/dw_pmic_mt6358.h"

typedef struct rail_reg_desc {
    uint32_t vproc_dbg;
    uint32_t vproc_elr;
    uint32_t vsram_dbg;
    uint32_t vsram_con;
    uint32_t vsram_track; /* 0 if rail has no hardware tracking register */
} rail_reg_desc_t;

static const rail_reg_desc_t kRailRegs[3] = {
    /* DW_RAIL_VPROC11 (A75-L) */
    {
        MT6358_VPROC11_DBG0, MT6358_VPROC11_ELR0,
        MT6358_VSRAM_PROC11_DBG0, MT6358_VSRAM_PROC11_CON0,
        MT6358_VSRAM_PROC11_TRACK
    },
    /* DW_RAIL_VPROC12 (A55-LL + CCI) */
    {
        MT6358_VPROC12_DBG0, MT6358_VPROC12_ELR0,
        MT6358_VSRAM_PROC12_DBG0, MT6358_VSRAM_PROC12_CON1,
        MT6358_VSRAM_PROC12_TRACK
    },
    /* DW_RAIL_VGPU (Mali-G52) */
    {
        MT6358_VGPU_DBG0, MT6358_VGPU_ELR0,
        MT6358_VSRAM_GPU_DBG0, MT6358_VSRAM_GPU_CON3,
        0U
    },
};

static bool pwrap_wait_fsm(const dw_dvfs_platform_ops_t *ops, uint32_t want_state)
{
    for (uint32_t spin = 0; spin < 100000U; ++spin) {
        uint32_t rdata = ops->mmio_read32(ops->ctx, ops->pwrap_base, MT6768_PWRAP_WACS2_RDATA);
        if (((rdata >> 16) & 7U) == want_state) {
            return true;
        }
    }
    return false;
}

bool dw_pmic_read_unlocked(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint32_t *out_val)
{
    if (!ops || !ops->pwrap_base || !out_val) {
        return false;
    }
    if (!pwrap_wait_fsm(ops, MT6768_PWRAP_FSM_IDLE)) {
        return false;
    }
    ops->mmio_write32(ops->ctx, ops->pwrap_base, MT6768_PWRAP_WACS2_CMD,
                      ((reg >> 1U) & 0x7FFFU) << 16);
    if (!pwrap_wait_fsm(ops, MT6768_PWRAP_FSM_WFVLDCLR)) {
        return false;
    }
    *out_val = ops->mmio_read32(ops->ctx, ops->pwrap_base, MT6768_PWRAP_WACS2_RDATA) & 0xFFFFU;
    ops->mmio_write32(ops->ctx, ops->pwrap_base, MT6768_PWRAP_WACS2_VLDCLR, 1U);
    return true;
}

bool dw_pmic_write_unlocked(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint32_t val)
{
    if (!ops || !ops->pwrap_base) {
        return false;
    }
    if (!pwrap_wait_fsm(ops, MT6768_PWRAP_FSM_IDLE)) {
        return false;
    }
    ops->mmio_write32(ops->ctx, ops->pwrap_base, MT6768_PWRAP_WACS2_CMD,
                      (1U << 31) | (((reg >> 1U) & 0x7FFFU) << 16) | (val & 0xFFFFU));
    return pwrap_wait_fsm(ops, MT6768_PWRAP_FSM_IDLE);
}

bool dw_pmic_read(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint32_t *out_val)
{
    if (!ops || !ops->lock || !ops->unlock) {
        return false;
    }
    ops->lock(ops->ctx);
    bool ok = dw_pmic_read_unlocked(ops, reg, out_val);
    ops->unlock(ops->ctx);
    return ok;
}

bool dw_pmic_write(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint32_t val)
{
    if (!ops || !ops->lock || !ops->unlock) {
        return false;
    }
    ops->lock(ops->ctx);
    bool ok = dw_pmic_write_unlocked(ops, reg, val);
    ops->unlock(ops->ctx);
    return ok;
}

static bool write_step_reg(const dw_dvfs_platform_ops_t *ops, uint32_t reg, uint8_t step)
{
    uint32_t old_val = 0;
    if (!dw_pmic_read_unlocked(ops, reg, &old_val)) {
        return false;
    }
    return dw_pmic_write_unlocked(ops, reg, (old_val & ~0x7FU) | (step & 0x7FU));
}

bool dw_pmic_read_rail_steps(const dw_dvfs_platform_ops_t *ops,
                             dw_pmic_rail_t rail,
                             uint8_t *out_vproc_step,
                             uint8_t *out_vsram_step)
{
    if (!ops || rail > DW_RAIL_VGPU || !out_vproc_step || !out_vsram_step) {
        return false;
    }
    const rail_reg_desc_t *r = &kRailRegs[rail];
    uint32_t vp = 0, vs = 0;
    if (!dw_pmic_read_unlocked(ops, r->vproc_dbg, &vp) ||
        !dw_pmic_read_unlocked(ops, r->vsram_dbg, &vs)) {
        return false;
    }
    *out_vproc_step = (uint8_t)(vp & 0x7FU);
    *out_vsram_step = (uint8_t)((vs >> 8) & 0x7FU);
    return true;
}

/*
 * Compute settle time in us for a step delta:
 * MT6358 slew rate is 10 mV/us up, 7.5 mV/us down (~0.85 us/step), plus 20 us margin.
 */
static uint32_t settle_us_for_delta(uint8_t from_step, uint8_t to_step)
{
    uint32_t diff = (to_step > from_step) ? (uint32_t)(to_step - from_step)
                                          : (uint32_t)(from_step - to_step);
    return (diff * 2U) + 25U;
}

bool dw_pmic_set_rail_tracked(const dw_dvfs_platform_ops_t *ops,
                              dw_pmic_rail_t rail,
                              uint8_t target_vproc_step,
                              uint8_t target_vsram_step)
{
    if (!ops || rail > DW_RAIL_VGPU) {
        return false;
    }
    if (target_vproc_step > MT6358_VOLT_STEP_MAX) {
        target_vproc_step = MT6358_VOLT_STEP_MAX;
    }
    /* Clamp target_vsram to respect floor (850 mV) and minimum 100 mV tracking delta */
    uint8_t min_sram = (uint8_t)(target_vproc_step + MT6358_TRACK_MIN_STEPS);
    if (min_sram < MT6358_VSRAM_MIN_STEP) {
        min_sram = MT6358_VSRAM_MIN_STEP;
    }
    if (min_sram > MT6358_VOLT_STEP_MAX) {
        min_sram = MT6358_VOLT_STEP_MAX;
    }
    if (target_vsram_step < min_sram) {
        target_vsram_step = min_sram;
    }
    if (target_vsram_step > MT6358_VOLT_STEP_MAX) {
        target_vsram_step = MT6358_VOLT_STEP_MAX;
    }

    const rail_reg_desc_t *r = &kRailRegs[rail];
    uint8_t cur_vp = 0, cur_vs = 0;
    if (!dw_pmic_read_rail_steps(ops, rail, &cur_vp, &cur_vs)) {
        return false;
    }

    bool hw_tracking = false;
    if (r->vsram_track != 0U) {
        uint32_t track = 0;
        if (dw_pmic_read_unlocked(ops, r->vsram_track, &track) && (track & 1U) != 0U) {
            hw_tracking = true;
        }
    }

    /* Fast path: already at target */
    if (cur_vp == target_vproc_step && (hw_tracking || cur_vs == target_vsram_step)) {
        return true;
    }

    /* Iterate in bounded safe steps so (VSRAM - VPROC) never leaves [16, 32] steps */
    for (unsigned iter = 0; iter < 8U; ++iter) {
        if (cur_vp == target_vproc_step && (hw_tracking || cur_vs == target_vsram_step)) {
            break;
        }

        if (target_vproc_step > cur_vp || (!hw_tracking && target_vsram_step > cur_vs)) {
            /* Scaling UP: raise VSRAM first (<= cur_vp + 32 steps), then raise VPROC */
            uint8_t next_vs = target_vsram_step;
            uint32_t max_allowed_vs = (uint32_t)cur_vp + MT6358_TRACK_MAX_STEPS;
            if (max_allowed_vs > MT6358_VOLT_STEP_MAX) {
                max_allowed_vs = MT6358_VOLT_STEP_MAX;
            }
            if (next_vs > (uint8_t)max_allowed_vs) {
                next_vs = (uint8_t)max_allowed_vs;
            }
            if (!hw_tracking && next_vs > cur_vs) {
                if (!write_step_reg(ops, r->vsram_con, next_vs)) {
                    return false;
                }
                ops->udelay(ops->ctx, settle_us_for_delta(cur_vs, next_vs));
                cur_vs = next_vs;
            }

            uint8_t next_vp = target_vproc_step;
            if (!hw_tracking && cur_vs >= MT6358_TRACK_MIN_STEPS) {
                uint8_t max_vp = (uint8_t)(cur_vs - MT6358_TRACK_MIN_STEPS);
                if (next_vp > max_vp && cur_vs < MT6358_VOLT_STEP_MAX) {
                    next_vp = max_vp;
                }
            }
            if (next_vp != cur_vp) {
                if (!write_step_reg(ops, r->vproc_elr, next_vp)) {
                    return false;
                }
                ops->udelay(ops->ctx, settle_us_for_delta(cur_vp, next_vp));
                cur_vp = next_vp;
            }
        } else {
            /* Scaling DOWN: lower VPROC first (>= cur_vs - 32 steps), then lower VSRAM */
            uint8_t next_vp = target_vproc_step;
            if (!hw_tracking && cur_vs > MT6358_TRACK_MAX_STEPS) {
                uint8_t min_vp = (uint8_t)(cur_vs - MT6358_TRACK_MAX_STEPS);
                if (next_vp < min_vp) {
                    next_vp = min_vp;
                }
            }
            if (next_vp < cur_vp) {
                if (!write_step_reg(ops, r->vproc_elr, next_vp)) {
                    return false;
                }
                ops->udelay(ops->ctx, settle_us_for_delta(cur_vp, next_vp));
                cur_vp = next_vp;
            }

            if (!hw_tracking) {
                uint8_t next_vs = target_vsram_step;
                uint8_t floor_vs = (uint8_t)(cur_vp + MT6358_TRACK_MIN_STEPS);
                if (floor_vs < MT6358_VSRAM_MIN_STEP) {
                    floor_vs = MT6358_VSRAM_MIN_STEP;
                }
                if (next_vs < floor_vs) {
                    next_vs = floor_vs;
                }
                if (next_vs < cur_vs) {
                    if (!write_step_reg(ops, r->vsram_con, next_vs)) {
                        return false;
                    }
                    ops->udelay(ops->ctx, settle_us_for_delta(cur_vs, next_vs));
                    cur_vs = next_vs;
                }
            }
        }
    }

    /* Final hardware readback verification before allowing PLL frequency raise */
    uint8_t rb_vp = 0, rb_vs = 0;
    if (!dw_pmic_read_rail_steps(ops, rail, &rb_vp, &rb_vs)) {
        return false;
    }
    if (rb_vp != target_vproc_step) {
        return false;
    }
    if (!hw_tracking && rb_vs < target_vsram_step) {
        return false;
    }
    return true;
}
