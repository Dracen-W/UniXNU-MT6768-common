/* SPDX-License-Identifier: MIT */
/*
 * dw_governor_core.c - Clean-room "Balanced & Smooth" DVFS governor for MT6768.
 *
 * Combines:
 *   - 6-tier QoS awareness (maps directly from Apple XNU Clutch/Edge buckets)
 *   - Short-window utilization + 1.25x headroom (avoids PELT ramp censoring)
 *   - Asymmetric rate limits (fast ramp-up 12 ms, smooth ramp-down 80 ms)
 *   - Efficient-OPP dwell plateau (lingers at power-efficient knee before turbo)
 *   - Passive CCI coupling inside the shared VPROC12 voltage envelope
 *   - Panfrost-style GPU ondemand (45% up / 5% diff) + 50 ms idle power-gate hint
 */
#include "dw_power/dw_pmic_mt6358.h"
#include <string.h>

typedef struct domain_state {
    size_t   opp_idx;
    uint32_t cur_freq_khz;
    uint8_t  cur_volt_step;
    uint8_t  cur_vsram_step;
    uint32_t thermal_cap_khz;
    uint64_t last_change_ns;
    uint32_t knee_dwell_count;
    uint64_t transitions;
} domain_state_t;

typedef struct governor_ctx {
    bool initialized;
    bool enabled;
    bool boot_hold;
    dw_dvfs_platform_ops_t ops;
    dw_dvfs_tuning_t tuning;
    domain_state_t dom[DW_DOMAIN_COUNT];
    uint64_t boost_until_ns;
    dw_qos_tier_t boost_tier;
    uint64_t boost_events;
    uint64_t pmic_errors;
} governor_ctx_t;

static governor_ctx_t g_gov;

static const uint64_t kNsPerMs = 1000000ULL;

static size_t find_opp_for_freq(dw_power_domain_t domain, uint32_t target_khz, uint32_t cap_khz)
{
    size_t count = 0;
    const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table(domain, &count);
    if (!tbl || count == 0U) {
        return 0U;
    }
    if (cap_khz > 0U && target_khz > cap_khz) {
        target_khz = cap_khz;
    }
    /* Return lowest OPP with freq_khz >= target_khz, capped at cap_khz */
    size_t chosen = count - 1U;
    for (size_t i = 0; i < count; ++i) {
        if (cap_khz > 0U && tbl[i].freq_khz > cap_khz) {
            return (i > 0U) ? (i - 1U) : 0U;
        }
        if (tbl[i].freq_khz >= target_khz) {
            chosen = i;
            break;
        }
    }
    return chosen;
}

static size_t find_nearest_opp(dw_power_domain_t domain, uint32_t cur_khz)
{
    size_t count = 0;
    const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table(domain, &count);
    if (!tbl || count == 0U) {
        return 0U;
    }
    size_t best = 0U;
    uint32_t best_diff = 0xFFFFFFFFU;
    for (size_t i = 0; i < count; ++i) {
        uint32_t d = (tbl[i].freq_khz > cur_khz) ? (tbl[i].freq_khz - cur_khz)
                                                 : (cur_khz - tbl[i].freq_khz);
        if (d < best_diff) {
            best_diff = d;
            best = i;
        }
    }
    return best;
}

void dw_dvfs_default_tuning(dw_dvfs_tuning_t *t)
{
    if (!t) {
        return;
    }
    memset(t, 0, sizeof(*t));
    t->cpu_up_rate_limit_ms    = 12U;
    t->cpu_down_rate_limit_ms  = 80U;
    t->cpu_headroom_pct        = 125U;
    t->cpu_knee_dwell_windows  = 1U;
    t->cpu_little_knee_khz     = 1375000U;
    t->cpu_big_knee_khz        = 1621000U;
    t->cpu_little_ui_floor_khz = 1275000U;
    t->cpu_big_ui_floor_khz    = 1443000U;
    t->cpu_little_ut_cap_khz   = 1175000U;
    t->cpu_big_ut_cap_khz      = 1354000U;
    t->cpu_little_bg_cap_khz   = 950000U;
    t->cpu_big_bg_cap_khz      = 1087000U;
    t->input_boost_ms          = 80U;

    t->gpu_up_threshold_pct    = 45U;
    t->gpu_down_diff_pct       = 5U;
    t->gpu_idle_gate_ms        = 50U;
    t->gpu_ui_floor_khz        = 586000U;
    t->gpu_bg_cap_khz          = 535000U;
    t->enable_cpu_dvfs         = true;
    t->enable_gpu_dvfs         = true;
    t->start_in_boot_hold      = true;
    /* Temporary 850 MHz ceiling before Phase 2 thermal/power tuning; planned raise to 950 MHz. */
    t->gpu_max_freq_khz        = 850000U;
    t->gpu_step_khz            = 5000U;
    t->gpu_target_util_pct     = 70U;
    t->gpu_down_rate_limit_ms  = 60U;
}

static void merge_tuning(dw_dvfs_tuning_t *dst, const dw_dvfs_tuning_t *src)
{
    dw_dvfs_default_tuning(dst);
    if (!src) {
        return;
    }
#define COPY_NZ(field) do { if (src->field != 0U) dst->field = src->field; } while (0)
    COPY_NZ(cpu_up_rate_limit_ms);
    COPY_NZ(cpu_down_rate_limit_ms);
    COPY_NZ(cpu_headroom_pct);
    COPY_NZ(cpu_knee_dwell_windows);
    COPY_NZ(cpu_little_knee_khz);
    COPY_NZ(cpu_big_knee_khz);
    COPY_NZ(cpu_little_ui_floor_khz);
    COPY_NZ(cpu_big_ui_floor_khz);
    COPY_NZ(cpu_little_ut_cap_khz);
    COPY_NZ(cpu_big_ut_cap_khz);
    COPY_NZ(cpu_little_bg_cap_khz);
    COPY_NZ(cpu_big_bg_cap_khz);
    COPY_NZ(input_boost_ms);
    COPY_NZ(gpu_up_threshold_pct);
    COPY_NZ(gpu_down_diff_pct);
    COPY_NZ(gpu_idle_gate_ms);
    COPY_NZ(gpu_ui_floor_khz);
    COPY_NZ(gpu_bg_cap_khz);
    COPY_NZ(gpu_max_freq_khz);
    COPY_NZ(gpu_step_khz);
    COPY_NZ(gpu_target_util_pct);
    COPY_NZ(gpu_down_rate_limit_ms);
#undef COPY_NZ
    dst->enable_cpu_dvfs    = src->enable_cpu_dvfs;
    dst->enable_gpu_dvfs    = src->enable_gpu_dvfs;
    dst->start_in_boot_hold = src->start_in_boot_hold;
}

int dw_dvfs_init(uint32_t abi_version,
                 const dw_dvfs_platform_ops_t *ops,
                 const dw_dvfs_tuning_t *tuning)
{
    if (abi_version != DW_DVFS_ABI_VERSION || !ops ||
        !ops->now_ns || !ops->udelay || !ops->lock || !ops->unlock ||
        !ops->mmio_read32 || !ops->mmio_write32) {
        return -1;
    }

    memset(&g_gov, 0, sizeof(g_gov));
    g_gov.ops = *ops;
    merge_tuning(&g_gov.tuning, tuning);
    g_gov.enabled = true;
    g_gov.boot_hold = g_gov.tuning.start_in_boot_hold;

    ops->lock(ops->ctx);
    for (int d = 0; d < DW_DOMAIN_COUNT; ++d) {
        size_t count = 0;
        const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table((dw_power_domain_t)d, &count);
        uint32_t cur_khz = dw_pll_read_khz(ops, (dw_power_domain_t)d);
        size_t idx = (cur_khz > 0U) ? find_nearest_opp((dw_power_domain_t)d, cur_khz)
                                    : ((count > 0U) ? (count - 1U) : 0U);
        g_gov.dom[d].opp_idx = idx;
        g_gov.dom[d].cur_freq_khz = (cur_khz > 0U) ? cur_khz
                                                   : ((tbl && count > 0U) ? tbl[idx].freq_khz : 0U);
        if (tbl && idx < count) {
            dw_opp_entry_t env;
            if (dw_opp_envelope_for_freq((dw_power_domain_t)d, g_gov.dom[d].cur_freq_khz, &env)) {
                g_gov.dom[d].cur_volt_step  = env.volt_step;
                g_gov.dom[d].cur_vsram_step = env.vsram_step;
            } else {
                g_gov.dom[d].cur_volt_step  = tbl[idx].volt_step;
                g_gov.dom[d].cur_vsram_step = tbl[idx].vsram_step;
            }
        }
        g_gov.dom[d].thermal_cap_khz = (tbl && count > 0U) ? tbl[count - 1U].freq_khz : 0U;
    }
    g_gov.initialized = true;
    ops->unlock(ops->ctx);
    return 0;
}

void dw_dvfs_set_boot_hold(bool hold)
{
    if (!g_gov.initialized) {
        return;
    }
    g_gov.ops.lock(g_gov.ops.ctx);
    g_gov.boot_hold = hold;
    g_gov.ops.unlock(g_gov.ops.ctx);
}

void dw_dvfs_set_enabled(bool enabled)
{
    if (!g_gov.initialized) {
        return;
    }
    g_gov.ops.lock(g_gov.ops.ctx);
    g_gov.enabled = enabled;
    g_gov.ops.unlock(g_gov.ops.ctx);
}

static bool apply_gpu_continuous_unlocked(uint32_t target_khz, uint64_t now_ns);

void dw_dvfs_boost(dw_qos_tier_t tier, uint32_t duration_ms, uint64_t now_ns)
{
    if (!g_gov.initialized) {
        return;
    }
    if (duration_ms == 0U) {
        duration_ms = g_gov.tuning.input_boost_ms;
    }
    uint64_t until = now_ns + ((uint64_t)duration_ms * kNsPerMs);
    g_gov.ops.lock(g_gov.ops.ctx);
    if (until > g_gov.boost_until_ns) {
        g_gov.boost_until_ns = until;
    }
    if (tier > g_gov.boost_tier) {
        g_gov.boost_tier = tier;
    }
    g_gov.boost_events++;
    /* Immediate GPU touch-boost nudge so UI animations never wait for the next sample window */
    if (g_gov.enabled && !g_gov.boot_hold && g_gov.tuning.enable_gpu_dvfs &&
        tier >= DW_QOS_UI && g_gov.dom[DW_DOMAIN_GPU].cur_freq_khz < g_gov.tuning.gpu_ui_floor_khz) {
        (void)apply_gpu_continuous_unlocked(g_gov.tuning.gpu_ui_floor_khz, now_ns);
    }
    g_gov.ops.unlock(g_gov.ops.ctx);
}

void dw_dvfs_set_thermal_cap(dw_power_domain_t domain, uint32_t max_freq_khz)
{
    if (!g_gov.initialized || domain >= DW_DOMAIN_COUNT) {
        return;
    }
    g_gov.ops.lock(g_gov.ops.ctx);
    g_gov.dom[domain].thermal_cap_khz = max_freq_khz;
    g_gov.ops.unlock(g_gov.ops.ctx);
}

/*
 * Apply single-rail (VPROC11 or VGPU) OPP transition safely:
 *   UP:   voltage first, then PLL
 *   DOWN: PLL first, then voltage
 */
static bool apply_single_rail_opp_unlocked(dw_power_domain_t domain,
                                           dw_pmic_rail_t rail,
                                           size_t new_idx,
                                           uint64_t now_ns)
{
    size_t count = 0;
    const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table(domain, &count);
    if (!tbl || new_idx >= count) {
        return false;
    }
    size_t old_idx = g_gov.dom[domain].opp_idx;
    if (new_idx == old_idx) {
        return true;
    }
    const dw_opp_entry_t *opp = &tbl[new_idx];
    bool up = (new_idx > old_idx);

    if (up) {
        if (!dw_pmic_set_rail_tracked(&g_gov.ops, rail, opp->volt_step, opp->vsram_step)) {
            g_gov.pmic_errors++;
            return false;
        }
        if (!dw_pll_set_opp(&g_gov.ops, domain, opp, true)) {
            return false;
        }
    } else {
        if (!dw_pll_set_opp(&g_gov.ops, domain, opp, false)) {
            return false;
        }
        if (!dw_pmic_set_rail_tracked(&g_gov.ops, rail, opp->volt_step, opp->vsram_step)) {
            g_gov.pmic_errors++;
            /* PLL is already at the lower safe frequency; record new_idx anyway */
        }
    }
    g_gov.dom[domain].opp_idx = new_idx;
    g_gov.dom[domain].cur_freq_khz = opp->freq_khz;
    g_gov.dom[domain].cur_volt_step = opp->volt_step;
    g_gov.dom[domain].cur_vsram_step = opp->vsram_step;
    g_gov.dom[domain].last_change_ns = now_ns;
    g_gov.dom[domain].transitions++;
    return true;
}

/*
 * Stepless GPU frequency scaling with piecewise-safe MT6358 voltage envelope.
 * When the new frequency stays inside the current 6.25 mV VGPU/VSRAM voltage step,
 * PWRAP PMIC transactions are skipped completely (single ~20 us GPUPLL_CON1 write).
 */
static bool apply_gpu_continuous_unlocked(uint32_t target_khz, uint64_t now_ns)
{
    size_t count = 0U;
    const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table(DW_DOMAIN_GPU, &count);
    if (!tbl || count == 0U) {
        return false;
    }
    domain_state_t *ds = &g_gov.dom[DW_DOMAIN_GPU];
    /*
     * Keep live MFGPLL inside posdiv_sel=2 (/4, 400..950 MHz) even on idle:
     * dropping below 400 MHz switches posdiv_sel 2->3 (/8) on a live PLL without
     * muxing CLK_CFG_1 to 26 MHz, which glitches Mali-G52 into permanent MMU/JS timeout.
     */
    uint32_t min_khz = tbl[0].freq_khz;
    if (min_khz < 400000U) {
        min_khz = 400000U;
    }
    uint32_t max_khz = tbl[count - 1U].freq_khz;
    if (g_gov.tuning.gpu_max_freq_khz > 0U && g_gov.tuning.gpu_max_freq_khz < max_khz) {
        max_khz = g_gov.tuning.gpu_max_freq_khz;
    }
    if (ds->thermal_cap_khz > 0U && ds->thermal_cap_khz < max_khz) {
        max_khz = ds->thermal_cap_khz;
    }
    if (max_khz < min_khz) {
        max_khz = min_khz;
    }

    uint32_t step = g_gov.tuning.gpu_step_khz;
    if (target_khz <= min_khz) {
        target_khz = min_khz;
    } else if (target_khz >= max_khz) {
        target_khz = max_khz;
    } else if (step > 0U) {
        /* Round up to quantization step (default 5 MHz) */
        target_khz = ((target_khz + step - 1U) / step) * step;
        if (target_khz > max_khz) {
            target_khz = max_khz;
        }
    }

    if (target_khz == ds->cur_freq_khz) {
        return false;
    }

    dw_opp_entry_t env;
    if (!dw_opp_envelope_for_freq(DW_DOMAIN_GPU, target_khz, &env)) {
        return false;
    }
    bool up = (target_khz > ds->cur_freq_khz);
    bool same_volt = (env.volt_step == ds->cur_volt_step && env.vsram_step == ds->cur_vsram_step);

    if (same_volt) {
        /* Fast path: same 6.25 mV rail envelope -> skip PWRAP completely */
        if (!dw_pll_set_freq_khz(&g_gov.ops, DW_DOMAIN_GPU, env.freq_khz, env.posdiv_sel, up)) {
            return false;
        }
    } else if (up) {
        if (!dw_pmic_set_rail_tracked(&g_gov.ops, DW_RAIL_VGPU, env.volt_step, env.vsram_step)) {
            g_gov.pmic_errors++;
            return false;
        }
        if (!dw_pll_set_freq_khz(&g_gov.ops, DW_DOMAIN_GPU, env.freq_khz, env.posdiv_sel, true)) {
            return false;
        }
    } else {
        if (!dw_pll_set_freq_khz(&g_gov.ops, DW_DOMAIN_GPU, env.freq_khz, env.posdiv_sel, false)) {
            return false;
        }
        if (!dw_pmic_set_rail_tracked(&g_gov.ops, DW_RAIL_VGPU, env.volt_step, env.vsram_step)) {
            g_gov.pmic_errors++;
        }
    }

    ds->opp_idx        = find_opp_for_freq(DW_DOMAIN_GPU, env.freq_khz, max_khz);
    ds->cur_freq_khz   = env.freq_khz;
    ds->cur_volt_step  = env.volt_step;
    ds->cur_vsram_step = env.vsram_step;
    ds->last_change_ns = now_ns;
    ds->transitions++;
    return true;
}

/*
 * Apply A55-LL + CCI jointly on shared VPROC12 / VSRAM_PROC12 rail.
 * Raises shared VPROC12 before raising either PLL; lowers both PLLs before lowering VPROC12.
 */
static bool apply_shared_little_cci_unlocked(size_t new_lit_idx,
                                             size_t new_cci_idx,
                                             uint64_t now_ns)
{
    size_t lit_cnt = 0, cci_cnt = 0;
    const dw_opp_entry_t *lit_tbl = dw_dvfs_get_opp_table(DW_DOMAIN_CPU_LITTLE, &lit_cnt);
    const dw_opp_entry_t *cci_tbl = dw_dvfs_get_opp_table(DW_DOMAIN_CCI, &cci_cnt);
    if (!lit_tbl || !cci_tbl || new_lit_idx >= lit_cnt || new_cci_idx >= cci_cnt) {
        return false;
    }
    size_t old_lit = g_gov.dom[DW_DOMAIN_CPU_LITTLE].opp_idx;
    size_t old_cci = g_gov.dom[DW_DOMAIN_CCI].opp_idx;
    if (new_lit_idx == old_lit && new_cci_idx == old_cci) {
        return true;
    }

    const dw_opp_entry_t *lit_opp = &lit_tbl[new_lit_idx];
    const dw_opp_entry_t *cci_opp = &cci_tbl[new_cci_idx];
    uint8_t want_vp = (lit_opp->volt_step >= cci_opp->volt_step) ? lit_opp->volt_step : cci_opp->volt_step;
    uint8_t want_vs = (lit_opp->vsram_step >= cci_opp->vsram_step) ? lit_opp->vsram_step : cci_opp->vsram_step;

    uint8_t cur_vp = 0, cur_vs = 0;
    if (!dw_pmic_read_rail_steps(&g_gov.ops, DW_RAIL_VPROC12, &cur_vp, &cur_vs)) {
        g_gov.pmic_errors++;
        return false;
    }

    /* Step 1: If voltage must rise, raise shared VPROC12 first */
    if (want_vp > cur_vp || want_vs > cur_vs) {
        if (!dw_pmic_set_rail_tracked(&g_gov.ops, DW_RAIL_VPROC12, want_vp, want_vs)) {
            g_gov.pmic_errors++;
            return false;
        }
    }

    /* Step 2: Program A55-LL and CCI PLLs */
    if (new_lit_idx != old_lit) {
        if (!dw_pll_set_opp(&g_gov.ops, DW_DOMAIN_CPU_LITTLE, lit_opp, new_lit_idx > old_lit)) {
            return false;
        }
        g_gov.dom[DW_DOMAIN_CPU_LITTLE].opp_idx = new_lit_idx;
        g_gov.dom[DW_DOMAIN_CPU_LITTLE].cur_freq_khz = lit_opp->freq_khz;
        g_gov.dom[DW_DOMAIN_CPU_LITTLE].cur_volt_step = want_vp;
        g_gov.dom[DW_DOMAIN_CPU_LITTLE].cur_vsram_step = want_vs;
        g_gov.dom[DW_DOMAIN_CPU_LITTLE].last_change_ns = now_ns;
        g_gov.dom[DW_DOMAIN_CPU_LITTLE].transitions++;
    }
    if (new_cci_idx != old_cci) {
        if (!dw_pll_set_opp(&g_gov.ops, DW_DOMAIN_CCI, cci_opp, new_cci_idx > old_cci)) {
            return false;
        }
        g_gov.dom[DW_DOMAIN_CCI].opp_idx = new_cci_idx;
        g_gov.dom[DW_DOMAIN_CCI].cur_freq_khz = cci_opp->freq_khz;
        g_gov.dom[DW_DOMAIN_CCI].cur_volt_step = want_vp;
        g_gov.dom[DW_DOMAIN_CCI].cur_vsram_step = want_vs;
        g_gov.dom[DW_DOMAIN_CCI].last_change_ns = now_ns;
        g_gov.dom[DW_DOMAIN_CCI].transitions++;
    }

    /* Step 3: If voltage can drop, lower shared VPROC12 after both PLLs are at lower freq */
    if (want_vp < cur_vp || want_vs < cur_vs) {
        if (!dw_pmic_set_rail_tracked(&g_gov.ops, DW_RAIL_VPROC12, want_vp, want_vs)) {
            g_gov.pmic_errors++;
        }
    }
    return true;
}

static size_t compute_cpu_target_opp(dw_power_domain_t domain,
                                     const dw_cpu_window_sample_t *s,
                                     bool boost_active)
{
    size_t count = 0;
    const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table(domain, &count);
    if (!tbl || count == 0U || !s) {
        return 0U;
    }

    domain_state_t *ds = &g_gov.dom[domain];
    uint32_t cur_khz = tbl[ds->opp_idx].freq_khz;
    uint32_t max_khz = tbl[count - 1U].freq_khz;
    uint32_t min_khz = tbl[0].freq_khz;
    bool is_big = (domain == DW_DOMAIN_CPU_BIG);

    uint64_t total_busy = 0;
    dw_qos_tier_t highest_active = DW_QOS_IDLE;
    for (int q = 0; q < DW_QOS_TIER_COUNT; ++q) {
        total_busy += s->busy_ns[q];
        if (s->busy_ns[q] > 0ULL) {
            highest_active = (dw_qos_tier_t)q;
        }
    }
    if (s->peak_qos > highest_active) {
        highest_active = s->peak_qos;
    }

    uint64_t denom = (s->window_ns > 0ULL) ? s->window_ns : (total_busy + s->idle_ns);
    if (denom == 0ULL) {
        return ds->opp_idx;
    }

    /* Frequency-scaled utilization (0..1024): busy_ratio * (cur_khz / max_khz) */
    uint64_t busy_clamped = (total_busy > denom) ? denom : total_busy;
    uint64_t raw_ratio_1024 = (busy_clamped * 1024ULL) / denom;
    uint64_t freq_inv_util = (raw_ratio_1024 * cur_khz) / max_khz;

    /* Apply schedutil-style headroom (default 1.25x) */
    uint64_t target_khz_64 = (freq_inv_util * g_gov.tuning.cpu_headroom_pct * max_khz) / (100ULL * 1024ULL);

    /* Fast-path anti-censoring (WALT/reflex): if core was >=90% busy at low freq, jump >= 1.5x cur_khz */
    if (raw_ratio_1024 >= 920ULL && cur_khz < max_khz) {
        uint64_t fast_khz = ((uint64_t)cur_khz * 150ULL) / 100ULL;
        if (fast_khz > target_khz_64) {
            target_khz_64 = fast_khz;
        }
    }

    uint32_t target_khz = (target_khz_64 < min_khz) ? min_khz
                        : (target_khz_64 > max_khz) ? max_khz
                        : (uint32_t)target_khz_64;

    bool ui_or_rt = boost_active || (highest_active >= DW_QOS_UI);
    uint32_t ui_floor = is_big ? g_gov.tuning.cpu_big_ui_floor_khz : g_gov.tuning.cpu_little_ui_floor_khz;
    uint32_t knee_khz = is_big ? g_gov.tuning.cpu_big_knee_khz : g_gov.tuning.cpu_little_knee_khz;
    uint32_t ut_cap   = is_big ? g_gov.tuning.cpu_big_ut_cap_khz : g_gov.tuning.cpu_little_ut_cap_khz;
    uint32_t bg_cap   = is_big ? g_gov.tuning.cpu_big_bg_cap_khz : g_gov.tuning.cpu_little_bg_cap_khz;

    /* 6-tier QoS policy */
    if (ui_or_rt) {
        if (target_khz < ui_floor) {
            target_khz = ui_floor;
        }
        ds->knee_dwell_count = g_gov.tuning.cpu_knee_dwell_windows;
    } else if (highest_active == DW_QOS_BG) {
        if (target_khz > bg_cap) {
            target_khz = bg_cap;
        }
        ds->knee_dwell_count = 0U;
    } else if (highest_active == DW_QOS_UT) {
        if (target_khz > ut_cap) {
            target_khz = ut_cap;
        }
        ds->knee_dwell_count = 0U;
    } else if (highest_active == DW_QOS_DF) {
        /* schedhorizon-style efficiency-knee dwell before entering high-voltage turbo OPPs */
        if (target_khz > knee_khz) {
            if (ds->knee_dwell_count < g_gov.tuning.cpu_knee_dwell_windows) {
                ds->knee_dwell_count++;
                target_khz = knee_khz;
            }
        } else {
            ds->knee_dwell_count = 0U;
        }
    }

    size_t target_idx = find_opp_for_freq(domain, target_khz, ds->thermal_cap_khz);

    /* Asymmetric rate limiting: fast ramp-up, smooth ramp-down (UI boost bypasses up limit) */
    uint64_t elapsed_ns = (s->now_ns >= ds->last_change_ns) ? (s->now_ns - ds->last_change_ns) : 0ULL;
    if (target_idx > ds->opp_idx) {
        if (!ui_or_rt && elapsed_ns < (uint64_t)g_gov.tuning.cpu_up_rate_limit_ms * kNsPerMs) {
            return ds->opp_idx;
        }
    } else if (target_idx < ds->opp_idx) {
        if (elapsed_ns < (uint64_t)g_gov.tuning.cpu_down_rate_limit_ms * kNsPerMs) {
            return ds->opp_idx;
        }
    }
    return target_idx;
}

int dw_dvfs_report_cpu_window(const dw_cpu_window_sample_t *little_sample,
                              const dw_cpu_window_sample_t *big_sample)
{
    if (!g_gov.initialized || (!little_sample && !big_sample)) {
        return -1;
    }
    g_gov.ops.lock(g_gov.ops.ctx);
    if (!g_gov.enabled || !g_gov.tuning.enable_cpu_dvfs || g_gov.boot_hold) {
        g_gov.ops.unlock(g_gov.ops.ctx);
        return 0;
    }

    uint64_t now_ns = little_sample ? little_sample->now_ns : big_sample->now_ns;
    bool boost_active = (now_ns < g_gov.boost_until_ns);
    if (!boost_active) {
        g_gov.boost_tier = DW_QOS_IDLE;
    }

    size_t new_lit = little_sample
        ? compute_cpu_target_opp(DW_DOMAIN_CPU_LITTLE, little_sample, boost_active)
        : g_gov.dom[DW_DOMAIN_CPU_LITTLE].opp_idx;
    size_t new_big = big_sample
        ? compute_cpu_target_opp(DW_DOMAIN_CPU_BIG, big_sample, boost_active)
        : g_gov.dom[DW_DOMAIN_CPU_BIG].opp_idx;

    /*
     * Passive CCI coupling (mtk-cci-devfreq model):
     * CCI tracks max(A55-LL OPP index, A75-L index / 2 + 4 when big is active)
     * capped by CCI's thermal ceiling, sharing VPROC12 cleanly with A55-LL.
     */
    size_t cci_cnt = 0;
    const dw_opp_entry_t *cci_tbl = dw_dvfs_get_opp_table(DW_DOMAIN_CCI, &cci_cnt);
    size_t new_cci = new_lit;
    if (new_big > 4U) {
        size_t big_cci_floor = (new_big * 3U) / 4U;
        if (big_cci_floor > new_cci) {
            new_cci = big_cci_floor;
        }
    }
    if (cci_tbl && cci_cnt > 0U) {
        if (new_cci >= cci_cnt) {
            new_cci = cci_cnt - 1U;
        }
        new_cci = find_opp_for_freq(DW_DOMAIN_CCI, cci_tbl[new_cci].freq_khz,
                                    g_gov.dom[DW_DOMAIN_CCI].thermal_cap_khz);
    }

    bool ok_lit = apply_shared_little_cci_unlocked(new_lit, new_cci, now_ns);
    bool ok_big = apply_single_rail_opp_unlocked(DW_DOMAIN_CPU_BIG, DW_RAIL_VPROC11, new_big, now_ns);
    g_gov.ops.unlock(g_gov.ops.ctx);
    return (ok_lit && ok_big) ? 0 : -1;
}

int dw_dvfs_report_gpu_window(const dw_gpu_window_sample_t *s,
                              dw_gpu_decision_t *out_decision)
{
    if (!g_gov.initialized || !s) {
        return -1;
    }
    g_gov.ops.lock(g_gov.ops.ctx);
    size_t count = 0;
    const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table(DW_DOMAIN_GPU, &count);
    domain_state_t *ds = &g_gov.dom[DW_DOMAIN_GPU];
    if (!tbl || count == 0U) {
        g_gov.ops.unlock(g_gov.ops.ctx);
        return -1;
    }

    bool want_gate = (s->busy_ns == 0ULL) &&
                     (s->idle_streak_ns >= (uint64_t)g_gov.tuning.gpu_idle_gate_ms * kNsPerMs);
    if (!g_gov.enabled || g_gov.boot_hold) {
        if (out_decision) {
            out_decision->target_freq_khz = tbl[ds->opp_idx].freq_khz;
            out_decision->want_power_gate = false;
            out_decision->freq_changed = false;
        }
        g_gov.ops.unlock(g_gov.ops.ctx);
        return 0;
    }

    uint32_t cur_khz = (ds->cur_freq_khz > 0U) ? ds->cur_freq_khz : tbl[ds->opp_idx].freq_khz;
    uint32_t max_khz = tbl[count - 1U].freq_khz;
    if (g_gov.tuning.gpu_max_freq_khz > 0U && g_gov.tuning.gpu_max_freq_khz < max_khz) {
        max_khz = g_gov.tuning.gpu_max_freq_khz;
    }
    if (ds->thermal_cap_khz > 0U && ds->thermal_cap_khz < max_khz) {
        max_khz = ds->thermal_cap_khz;
    }
    uint32_t min_khz = tbl[0].freq_khz;
    if (min_khz < 400000U) {
        min_khz = 400000U;
    }
    uint32_t target_khz = cur_khz;

    if (want_gate) {
        target_khz = min_khz;
    } else if (s->total_ns > 0ULL) {
        uint64_t busy = (s->busy_ns > s->total_ns) ? s->total_ns : s->busy_ns;
        uint32_t util_pct = (uint32_t)((busy * 100ULL) / s->total_ns);
        uint32_t target_util = (g_gov.tuning.gpu_target_util_pct >= 20U && g_gov.tuning.gpu_target_util_pct <= 95U)
                                 ? g_gov.tuning.gpu_target_util_pct : 70U;

        /* Continuous frequency-invariant target: f_target = f_cur * (util / target_util) */
        if (util_pct >= 85U) {
            /* Saturated frame: jump immediately to effective ceiling (temporary 850 MHz; planned 950 MHz) */
            target_khz = max_khz;
        } else {
            uint32_t raw_khz = (uint32_t)(((uint64_t)cur_khz * (uint64_t)util_pct) / (uint64_t)target_util);
            if (raw_khz >= cur_khz) {
                /* Fast ramp-up without EMA drag */
                target_khz = raw_khz;
            } else {
                /* Smooth EMA ramp-down with asymmetric rate-limit to prevent animation sawtooth */
                uint64_t elapsed_ns = (s->now_ns >= ds->last_change_ns) ? (s->now_ns - ds->last_change_ns) : 0ULL;
                if (elapsed_ns >= (uint64_t)g_gov.tuning.gpu_down_rate_limit_ms * kNsPerMs) {
                    target_khz = (cur_khz * 3U + raw_khz) / 4U;
                    if (target_khz < min_khz) {
                        target_khz = min_khz;
                    }
                } else {
                    target_khz = cur_khz;
                }
            }
        }

        /* 6-tier QoS override for GPU submitter */
        bool boost_active = (s->now_ns < g_gov.boost_until_ns);
        if (boost_active || s->peak_qos >= DW_QOS_UI) {
            if (target_khz < g_gov.tuning.gpu_ui_floor_khz) {
                target_khz = g_gov.tuning.gpu_ui_floor_khz;
            }
        } else if (s->peak_qos <= DW_QOS_UT && s->peak_qos != DW_QOS_IDLE) {
            if (target_khz > g_gov.tuning.gpu_bg_cap_khz) {
                target_khz = g_gov.tuning.gpu_bg_cap_khz;
            }
        }
    }

    bool changed = false;
    if (g_gov.tuning.enable_gpu_dvfs) {
        changed = apply_gpu_continuous_unlocked(target_khz, s->now_ns);
    }

    if (out_decision) {
        out_decision->target_freq_khz = ds->cur_freq_khz;
        out_decision->want_power_gate = want_gate;
        out_decision->freq_changed = changed;
    }
    g_gov.ops.unlock(g_gov.ops.ctx);
    return 0;
}

void dw_dvfs_get_stats(dw_dvfs_stats_t *out_stats)
{
    if (!out_stats) {
        return;
    }
    memset(out_stats, 0, sizeof(*out_stats));
    if (!g_gov.initialized) {
        return;
    }
    g_gov.ops.lock(g_gov.ops.ctx);
    for (int d = 0; d < DW_DOMAIN_COUNT; ++d) {
        size_t cnt = 0;
        const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table((dw_power_domain_t)d, &cnt);
        size_t idx = g_gov.dom[d].opp_idx;
        if (tbl && idx < cnt) {
            out_stats->cur_freq_khz[d] = (g_gov.dom[d].cur_freq_khz > 0U)
                                           ? g_gov.dom[d].cur_freq_khz : tbl[idx].freq_khz;
            out_stats->cur_volt_uv[d]  = dw_mt6358_step_to_uv(g_gov.dom[d].cur_volt_step);
            out_stats->cur_vsram_uv[d] = dw_mt6358_step_to_uv(g_gov.dom[d].cur_vsram_step);
        }
        out_stats->thermal_cap_khz[d] = g_gov.dom[d].thermal_cap_khz;
        out_stats->transitions[d]     = g_gov.dom[d].transitions;
    }
    out_stats->boost_events = g_gov.boost_events;
    out_stats->pmic_errors  = g_gov.pmic_errors;
    out_stats->active       = g_gov.enabled && !g_gov.boot_hold;
    out_stats->boot_hold    = g_gov.boot_hold;
    g_gov.ops.unlock(g_gov.ops.ctx);
}
