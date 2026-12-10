/* SPDX-License-Identifier: MIT */
/* Host-side unit tests for MT6768 DVFS engine, PMIC tracking, PLL ordering, and QoS policy. */
#include "dw_power/dw_pmic_mt6358.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct mock_hw {
    uint64_t now_ns;
    uint32_t pll_con1[4];
    uint32_t gpu_con0;
    uint32_t gpu_pwr;
    uint32_t pmic_regs[0x2000];
    uint32_t last_wacs_rdata;
    uint32_t wacs_fsm;
    int      lock_depth;
    int      invariant_violations;
    uint64_t pwrap_writes;
} mock_hw_t;

static void check_rail_invariant(mock_hw_t *hw, uint32_t vp_reg, uint32_t vs_reg, const char *name)
{
    uint32_t vp = hw->pmic_regs[vp_reg] & 0x7FU;
    uint32_t vs = (hw->pmic_regs[vs_reg] >> 8) & 0x7FU;
    bool at_ceil = (vs == MT6358_VOLT_STEP_MAX && vs >= vp);
    if (vs < MT6358_VSRAM_MIN_STEP || (!at_ceil && vs < vp + MT6358_TRACK_MIN_STEPS) || vs > vp + MT6358_TRACK_MAX_STEPS) {
        fprintf(stderr, "INVARIANT VIOLATION on %s: VPROC=%u (%u mV) VSRAM=%u (%u mV) diff=%d steps\n",
                name, vp, dw_mt6358_step_to_uv((uint8_t)vp)/1000U,
                vs, dw_mt6358_step_to_uv((uint8_t)vs)/1000U, (int)vs - (int)vp);
        hw->invariant_violations++;
    }
}

static uint64_t mock_now_ns(void *ctx) { return ((mock_hw_t *)ctx)->now_ns; }
static void mock_udelay(void *ctx, uint32_t us) { ((mock_hw_t *)ctx)->now_ns += (uint64_t)us * 1000ULL; }
static void mock_lock(void *ctx) { mock_hw_t *h = (mock_hw_t *)ctx; assert(h->lock_depth == 0); h->lock_depth++; }
static void mock_unlock(void *ctx) { mock_hw_t *h = (mock_hw_t *)ctx; assert(h->lock_depth == 1); h->lock_depth--; }

static uint32_t mock_mmio_read32(void *ctx, uintptr_t base, uint32_t off)
{
    mock_hw_t *h = (mock_hw_t *)ctx;
    if (base == 0x1000U) { /* APMIXED */
        if (off == MT6768_ARMPLL_LL_CON1) return h->pll_con1[DW_DOMAIN_CPU_LITTLE];
        if (off == MT6768_ARMPLL_L_CON1)  return h->pll_con1[DW_DOMAIN_CPU_BIG];
        if (off == MT6768_CCIPLL_CON1)    return h->pll_con1[DW_DOMAIN_CCI];
        if (off == MT6768_GPUPLL_CON1)    return h->pll_con1[DW_DOMAIN_GPU];
        if (off == MT6768_GPUPLL_CON0)    return h->gpu_con0;
        if (off == MT6768_GPUPLL_PWR_CON0)return h->gpu_pwr;
    } else if (base == 0x2000U) { /* PWRAP */
        if (off == MT6768_PWRAP_WACS2_RDATA) {
            return (h->wacs_fsm << 16) | (h->last_wacs_rdata & 0xFFFFU);
        }
    }
    return 0U;
}

static void mock_mmio_write32(void *ctx, uintptr_t base, uint32_t off, uint32_t val)
{
    mock_hw_t *h = (mock_hw_t *)ctx;
    if (base == 0x1000U) {
        if (off == MT6768_ARMPLL_LL_CON1) h->pll_con1[DW_DOMAIN_CPU_LITTLE] = val;
        if (off == MT6768_ARMPLL_L_CON1)  h->pll_con1[DW_DOMAIN_CPU_BIG]    = val;
        if (off == MT6768_CCIPLL_CON1)    h->pll_con1[DW_DOMAIN_CCI]        = val;
        if (off == MT6768_GPUPLL_CON1)    h->pll_con1[DW_DOMAIN_GPU]        = val;
        if (off == MT6768_GPUPLL_CON0)    h->gpu_con0 = val;
        if (off == MT6768_GPUPLL_PWR_CON0)h->gpu_pwr = val;
    } else if (base == 0x2000U) {
        if (off == MT6768_PWRAP_WACS2_CMD) {
            bool is_write = (val & (1U << 31)) != 0U;
            uint32_t reg = ((val >> 16) & 0x7FFFU) << 1;
            if (is_write) {
                uint32_t data = val & 0xFFFFU;
                h->pwrap_writes++;
                h->pmic_regs[reg] = data;
                /* Mirror ELR/CON writes into DBG registers */
                if (reg == MT6358_VPROC11_ELR0) {
                    h->pmic_regs[MT6358_VPROC11_DBG0] = data & 0x7FU;
                    check_rail_invariant(h, MT6358_VPROC11_DBG0, MT6358_VSRAM_PROC11_DBG0, "VPROC11");
                } else if (reg == MT6358_VSRAM_PROC11_CON0) {
                    h->pmic_regs[MT6358_VSRAM_PROC11_DBG0] = (data & 0x7FU) << 8;
                    check_rail_invariant(h, MT6358_VPROC11_DBG0, MT6358_VSRAM_PROC11_DBG0, "VSRAM11");
                } else if (reg == MT6358_VPROC12_ELR0) {
                    h->pmic_regs[MT6358_VPROC12_DBG0] = data & 0x7FU;
                    check_rail_invariant(h, MT6358_VPROC12_DBG0, MT6358_VSRAM_PROC12_DBG0, "VPROC12");
                } else if (reg == MT6358_VSRAM_PROC12_CON1) {
                    h->pmic_regs[MT6358_VSRAM_PROC12_DBG0] = (data & 0x7FU) << 8;
                    check_rail_invariant(h, MT6358_VPROC12_DBG0, MT6358_VSRAM_PROC12_DBG0, "VSRAM12");
                } else if (reg == MT6358_VGPU_ELR0) {
                    h->pmic_regs[MT6358_VGPU_DBG0] = data & 0x7FU;
                    check_rail_invariant(h, MT6358_VGPU_DBG0, MT6358_VSRAM_GPU_DBG0, "VGPU");
                } else if (reg == MT6358_VSRAM_GPU_CON3) {
                    h->pmic_regs[MT6358_VSRAM_GPU_DBG0] = (data & 0x7FU) << 8;
                    check_rail_invariant(h, MT6358_VGPU_DBG0, MT6358_VSRAM_GPU_DBG0, "VSRAM_GPU");
                }
                h->wacs_fsm = MT6768_PWRAP_FSM_IDLE;
            } else {
                h->last_wacs_rdata = h->pmic_regs[reg];
                h->wacs_fsm = MT6768_PWRAP_FSM_WFVLDCLR;
            }
        } else if (off == MT6768_PWRAP_WACS2_VLDCLR) {
            h->wacs_fsm = MT6768_PWRAP_FSM_IDLE;
        }
    }
}

static void init_mock_hw(mock_hw_t *h)
{
    memset(h, 0, sizeof(*h));
    h->now_ns = 1000000000ULL;
    /* Start at merlinx boot-boosted max clocks */
    h->pll_con1[DW_DOMAIN_CPU_BIG]    = 0x00133b13U; /* ~2000 MHz */
    h->pll_con1[DW_DOMAIN_CPU_LITTLE] = 0x0120b13bU; /* ~1700 MHz */
    h->pll_con1[DW_DOMAIN_CCI]        = 0x0116d3b1U; /* ~1187 MHz */
    h->pll_con1[DW_DOMAIN_GPU]        = 0x0220b13bU; /* ~850 MHz */
    h->gpu_con0 = 1U;
    h->gpu_pwr  = 1U;
    /* Set initial valid Vproc/VSRAM steps (100 mV delta) */
    h->pmic_regs[MT6358_VPROC11_DBG0]      = 83U; /* 1018.75 mV */
    h->pmic_regs[MT6358_VSRAM_PROC11_DBG0] = 99U << 8;
    h->pmic_regs[MT6358_VPROC12_DBG0]      = 74U;
    h->pmic_regs[MT6358_VSRAM_PROC12_DBG0] = 90U << 8;
    h->pmic_regs[MT6358_VGPU_DBG0]         = 56U;
    h->pmic_regs[MT6358_VSRAM_GPU_DBG0]    = 72U << 8;
}

int main(void)
{
    mock_hw_t hw;
    init_mock_hw(&hw);

    dw_dvfs_platform_ops_t ops = {
        .now_ns       = mock_now_ns,
        .udelay       = mock_udelay,
        .lock         = mock_lock,
        .unlock       = mock_unlock,
        .mmio_read32  = mock_mmio_read32,
        .mmio_write32 = mock_mmio_write32,
        .log_line     = NULL,
        .ctx          = &hw,
        .apmixed_base = 0x1000U,
        .pwrap_base   = 0x2000U,
    };

    /* 1. Verify OPP tables are monotonic and VCO in [1500, 3800] MHz */
    for (int d = 0; d < DW_DOMAIN_COUNT; ++d) {
        size_t n = 0;
        const dw_opp_entry_t *tbl = dw_dvfs_get_opp_table((dw_power_domain_t)d, &n);
        assert(tbl && n >= 16);
        for (size_t i = 0; i < n; ++i) {
            uint32_t vco = tbl[i].freq_khz << tbl[i].posdiv_sel;
            assert(vco >= 1500000U && vco <= 3800000U);
            assert(tbl[i].vsram_uv >= MT6358_VSRAM_MIN_UV);
            assert(tbl[i].vsram_uv >= tbl[i].volt_uv + MT6358_TRACK_MIN_DELTA_UV || (tbl[i].vsram_step == MT6358_VOLT_STEP_MAX && tbl[i].vsram_uv >= tbl[i].volt_uv));
            if (i > 0) assert(tbl[i].freq_khz > tbl[i - 1].freq_khz);
        }
    }

    assert(dw_dvfs_init(DW_DVFS_ABI_VERSION, &ops, NULL) == 0);
    dw_dvfs_stats_t st;
    dw_dvfs_get_stats(&st);
    assert(st.boot_hold && !st.active);

    /* Release boot_hold (simulates DISP FRAME 1) */
    dw_dvfs_set_boot_hold(false);
    dw_dvfs_get_stats(&st);
    assert(!st.boot_hold && st.active);

    /* 2. Test idle ramp-down after down_rate_limit (80 ms) -> drops to min OPP safely */
    hw.now_ns += 100000000ULL; /* +100 ms */
    dw_cpu_window_sample_t idle_s = { .now_ns = hw.now_ns, .window_ns = 12000000ULL, .idle_ns = 12000000ULL, .peak_qos = DW_QOS_IDLE };
    assert(dw_dvfs_report_cpu_window(&idle_s, &idle_s) == 0);
    dw_dvfs_get_stats(&st);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_LITTLE] == 500000U);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_BIG]    == 850000U);
    assert(st.cur_freq_khz[DW_DOMAIN_CCI]        == 500000U);
    assert(hw.invariant_violations == 0);

    /* 3. Test BG workload cap: even 100% busy BG stays <= BG cap (950 / 1087 MHz) */
    hw.now_ns += 20000000ULL;
    dw_cpu_window_sample_t bg_s = { .now_ns = hw.now_ns, .window_ns = 12000000ULL, .peak_qos = DW_QOS_BG };
    bg_s.busy_ns[DW_QOS_BG] = 12000000ULL;
    assert(dw_dvfs_report_cpu_window(&bg_s, &bg_s) == 0);
    dw_dvfs_get_stats(&st);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_LITTLE] <= 950000U);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_BIG]    <= 1087000U);
    assert(hw.invariant_violations == 0);

    /* 4. Test UI boost: instant jump to >= UI floor (1275 / 1443 MHz) */
    dw_dvfs_boost(DW_QOS_UI, 80U, hw.now_ns);
    dw_cpu_window_sample_t ui_s = { .now_ns = hw.now_ns, .window_ns = 12000000ULL, .peak_qos = DW_QOS_UI };
    ui_s.busy_ns[DW_QOS_UI] = 6000000ULL;
    assert(dw_dvfs_report_cpu_window(&ui_s, &ui_s) == 0);
    dw_dvfs_get_stats(&st);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_LITTLE] >= 1275000U);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_BIG]    >= 1443000U);
    assert(hw.invariant_violations == 0);

    /* 5. Test full-scale ramp up to 1700/2000 MHz and back down to 500/850 MHz */
    hw.now_ns += 20000000ULL;
    ui_s.now_ns = hw.now_ns;
    ui_s.busy_ns[DW_QOS_UI] = 12000000ULL;
    assert(dw_dvfs_report_cpu_window(&ui_s, &ui_s) == 0);
    hw.now_ns += 20000000ULL;
    ui_s.now_ns = hw.now_ns;
    assert(dw_dvfs_report_cpu_window(&ui_s, &ui_s) == 0);
    dw_dvfs_get_stats(&st);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_BIG] == 2000000U);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_LITTLE] == 1700000U);
    assert(hw.invariant_violations == 0);

    /* 6. Test thermal cap */
    dw_dvfs_set_thermal_cap(DW_DOMAIN_CPU_BIG, 1443000U);
    hw.now_ns += 100000000ULL;
    ui_s.now_ns = hw.now_ns;
    assert(dw_dvfs_report_cpu_window(&ui_s, &ui_s) == 0);
    dw_dvfs_get_stats(&st);
    assert(st.cur_freq_khz[DW_DOMAIN_CPU_BIG] <= 1443000U);
    assert(hw.invariant_violations == 0);

    /* 7. Test GPU 50 ms idle power-gate + UI wakeup */
    dw_gpu_window_sample_t gpu_idle = {
        .now_ns = hw.now_ns, .busy_ns = 0ULL, .total_ns = 50000000ULL,
        .idle_streak_ns = 60000000ULL, .peak_qos = DW_QOS_IDLE
    };
    dw_gpu_decision_t gdec;
    assert(dw_dvfs_report_gpu_window(&gpu_idle, &gdec) == 0);
    assert(gdec.want_power_gate == true);
    assert(gdec.target_freq_khz == 400000U);
    dw_opp_entry_t idle_env;
    assert(dw_opp_envelope_for_freq(DW_DOMAIN_GPU, gdec.target_freq_khz, &idle_env));
    assert(idle_env.posdiv_sel == 2U);

    dw_gpu_window_sample_t gpu_ui = {
        .now_ns = hw.now_ns + 50000000ULL, .busy_ns = 25000000ULL, .total_ns = 50000000ULL,
        .idle_streak_ns = 0ULL, .peak_qos = DW_QOS_UI
    };
    assert(dw_dvfs_report_gpu_window(&gpu_ui, &gdec) == 0);
    assert(gdec.want_power_gate == false);
    assert(gdec.target_freq_khz >= 586000U);
    /* 8. Test instant touch-boost GPU nudge from idle 400 MHz (posdiv_sel=2 floor) */
    hw.now_ns += 100000000ULL;
    gpu_idle.now_ns = hw.now_ns;
    assert(dw_dvfs_report_gpu_window(&gpu_idle, &gdec) == 0);
    assert(gdec.target_freq_khz == 400000U);
    hw.now_ns += 5000000ULL;
    dw_dvfs_boost(DW_QOS_UI, 80U, hw.now_ns);
    dw_dvfs_get_stats(&st);
    assert(st.cur_freq_khz[DW_DOMAIN_GPU] >= 586000U);

    /* 9. Test saturated GPU window ramps immediately to temporary 850 MHz cap */
    hw.now_ns += 16000000ULL;
    dw_gpu_window_sample_t gpu_sat = {
        .now_ns = hw.now_ns, .busy_ns = 15000000ULL, .total_ns = 16000000ULL,
        .idle_streak_ns = 0ULL, .peak_qos = DW_QOS_UI
    };
    assert(dw_dvfs_report_gpu_window(&gpu_sat, &gdec) == 0);
    assert(gdec.target_freq_khz == 850000U);

    /* 10. Test stepless 5 MHz continuous step inside same 6.25 mV envelope skips PWRAP */
    hw.now_ns += 80000000ULL; /* expire down rate-limit & boost */
    dw_gpu_window_sample_t gpu_mid = {
        .now_ns = hw.now_ns, .busy_ns = 9000000ULL, .total_ns = 16000000ULL,
        .idle_streak_ns = 0ULL, .peak_qos = DW_QOS_DF
    };
    uint64_t pwrap_before = hw.pwrap_writes;
    assert(dw_dvfs_report_gpu_window(&gpu_mid, &gdec) == 0);
    assert(gdec.target_freq_khz < 850000U && gdec.target_freq_khz > 700000U);
    assert((gdec.target_freq_khz % 5000U) == 0U);
    /* Next tiny step within same voltage bucket (e.g. +5..10 MHz) should skip PWRAP */
    uint32_t f1 = gdec.target_freq_khz;
    dw_opp_entry_t e1, e2;
    assert(dw_opp_envelope_for_freq(DW_DOMAIN_GPU, f1, &e1));
    assert(dw_opp_envelope_for_freq(DW_DOMAIN_GPU, f1 + 5000U, &e2));
    if (e1.volt_step == e2.volt_step && e1.vsram_step == e2.vsram_step) {
        pwrap_before = hw.pwrap_writes;
        hw.now_ns += 16000000ULL;
        /* Pick util=71% so raw_khz stays inside the same 6.25 mV voltage bucket */
        dw_opp_entry_t e_step;
        uint32_t expected_next = (((f1 * 71U) / 70U) + 4999U) / 5000U * 5000U;
        assert(dw_opp_envelope_for_freq(DW_DOMAIN_GPU, expected_next, &e_step));
        if (e1.volt_step == e_step.volt_step && e1.vsram_step == e_step.vsram_step) {
            dw_gpu_window_sample_t gpu_nudge = {
                .now_ns = hw.now_ns, .busy_ns = (16000000ULL * 71ULL) / 100ULL, .total_ns = 16000000ULL,
                .idle_streak_ns = 0ULL, .peak_qos = DW_QOS_DF
            };
            assert(dw_dvfs_report_gpu_window(&gpu_nudge, &gdec) == 0);
            assert(gdec.target_freq_khz == expected_next);
            assert(hw.pwrap_writes == pwrap_before);
        }
    }

    dw_dvfs_get_stats(&st);
    assert(hw.invariant_violations == 0);
    assert(st.pmic_errors == 0);

    printf("ALL MT6768 DVFS UNIT TESTS PASSED! (0 invariant violations, 0 PMIC errors, GPU=%u kHz)\n",
           st.cur_freq_khz[DW_DOMAIN_GPU]);
    return 0;
}
