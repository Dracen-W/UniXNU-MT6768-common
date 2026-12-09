/* SPDX-License-Identifier: MIT */
/*
 * dw_dvfs_abi.h - OS-agnostic standard C ABI for MT6768/MT6769Z DVFS & Power Control.
 *
 * Designed for cross-kernel reuse (XNU/iOS, Linux, UEFI) with zero OS header
 * dependencies. The host kernel provides five primitive callbacks (time, delay,
 * lock, MMIO, optional log) and feeds normalized 6-tier QoS utilization windows
 * and interaction boosts into this engine.
 */
#ifndef DW_POWER_DVFS_ABI_H
#define DW_POWER_DVFS_ABI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DW_DVFS_ABI_VERSION 1U

/*
 * Normalized 6-tier workload QoS taxonomy.
 * XNU maps its 6 scheduling buckets (TH_BUCKET_SHARE_BG .. TH_BUCKET_FIXPRI)
 * 1:1 onto these tiers; Linux/Android may map uclamp/cgroup tiers identically.
 */
typedef enum dw_qos_tier {
    DW_QOS_IDLE = -1,
    DW_QOS_BG   = 0,  /* Background maintenance, logging, deferred sync */
    DW_QOS_UT   = 1,  /* Utility, indexing, background media/asset prep */
    DW_QOS_DF   = 2,  /* Default / Non-UI normal workloads */
    DW_QOS_IN   = 3,  /* User-Initiated (app launch, active loading) */
    DW_QOS_UI   = 4,  /* User-Interactive (compositor, animations, touch) */
    DW_QOS_RT   = 5,  /* Realtime / Above-UI (audio, display vsync, HID) */
    DW_QOS_TIER_COUNT = 6
} dw_qos_tier_t;

typedef enum dw_power_domain {
    DW_DOMAIN_CPU_LITTLE = 0, /* 6x Cortex-A55 (ARMPLL_LL, VPROC12) */
    DW_DOMAIN_CPU_BIG    = 1, /* 2x Cortex-A75 (ARMPLL_L,  VPROC11) */
    DW_DOMAIN_CCI        = 2, /* Coherent Interconnect (CCIPLL, shares VPROC12) */
    DW_DOMAIN_GPU        = 3, /* Mali-G52 MC2 (GPUPLL/MFGPLL, VGPU) */
    DW_DOMAIN_COUNT      = 4
} dw_power_domain_t;

typedef struct dw_opp_entry {
    uint32_t freq_khz;    /* Target output clock in kHz */
    uint32_t volt_uv;     /* Core rail voltage (Vproc / Vgpu) in uV */
    uint32_t vsram_uv;    /* Tracking SRAM rail voltage in uV */
    uint8_t  posdiv_sel;  /* APMIXSYS PLL POSDIV selector (div = 1 << posdiv_sel) */
    uint8_t  volt_step;   /* MT6358 linear selector: (volt_uv - 500000) / 6250 */
    uint8_t  vsram_step;  /* MT6358 linear selector for VSRAM */
    uint8_t  reserved;
} dw_opp_entry_t;

typedef struct dw_dvfs_platform_ops {
    uint64_t (*now_ns)(void *ctx);
    void     (*udelay)(void *ctx, uint32_t us);
    void     (*lock)(void *ctx);
    void     (*unlock)(void *ctx);
    uint32_t (*mmio_read32)(void *ctx, uintptr_t base, uint32_t offset);
    void     (*mmio_write32)(void *ctx, uintptr_t base, uint32_t offset, uint32_t val);
    void     (*log_line)(void *ctx, const char *msg); /* optional, may be NULL */
    void    *ctx;
    uintptr_t apmixed_base; /* Mapped VA for MT6768 APMIXSYS (PA 0x1000c000) */
    uintptr_t pwrap_base;   /* Mapped VA for MT6768 PWRAP    (PA 0x1000d000) */
} dw_dvfs_platform_ops_t;

/*
 * Governor tuning parameters (populated from CONFIG_XNU_DW_DVFS_* / boot-args).
 * Zero fields are replaced with safe "Balanced & Smooth" defaults on init.
 */
typedef struct dw_dvfs_tuning {
    uint32_t cpu_up_rate_limit_ms;     /* Default: 12 ms */
    uint32_t cpu_down_rate_limit_ms;   /* Default: 80 ms */
    uint32_t cpu_headroom_pct;         /* Default: 125 (1.25x, schedutil-style) */
    uint32_t cpu_knee_dwell_windows;   /* Default: 1 (dwell 1 window at efficient knee) */
    uint32_t cpu_little_knee_khz;      /* Default: 1375000 kHz */
    uint32_t cpu_big_knee_khz;         /* Default: 1621000 kHz */
    uint32_t cpu_little_ui_floor_khz;  /* Default: 1275000 kHz */
    uint32_t cpu_big_ui_floor_khz;     /* Default: 1443000 kHz */
    uint32_t cpu_little_ut_cap_khz;    /* Default: 1175000 kHz */
    uint32_t cpu_big_ut_cap_khz;       /* Default: 1354000 kHz */
    uint32_t cpu_little_bg_cap_khz;    /* Default: 950000 kHz */
    uint32_t cpu_big_bg_cap_khz;       /* Default: 1087000 kHz */
    uint32_t input_boost_ms;           /* Default: 80 ms */

    uint32_t gpu_up_threshold_pct;     /* Default: 45 (Panfrost-tuned) */
    uint32_t gpu_down_diff_pct;        /* Default: 5 */
    uint32_t gpu_idle_gate_ms;         /* Default: 50 ms (~3 frames @ 60 Hz) */
    uint32_t gpu_ui_floor_khz;         /* Default: 586000 kHz */
    uint32_t gpu_bg_cap_khz;           /* Default: 535000 kHz */
    bool     enable_cpu_dvfs;          /* Default: true */
    bool     enable_gpu_dvfs;          /* Default: true (PLL scaling) */
    bool     start_in_boot_hold;       /* Default: true (max perf until UI ready) */
    /*
     * Continuous (stepless) GPU frequency scaling knobs.
     * NOTE: Default gpu_max_freq_khz is temporarily capped at 850000 kHz (850 MHz @ 800 mV)
     * until Phase 2 thermal/power optimization is complete; planned raise to 950000 kHz.
     */
    uint32_t gpu_max_freq_khz;         /* Default: 850000 kHz (temporary; planned 950000 kHz) */
    uint32_t gpu_step_khz;             /* Default: 5000 kHz (5 MHz continuous quantization) */
    uint32_t gpu_target_util_pct;      /* Default: 70 (target GPU busy % for continuous scaling) */
    uint32_t gpu_down_rate_limit_ms;   /* Default: 60 ms (smooth ramp-down damping) */
} dw_dvfs_tuning_t;

/* Per-cluster utilization window reported by host OS scheduler bridge. */
typedef struct dw_cpu_window_sample {
    uint64_t now_ns;
    uint64_t window_ns;
    uint64_t busy_ns[DW_QOS_TIER_COUNT]; /* Max-core or aggregate busy time per QoS tier */
    uint64_t idle_ns;
    dw_qos_tier_t peak_qos;              /* Highest QoS tier observed in this window */
} dw_cpu_window_sample_t;

/* GPU utilization window reported by Mali-G52 job-slot tracker. */
typedef struct dw_gpu_window_sample {
    uint64_t now_ns;
    uint64_t busy_ns;
    uint64_t total_ns;
    uint64_t idle_streak_ns;             /* Continuous idle duration since last job done */
    dw_qos_tier_t peak_qos;
} dw_gpu_window_sample_t;

typedef struct dw_gpu_decision {
    uint32_t target_freq_khz;
    bool     want_power_gate;            /* True when idle_streak >= gpu_idle_gate_ms */
    bool     freq_changed;
} dw_gpu_decision_t;

typedef struct dw_dvfs_stats {
    uint32_t cur_freq_khz[DW_DOMAIN_COUNT];
    uint32_t cur_volt_uv[DW_DOMAIN_COUNT];
    uint32_t cur_vsram_uv[DW_DOMAIN_COUNT];
    uint32_t thermal_cap_khz[DW_DOMAIN_COUNT];
    uint64_t transitions[DW_DOMAIN_COUNT];
    uint64_t boost_events;
    uint64_t pmic_errors;
    bool     active;
    bool     boot_hold;
} dw_dvfs_stats_t;

/* Lifecycle & configuration */
void dw_dvfs_default_tuning(dw_dvfs_tuning_t *out_tuning);
int  dw_dvfs_init(uint32_t abi_version,
                  const dw_dvfs_platform_ops_t *ops,
                  const dw_dvfs_tuning_t *tuning);
void dw_dvfs_set_boot_hold(bool hold);
void dw_dvfs_set_enabled(bool enabled);

/* Periodic telemetry & boost entrypoints */
int  dw_dvfs_report_cpu_window(const dw_cpu_window_sample_t *little_sample,
                               const dw_cpu_window_sample_t *big_sample);
int  dw_dvfs_report_gpu_window(const dw_gpu_window_sample_t *gpu_sample,
                               dw_gpu_decision_t *out_decision);
void dw_dvfs_boost(dw_qos_tier_t tier, uint32_t duration_ms, uint64_t now_ns);
void dw_dvfs_set_thermal_cap(dw_power_domain_t domain, uint32_t max_freq_khz);

/* Inspection & OPP table queries */
void dw_dvfs_get_stats(dw_dvfs_stats_t *out_stats);
const dw_opp_entry_t *dw_dvfs_get_opp_table(dw_power_domain_t domain, size_t *out_count);

#ifdef __cplusplus
}
#endif

#endif /* DW_POWER_DVFS_ABI_H */
