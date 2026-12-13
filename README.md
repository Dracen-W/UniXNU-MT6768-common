# UniXNU-MT6768-common

English | [简体中文](README.zh-CN.md)

Shared MediaTek MT6768 / MT6769Z (Helio G85) SoC configuration, device tree includes, XNU kernel patches, and OS-agnostic DVFS/PMIC power control for [UniXNU-merlinx](https://github.com/Dracen-W/UniXNU-merlinx).

## Current Status (Hardware-Verified on `merlinx`)

- **iOS 16.7.16 (`20H392`, XNU `8796.141.3`)**: Hardware-verified through Step 3c — 8-core AMP 2-cluster (`6×Cortex-A55 + 2×Cortex-A75`, `__ARM_AMP__=1`, `armcpu-self-ipi=1`), EL2-to-EL1 drop with `SPAN=1`, TTEP flush, workqueue parallelism, Phase 1 CPU/GPU/CCI DVFS with MT6358 PMIC VSRAM/VPROC tracking (`bea379f`), 0 kernel panics.
- **iPadOS 17.7.11 (`21H461`)**: Confirmed working on hardware (8-core SMP + Mali-G52 + NativeEmmc), preserved as legacy baseline.

## Power & DVFS Core (`power/` + `include/dw_power/`)

The DVFS engine is written in OS-agnostic C99 with zero kernel-header dependencies so it can be reused across XNU, Linux, and host unit tests:

| Path | Responsibility |
| --- | --- |
| `include/dw_power/dw_dvfs_abi.h` | Standard C ABI v1 (`DW_DVFS_ABI_VERSION = 1`): 6-tier normalized QoS taxonomy (`DW_QOS_BG` .. `DW_QOS_RT`), 4 power domains (`CPU_LITTLE`, `CPU_BIG`, `CCI`, `GPU`), `dw_dvfs_platform_ops_t` callbacks (`now_ns`, `udelay`, `lock`/`unlock`, `mmio_read32`/`mmio_write32`), and `dw_dvfs_tuning_t`. |
| `include/dw_power/dw_pmic_mt6358.h` | MT6768 APMIXSYS (`0x1000c000`) + PWRAP WACS2 (`0x1000d000`) + MT6358 PMIC buck/SRAM register map and step-conversion helpers. |
| `power/dw_governor_core.c` | Rate-limited QoS/utilization governor (`12 ms` up / `80 ms` down, `125%` headroom, `80 ms` input boost, knee dwell). |
| `power/mt6768_opp_table.c` | Verified MT6768 OPP tables keeping APMIXSYS PLL VCO within `[1500, 3800] MHz`. |
| `power/mt6768_pll.c` | APMIXSYS PLL frequency programming (`ARMPLL_L`, `ARMPLL_LL`, `CCIPLL`, `GPUPLL`/`MFGPLL`). |
| `power/mt6768_pmic_arb.c` | MT6358 PWRAP WACS2 rail arbiter enforcing VSRAM/VPROC voltage-tracking invariants. |
| `tests/test_dw_dvfs.c` | Host unit tests (runnable with ASan/UBSan) verifying OPP ordering, VCO bounds, and zero PMIC tracking violations. |

### Verified MT6768 OPP Ranges & MT6358 PMIC Rules

| Domain | PLL / Rail | OPP Levels | Range | Efficiency Knee |
| --- | --- | --- | --- | --- |
| `CPU_LITTLE` (6×A55) | `ARMPLL_LL` / `VPROC12` + `VSRAM_PROC12` | 16 | `500 – 1700 MHz` (`650 – 962.5 mV`) | `1375 MHz` |
| `CPU_BIG` (2×A75) | `ARMPLL_L` / `VPROC11` + `VSRAM_PROC11` | 16 | `850 – 2000 MHz` (`675 – 1087.5 mV`) | `1621 MHz` |
| `CCI` | `CCIPLL` / shared `VPROC12` + `VSRAM_PROC12` | — | `500 – 1187 MHz` | Tracks `CPU_LITTLE` max voltage |
| `GPU` (Mali-G52 MC2) | `MFGPLL` / `VGPU` + `VSRAM_GPU` | 32 + 5 MHz stepless DDS | `299 – 1000 MHz` (`612.5 – 950 mV`) | Stepless `400–850 MHz` (`posdiv=4`, same-voltage skips PWRAP); `850 MHz` is temporary until Phase 2 thermal/power tuning raises it to `950 MHz` |

**MT6358 Hardware Safety Invariants (`dw_pmic_mt6358.h`)**:
- Linear voltage step: `500000 uV + step * 6250 uV`, hard ceiling `step <= 99` (`1118.75 mV`).
- `VSRAM >= 850 mV` (`step >= 56`), and `100 mV <= VSRAM - VPROC <= 200 mV` (`16..32` steps) at every transition step.
- Scale-up order: raise `VSRAM` -> raise `VPROC` -> raise PLL; scale-down order: lower PLL -> lower `VPROC` -> lower `VSRAM`.
- `A55-LL` and `CCI` share `VPROC12` / `VSRAM_PROC12`; the arbiter always applies the maximum required rail voltage across both domains.

## Configuration Layering (`CONFIG_XNU_DW_*`)

- [`configs/mt6768.config`](configs/mt6768.config): SoC baseline fragment loaded first by board `board.toml`, declaring both core SoC knobs (`CONFIG_XNU_DW_MT6768_*`) and unified DVFS/PM defaults (`CONFIG_XNU_DW_DVFS_*`, `CONFIG_XNU_DW_CPUFREQ_*`, `CONFIG_XNU_DW_GPUFREQ_*`, `CONFIG_XNU_DW_EMMC_PM_*`).
- [`configs/example.config`](configs/example.config): Blank reference template documenting all SoC parameters.
- Board (`configs/merlinx_defconfig`) and OS (`configs/merlinx-iOS16.7.config`) fragments in `UniXNU-merlinx` layer on top and take final precedence.

## SoC Patch Series (`patches/xnu/series`)

- `mt6768-emmc-personality.patch`
- `mt6768-mali-personality.patch`
- `mt6768-workqueue-parallelism.patch`
- `mt6768-smp-flush-ttep.patch`
- `mt6768-smp-el2-drop.patch`

## Audio Core & CoreAudio HAL (`audio/` + `include/mt6768_audio/`)

SoC-level MT6768 AFE playback and generic iOS CoreAudio HAL driver (board-specific SmartPA codecs such as Cirrus Logic CS35L41 stay in each device repository):

| Path | Responsibility |
| --- | --- |
| `include/mt6768_audio/mt6768_audio_abi.h` | Shared 64 KiB DMA ring + `IOUserClient` selector ABI between MT6768 kernel audio services and userland CoreAudio HAL. |
| `include/mt6768_audio/mt6768_afe.h` | OS-agnostic MT6768 AFE (`0x11220000`), TOPCKGEN/INFRA/APMIXED APLL1, and GPIO pinmux interface (`mt6768_afe_ops_t` + `mt6768_afe_board_cfg_t`). |
| `audio/mt6768_afe.c` | Freestanding C11 implementation of AFE DL1 DMA (48 kHz 16-bit stereo), I2S3 standard AFE clock mode (`AFE_I2S_CON3 = 0x0A09`, `AUDIO_TOP_CON1` `I2S4_BCLK` un-gated), and ADDA routing. |
| `audio/hal/mt6768_audio_plugin.c` | Clean-room iOS ARM64 CoreAudio `AudioServerPlugIn` exposing the 4 BuiltIn devices (`Speaker`, `Hawking`, `Actuator`, `Codec`) over the shared DMA ring. |
| `tests/test_mt6768_afe.c` | Host unit tests verifying clock un-gating, GPIO pinmux, DL1 ring setup, `AFE_I2S_CON3 = 0x0A09`, and clean shutdown. |
## I2C v2 PIO/FIFO Controller (`i2c/` + `include/mt6768_i2c/`)

OS-agnostic polling PIO/FIFO driver for MT6768 AP I2C controllers (`mt_i2c_regs_v2`, e.g., `i2c0@11007000`), shared by panel backlight ICs, battery fuel gauges, and other short-transfer I2C peripherals:

| Path | Responsibility |
| --- | --- |
| `include/mt6768_i2c/mt6768_i2c.h` | Register map (`mt_i2c_regs_v2`), `INFRACFG_AO` `CLK_IFR_I2C_AP` gate bit, `mt6768_i2c_ops_t`, and write/read/combined-WRRD API. |
| `i2c/mt6768_i2c.c` | Freestanding C11 8-byte FIFO polling driver preserving bootloader-calibrated timing across soft resets, with automatic timeout/arbitration recovery. |
| `tests/test_mt6768_i2c.c` | Host unit tests covering clock un-gating, timing preservation, WRRD repeated-START transfers, NACK probing, and timeout/arbitration reset recovery. |
