# UniXNU-MT6768-common

[English](README.md) | 简体中文

面向 [UniXNU-merlinx](https://github.com/Dracen-W/UniXNU-merlinx) 的 MediaTek MT6768 / MT6769Z（Helio G85）共享 SoC 配置、设备树片段、XNU 内核补丁以及跨内核 DVFS / PMIC 电源管理核心。

## 当前状态（已在 `merlinx` 真机验证）

- **iOS 16.7.16（`20H392`，XNU `8796.141.3`）**：已通过 Step 3c 全量真机验证——8 核 AMP 大小核双集群调度（`6×Cortex-A55 + 2×Cortex-A75`，`__ARM_AMP__=1`，`armcpu-self-ipi=1`）、EL2 降级 EL1（`SPAN=1`）、TTEP 刷新、工作队列并行化，以及 Phase 1 CPU/GPU/CCI DVFS 与 MT6358 PMIC VSRAM/VPROC 压差追踪（`bea379f`），全程 0 内核 panic。
- **iPadOS 17.7.11（`21H461`）**：已验证可用（8 核 SMP + Mali-G52 + NativeEmmc），作为早期基线保留。

## 电源管理与 DVFS 核心（`power/` + `include/dw_power/`）

DVFS 引擎采用纯标准 C99 实现，零内核头文件依赖，可在 XNU、Linux 及宿主机单元测试间直接复用：

| 路径 | 职责 |
| --- | --- |
| `include/dw_power/dw_dvfs_abi.h` | 标准 C ABI v1（`DW_DVFS_ABI_VERSION = 1`）：6 级统一 QoS 分类（`DW_QOS_BG` .. `DW_QOS_RT`）、4 个电源域（`CPU_LITTLE`、`CPU_BIG`、`CCI`、`GPU`）、`dw_dvfs_platform_ops_t` 平台回调（`now_ns`、`udelay`、`lock`/`unlock`、`mmio_read32`/`mmio_write32`）及 `dw_dvfs_tuning_t` 调优参数。 |
| `include/dw_power/dw_pmic_mt6358.h` | MT6768 APMIXSYS（`0x1000c000`）、PWRAP WACS2（`0x1000d000`）与 MT6358 PMIC 轨压寄存器定义及步进换算辅助函数。 |
| `power/dw_governor_core.c` | 带速率限制的 QoS/负载调频器（升频 `12 ms` / 降频 `80 ms`、`125%` 裕量、`80 ms` 触摸提频、能效拐点驻留）。 |
| `power/mt6768_opp_table.c` | 经实机校验的 MT6768 OPP 频压表，保证 APMIXSYS PLL VCO 始终处于 `[1500, 3800] MHz` 安全区间。 |
| `power/mt6768_pll.c` | APMIXSYS PLL 频率写入（`ARMPLL_L`、`ARMPLL_LL`、`CCIPLL`、`GPUPLL`/`MFGPLL`）。 |
| `power/mt6768_pmic_arb.c` | MT6358 PWRAP WACS2 轨压仲裁器，严格执行 VSRAM/VPROC 压差不变量。 |
| `tests/test_dw_dvfs.c` | 宿主机单元测试（支持 ASan/UBSan），校验 OPP 单调性、VCO 边界及 0 次 PMIC 压差违例。 |

### MT6768 OPP 范围与 MT6358 PMIC 压差铁律

| 电源域 | PLL / 供电轨 | OPP 档位数 | 频压范围 | 备注 |
| --- | --- | --- | --- | --- |
| `CPU_LITTLE`（6×A55） | `ARMPLL_LL` / `VPROC12` + `VSRAM_PROC12` | 16 档 | `500 – 1700 MHz`（`650 – 962.5 mV`） | 能效拐点 `1375 MHz` |
| `CPU_BIG`（2×A75） | `ARMPLL_L` / `VPROC11` + `VSRAM_PROC11` | 16 档 | `850 – 2000 MHz`（`675 – 1087.5 mV`） | 能效拐点 `1621 MHz` |
| `CCI` | `CCIPLL` / 共享 `VPROC12` + `VSRAM_PROC12` | — | `500 – 1187 MHz` | 与 `CPU_LITTLE` 取最大轨压 |
| `GPU`（Mali-G52 MC2） | `MFGPLL` / `VGPU` + `VSRAM_GPU` | 32 档 + 5 MHz 无级 DDS | `299 – 1000 MHz`（`612.5 – 950 mV`） | `400–850 MHz` 无级调节（同压跳过 PWRAP）；`850 MHz` 为临时上限，待 Phase 2 温控/能效优化后放开至 `950 MHz` |

**MT6358 硬件安全铁律（`dw_pmic_mt6358.h`）**：
- 线性电压步进：`500000 uV + step * 6250 uV`，硬上限 `step <= 99`（`1118.75 mV`）。
- `VSRAM >= 850 mV`（`step >= 56`），且任意中间步骤均需满足 `100 mV <= VSRAM - VPROC <= 200 mV`（`16..32` 步）。
- 升频顺序：先升 `VSRAM` → 再升 `VPROC` → 最后写 PLL；降频顺序严格相反：先降 PLL → 再降 `VPROC` → 最后降 `VSRAM`。
- `A55-LL` 与 `CCI` 共用 `VPROC12` / `VSRAM_PROC12`，仲裁器始终按两个域中的最高电压需求供电。

## 分层配置体系（`CONFIG_XNU_DW_*`）

- [`configs/mt6768.config`](configs/mt6768.config)：SoC 基线配置片段，由设备仓库 `board.toml` 最先加载，声明核心 SoC 开关（`CONFIG_XNU_DW_MT6768_*`）与统一 DVFS/PM 默认值（`CONFIG_XNU_DW_DVFS_*`、`CONFIG_XNU_DW_CPUFREQ_*`、`CONFIG_XNU_DW_GPUFREQ_*`、`CONFIG_XNU_DW_EMMC_PM_*`）。
- [`configs/example.config`](configs/example.config)：空白参考模板，列出全部 SoC 参数说明。
- `UniXNU-merlinx` 中的板级配置（`configs/merlinx_defconfig`）与 OS 覆写配置（`configs/merlinx-iOS16.7.config`）依次叠加并拥有最终优先级。

## SoC 内核补丁序列（`patches/xnu/series`）

- `mt6768-emmc-personality.patch`
- `mt6768-mali-personality.patch`
- `mt6768-workqueue-parallelism.patch`
- `mt6768-smp-flush-ttep.patch`
- `mt6768-smp-el2-drop.patch`

## 音频核心与 CoreAudio HAL（`audio/` + `include/mt6768_audio/`）

SoC 级 MT6768 AFE 播放核心与通用 iOS CoreAudio HAL 插件（具体机型的 SmartPA 功放如 Cirrus Logic CS35L41 与板级引脚参数保留在各设备仓库）：

| 路径 | 职责 |
| --- | --- |
| `include/mt6768_audio/mt6768_audio_abi.h` | 内核音频服务与用户态 CoreAudio HAL 共享的 64 KiB DMA 环形缓冲及 `IOUserClient` ABI。 |
| `include/mt6768_audio/mt6768_afe.h` | 操作系统无关的 MT6768 AFE（`0x11220000`）、TOPCKGEN/INFRA/APMIXED APLL1 与 GPIO 复用接口（`mt6768_afe_ops_t` + `mt6768_afe_board_cfg_t`）。 |
| `audio/mt6768_afe.c` | 纯 C11 实现：AFE DL1 DMA（48 kHz 16-bit 立体声）、I2S3 标准 AFE 时钟模式（`AFE_I2S_CON3 = 0x0A09`，放开 `AUDIO_TOP_CON1` `I2S4_BCLK` 门控）与 ADDA 互连。 |
| `audio/hal/mt6768_audio_plugin.c` | 洁净室 iOS ARM64 CoreAudio `AudioServerPlugIn`，暴露 4 个 BuiltIn 设备（`Speaker`、`Hawking`、`Actuator`、`Codec`）并对接共享 DMA 环。 |
| `tests/test_mt6768_afe.c` | 宿主机单元测试，校验时钟解门控、GPIO 复用、DL1 环形缓冲、`AFE_I2S_CON3 = 0x0A09` 与停止流程。 |
## I2C v2 PIO/FIFO 控制器（`i2c/` + `include/mt6768_i2c/`）

面向 MT6768 AP I2C 控制器（`mt_i2c_regs_v2`，如 `i2c0@11007000`）的操作系统无关轮询式 PIO/FIFO 驱动，供面板背光芯片、电量计与其他短报文 I2C 外设复用：

| 路径 | 职责 |
| --- | --- |
| `include/mt6768_i2c/mt6768_i2c.h` | `mt_i2c_regs_v2` 寄存器定义、`INFRACFG_AO` `CLK_IFR_I2C_AP` 门控位、`mt6768_i2c_ops_t` 以及读写与组合 WRRD 接口。 |
| `i2c/mt6768_i2c.c` | 纯 C11 8 字节 FIFO 轮询驱动，软复位时保留引导程序校准好的总线时序，并支持超时/仲裁丢失自动恢复。 |
| `tests/test_mt6768_i2c.c` | 宿主机单元测试，覆盖时钟解门控、时序保留、Repeated-START 组合读写、NACK 探测与超时/仲裁复位恢复。 |
