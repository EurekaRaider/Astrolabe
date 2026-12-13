# Architecture

[Back to README](../../README.md)

`astrolabe-host` runs the full manufacturing RF test stack inside a single low-latency C++23 process (released under **GNU GPLv3**), controlled externally over **SCPI-1999** via Raw TCP Socket (`:5025`), **IVI-6.1 HiSLIP 1.1** (`:4880`), or the embedded offline **Web Console** (`:8080`, REST + SSE + binary traces). All built-in communication standards and external C-ABI standard plugins (`plugin_abi.h`) operate strictly above a calibrated baseband contract (`CalibratedIqBurst` in $\sqrt{\text{mW}}$ and unit-RMS `IdealBasebandWaveform`), keeping hardware drivers and hardware-specific calibration math completely decoupled from software DSP.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="astrolabe-architecture-dark.svg" />
  <img src="astrolabe-architecture.svg" alt="Astrolabe architecture: clients connect over SCPI-1999, HiSLIP 1.1 and HTTP/SSE to astrolabe-host (Control & Web, Host Engine, Pure Standards, Hardware HAL), with a gold baseband gate between standards and hardware, station storage on the side, and astrolabe-wavegen for offline SigMF synthesis." />
</picture>

The diagram is generated: edit and re-run [`gen_architecture_svg.py`](gen_architecture_svg.py) to update both the light and dark variants.

[Diagram viewer](astrolabe-architecture.html) · [Detailed design (English)](architecture_en.md) · [Detailed design (中文设计文档)](architecture_zh.md) · [Wireless Demodulation Theory (EN)](../theory/demodulation_theory_en.html) · [解调第一性原理 (中文)](../theory/demodulation_theory_zh.html) · [SCPI User Manual (EN)](../user-guide/scpi_manual_en.html) · [SCPI 指令手册 (中文)](../user-guide/scpi_manual_zh.html)

## Module map

| Target / Module | Responsibility |
|---|---|
| `astrolabe_core` | Core domain types, 64B cache-line-aligned `AlignedSlabPool`, lock-free `SpscRingBuffer`, `ThreadPool`, cross-platform lock-free Epoch-RCU `AtomicSnapshot<T>`, and opt-in 24-hour rotating `AsyncLogger`. |
| `astrolabe_plugin` | `IStandardModule`, declarative `ScpiParamRule` matcher, thread-safe `StandardRegistry`, and isolated C-ABI dynamic plugin loader (`dlopen`/`LoadLibrary`, `plugin_abi.h` v1). |
| `astrolabe_dsp` | Cross-platform SIMD kernels (`ARM64-NEON`, `x86-AVX2`, scalar fallback), FIR filters, polyphase Kaiser `RationalResampler`, high-performance **FFTW3** (`libfftw3f`) single-precision SIMD FFT backend (with Apple `vDSP` and Radix-2 / Bluestein fallbacks, pre-warmed for power-of-2 and 3GPP DFT-s-OFDM lengths), and `SegmentedSpectrumStitcher`. |
| `astrolabe_cal` | Thread-safe hardware-extensible Envelope + Payload `SQLite3` WAL persistence (`sqlite_calibration_store`, `sqlite_fixture_store` → `astrolabe_cal.db`) and reusable `fixture_path_loss` tables; coordinates with `IHardwareCalibrator` to compile immutable snapshots swapped live via `AtomicSnapshot<T>`. |
| `astrolabe_waveform` | Native **SigMF v1.2** codec (`sigmf`, `sigmf_json`: `.sigmf-meta` + `.sigmf-data`, `cf32_le` and `ci16_le`) and raw binary IQ import/export. |
| `astrolabe_std_gprf` | Pure-baseband GPRF CW RMS/Peak power, PAPR, sub-Hz CW frequency error, and CW tone generation. |
| `astrolabe_std_bt` | Modular pure-baseband Bluetooth SIG RF-PHY (`bt_module`, `bt_burst_dsp`, `bt_framing`, `bt_tx`, `bt_rx_gfsk`, `bt_rx_edr`): BR (1M GFSK), EDR 2M ($\pi/4$-DQPSK), EDR 3M (8DPSK), BLE 1M, BLE 2M, and BLE Coded (S=2 & S=8) with fractional sample-rate resampling. |
| `astrolabe_std_wifi` | Modular pure-baseband IEEE 802.11 b/a/g/n/ac/ax/be (`wifi_module`, `wifi_11b`, `wifi_tables`, `wifi_ltf_tables`, `wifi_ru_tables`, `wifi_qam`, `wifi_mask`, `wifi_coding`, `wifi_ldpc_matrices`, `wifi_ldpc`, `wifi_ldpc_ratematch`, `wifi_ofdma_ru_plan`, `wifi_sig_codec`, `wifi_he_sig`, `wifi_eht_sig`, `wifi_ofdm_symbols`, `wifi_ofdm_sync`, `wifi_ofdm_eq`, `wifi_ofdm_tx`, `wifi_ofdm_tx_preamble`, `wifi_ofdm_rx`, `wifi_ofdm_rx_sync`, `wifi_ofdm_rx_sig`). |
| `astrolabe_std_3gpp_common` | Shared pure-math 3GPP foundation (`sequences`, `crc_and_rm`, `modulation_llr`, `ofdm_grid`, `slot_sync`, `annex_f_evm`, `rf_spectrum_time`, `ca_combiner`): Gold/Zadoff-Chu/low-PAPR sequences, CRC-6/11/16/24A/24B/24C, $\pi/2$-BPSK..256-QAM LLR demapper, CP-OFDM/DFT-s-OFDM resource grid, Annex F High/Low Dual-Window EVM, ACLR/SEM/OBW/In-band/TDD ON-OFF mask, and 2CC Carrier Aggregation DDC/combiner. |
| `astrolabe_std_lte` | Modular pure-baseband 3GPP LTE Release 8–15 (`lte_module`, `lte_tables`, `lte_fec_tbcc`, `lte_fec_turbo`, `lte_ul_pusch`, `lte_ul_pucch`, `lte_ul_prach_srs`, `lte_dl_tx`): 1.4–20 MHz + 2CC 40 MHz CA, UL PUSCH/PUCCH/PRACH/SRS, DL RMC & E-TM 1.1..3.3, TBCC Viterbi, and 8-state Max-Log-MAP QPP Turbo codec (`LTE:*`). |
| `astrolabe_std_nr` | Modular pure-baseband 3GPP 5G NR FR1 (`nr_module`, `nr_tables`, `nr_fec_polar`, `nr_ldpc_tables`, `nr_fec_ldpc`, `nr_ul_pusch`, `nr_ul_pucch`, `nr_ul_prach_srs`, `nr_dl_tx`): 5–100 MHz (SCS 15/30/60 kHz, incl. RedCap) + 2CC 200 MHz CA, UL PUSCH/PUCCH/PRACH/SRS, DL RMC & NR-FR1-TM, CA-SCL Polar, and BG1/BG2 Layered Min-Sum QC-LDPC (`NR5G:*`). |
| `astrolabe_hal_virtual` | Virtual USRP simulator (`virtual_rf_device`, `virtual_rf_synth`, `virtual_rf_tx`, `virtual_calibrator`) for B200 (56 MHz SISO) and X410 (400 MHz 4×4 MIMO) profiles, zero-copy `shared_ptr` loopback, and configurable channel impairments. |
| `astrolabe_hal_uhd` | Opt-in Ettus `libuhd` hardware backend (`-DASTROLABE_ENABLE_UHD=ON|OFF`, `OFF` by default; `uhd_rf_device`, `uhd_rf_tx`, `uhd_calibrator`) for physical USRP B200 / X410 with sqrt(mW) ADC scaling, high-PAPR digital TX backoff, and chunked low-latency TX loop cancellation. |
| `astrolabe_engine` | Modular `HostEngine` (`host_engine`, `host_engine_vsa`, `host_engine_vsg`, `host_engine_multidut`, `host_engine_cal`, `host_engine_fixture`) orchestrating VSA capture (`RF_BURST` trigger & SPSC multi-burst pipeline), serialized VSG playback/stop, Dynamic Range Guardrails (`-222` `Signal overdriven` / `Signal underdriven`), Segmented Spectrum Stitching, and shared-LO Multi-DUT polyphase DDC. |
| `astrolabe_scpi` | SCPI-1999 parser, modular command router (`scpi_router`, `scpi_router_state`, `scpi_router_actions`, `scpi_sys_commands`, `scpi_cal_commands`, `scpi_cal_vsg_commands`, `scpi_route_commands`, `scpi_vsa_commands`, `scpi_vsg_commands`, `scpi_std_fetch_commands`), IEEE 488.2 FIFO error queue, `ManagedTcpListener` (`socket_listener`) Raw TCP Socket server (`:5025`), and native IVI-6.1 HiSLIP 1.1 server (`:4880`). |
| `astrolabe_web` | Embedded offline HTTP/1.1 + SSE + binary trace (`ASPC` / `ATDM` / `ACNS`) Web Console (`web_server`, `http_protocol`, `json_codec`, `trace_encoder`, `web_api`, `web_api_inst`, `web_api_inst_patch`, `web_api_cal_diag`, plus embedded `web/` assets) on `:8080` with DNS-rebinding/CSRF protection and token-gated read-only lock. |
| `astrolabe-host` | Primary headless RF test host executable (`src/app/astrolabe_host/`). |
| `astrolabe-wavegen` | Standalone offline compliant waveform generator and SigMF inspector CLI (`src/app/astrolabe_wavegen/`). |
| `plugins/sample_zigbee` | Zero-C++ pure-C11 dynamic plugin (`libastrolabe_plugin_zigbee`) demonstrating IEEE 802.15.4 O-QPSK demodulation over `plugin_abi.h` v1. |

## Runtime paths

| Path in the diagram | Implementation |
|---|---|
| VISA / ATE client → `astrolabe-host` | [`TcpScpiServer`](../../src/scpi/tcp_scpi_server.cpp) (`:5025`) and [`HislipServer`](../../src/scpi/hislip_server.cpp) (`:4880`) feed commands into [`ScpiParser`](../../src/scpi/scpi_parser.cpp) and [`ScpiRouter`](../../src/scpi/scpi_router.cpp). |
| Browser → Embedded Web Console | [`WebServer`](../../src/web/web_server.cpp) (`:8080`) serves embedded offline `web/` UI assets, routes guarded REST APIs via [`web_api.cpp`](../../src/web/web_api.cpp), streams live SSE events, and encodes `ASPC`/`ATDM`/`ACNS` binary traces via [`trace_encoder.cpp`](../../src/web/trace_encoder.cpp). |
| `ScpiRouter` → `HostEngine` → VSA/VSG | [`HostEngine`](../../src/engine/host_engine.cpp) runs pre-capture dynamic-range checks, dispatches capture or stitched multi-segment sweeps through `IRfDevice`, validates post-capture ADC clipping/SNR, and invokes registered `IStandardModule` instances. |
| `IRfDevice` + `IHardwareCalibrator` → Standards | Every HAL backend applies its active `ICalibrationSnapshot` (DC, IQ imbalance, gain, PPM, and fixture loss) before emitting a unit-normalized `CalibratedIqBurst` ($\sqrt{\text{mW}}$), so built-in and C-ABI standard modules perform hardware-agnostic math. |
| `CAL:COMMIT` → live zero-restart hot-reload | [`SqliteCalibrationStore`](../../src/cal/sqlite_calibration_store.cpp) commits the new version in WAL mode, the active `IHardwareCalibrator` compiles a fresh immutable snapshot, and [`AtomicSnapshot<T>`](../../include/astrolabe/core/atomic_snapshot.hpp) atomically swaps the pointer with zero hot-path locks. |
| `ROUT:INST:PAR:RUN?` → Multi-DUT arbiter | [`HostEngine`](../../src/engine/host_engine_multidut.cpp) evaluates the span across all bound DUT center frequencies against the hardware analog LO window; compatible DUTs execute in a single wide-band multi-channel capture + parallel polyphase DDC, while wider spans safely serialize. |
| `astrolabe-wavegen` ↔ Station storage | Offline CLI synthesizes standard waveforms via pure standard modules and serializes SigMF v1.2 pairs through [`SigMfCodec`](../../src/waveform/sigmf.cpp), which `astrolabe-host` loads via `VSG:WAVEform:LOAD`. |

## Decoupling, ABI, and license boundaries

- **Acyclic CMake DAG.** Pure standards (`astrolabe_std_*`) link **only** `astrolabe_core`, `astrolabe_plugin`, and `astrolabe_dsp`; they never include any HAL or calibration headers. Adding a new SDR front-end or a completely new calibration math model requires zero edits to any demodulator or generator.
- **GNU GPLv3 + FFTW3 & optional UHD.** Released under `GPL-3.0-or-later`, Astrolabe links `libfftw3f` by default for SIMD FFTs across macOS, Linux, and Windows, while keeping Ettus `libuhd` optional (`-DASTROLABE_ENABLE_UHD=OFF` by default) so offline CI and development never require UHD drivers installed.
- **Versioned pure-C plugin boundary.** External shared libraries loaded via `--plugins-dir` sit in Layer 03 (`Pure Standards`) and depend only on [`plugin_abi.h`](../../include/astrolabe/plugin/plugin_abi.h), keeping external cellular, IoT, or proprietary standards independent of C++ compiler ABI and host rebuilds.
- **Sanitizers & deterministic lifecycle.** Every socket session, worker pool, logger thread, and VSG loop-playback thread is deterministically joined and verified across 20 CTest suites (18 GoogleTest unit/loopback + 2 live Python E2E) under `--preset tsan`, `--preset asan-ubsan`, and `--preset fallback-fft`, ensuring urgent `VSG:PLAY:STAT OFF` and HiSLIP `AsyncDeviceClear` commands stop RF output immediately without hangs or data races.
