# Astrolabe — SDR Manufacturing RF Test Host Architecture Specification

> **Core Architectural Invariants**:
> 1. **Zero GNU Radio Dependency**: All synchronization, filtering, equalization, pilot tracking, EVM/DEVM/Mask demodulation, and waveform synthesis are implemented natively in **pure C++23 + SIMD**. FFTs link thread-safe **FFTW3 (`libfftw3f`)** single-precision SIMD by default, falling back automatically to Apple Accelerate `vDSP` or built-in Radix-2 + Bluestein FFTs when FFTW3 is absent.
> 2. **Hard Physical Isolation with High Cohesion & Low Coupling (GNU GPLv3)**:
>    - **Hardware + Hardware-Specific Calibration** and **Pure Software Algorithms (built-in standards + external C-ABI dynamic plugins)** are decoupled strictly behind a standardized baseband contract (`CalibratedIqBurst` / `IdealBasebandWaveform`). Onboarding any new SDR hardware or calibration math model requires **zero edits** to any demodulator or protocol layer.
>    - Licensed under **GNU GPLv3 (`GPL-3.0-or-later`)**, enabling direct integration with **FFTW3 (`libfftw3f`)** and opt-in **Ettus `libuhd`**.

---

## 1. System Overview (Eight Cohesive, Low-Coupling Roles)

Think of **Astrolabe** as a modular, high-throughput **precision RF manufacturing inspection plant**:

1. **Instrument Protocol Front Desk (`astrolabe_scpi`)**: Handles SCPI-1999 parsing, modular command routing, IEEE 488.2 FIFO error queues, managed Raw TCP Socket (`:5025` plus optional per-station `INST1..INST4` ports), and native **IVI-6.1 HiSLIP 1.1** (`:4880`, with subaddress routing such as `hislip1` / `INST<n>` and clear-epoch `AsyncDeviceClear` protection). Exposes thread-safe read-only state snapshots and change events to the Web Console.
2. **Embedded Offline Web Console (`astrolabe_web` + `web/`)**: Listens on `:8080` by default, serving a zero-external-dependency offline bilingual (ZH/EN) SPA, guarded REST APIs, real-time SSE event streams, and compact binary trace frames (`ASPC` / `ATDM` / `ACNS`), locked read-only by default with CSRF and DNS-rebinding defenses.
3. **Orchestration Core (`astrolabe_engine`)**: Modular `HostEngine` orchestrating VSA acquisition (`RF_BURST` envelope trigger, bounded semaphore-pipelined multi-burst averaging), serialized VSG playback and instant RF mute, bidirectional Dynamic Range Guardrails, segmented spectrum stitching, multi-station RX channel/LO arbitration, and shared-LO polyphase DDC Multi-DUT testing — with zero compile-time dependencies on concrete HALs or standards.
4. **RF Hardware + Hardware-Specific Calibration (`hal/*` = `IRfDevice` + `IHardwareCalibrator`)**: Each hardware backend (Virtual USRP B200/X410, Ettus UHD B200/X410, or future custom front-ends) encapsulates **driver control** and **its own calibration model**, emitting calibrated baseband IQ expressed strictly in **$\sqrt{\text{mW}}$ at the DUT reference plane**.
5. **Lock-Free Hot-Swap Calibration Store (`astrolabe_cal`)**: Persists extensible 2D hardware calibration tables, reusable fixture path-loss tables, and active fixture settings in local SQLite3 WAL (`astrolabe_cal.db`) using an Envelope + Payload schema. `CAL:COMMIT` compiles an immutable snapshot and swaps it live via lock-free Epoch-RCU (`AtomicSnapshot<T>`) with zero restarts.
6. **High-Throughput Math Foundation (`astrolabe_dsp`)**: Cross-platform SIMD (`ARM64-NEON`, `x86-AVX2`, `Scalar-C++23`), block-reanchored NCO frequency shifting, SIMD real-tap FIR filters (RRC / Blackman lowpass), **FFTW3 / vDSP / Native** FFT backends, sub-Hz CW frequency estimator, and `SegmentedSpectrumStitcher`.
7. **Offline Waveform Codec (`astrolabe_waveform`)**: Native **SigMF v1.2** (`.sigmf-meta` + `.sigmf-data`, supporting `cf32_le` and `ci16_le`) and raw interleaved binary IQ import/export shared by `astrolabe-wavegen` and `astrolabe-host`.
8. **Pluggable Pure-Baseband Standards (`standards/*` + `astrolabe_plugin`)**: Built-in `GPRF`, `Bluetooth`, `Wi-Fi (11b–11be)`, `3GPP LTE`, and `5G NR (FR1)` modules plus runtime-loaded pure-C11 external plugins over `plugin_abi.h` v1 (exemplified by `plugins/sample_zigbee`). Every module operates purely on normalized baseband IQ without ever knowing hardware or calibration internals.

---

## 2. Enforced Boundaries: Acyclic Dependency DAG & Core Contracts

`CMakeLists.txt` splits the repository into 18 libraries/plugins and 2 executables so module decoupling is enforced at compile and link time:

```mermaid
flowchart TB
    HOST["astrolabe-host (Daemon: SCPI / HiSLIP / Web / VSA / VSG)"]
    WGEN["astrolabe-wavegen (Offline Waveform Generator & SigMF Inspector CLI)"]

    WEB["astrolabe_web (Embedded HTTP/1.1 + SSE + ASPC/ATDM/ACNS Binary Traces :8080)"]
    SCPI["astrolabe_scpi (SCPI-1999 Parser / Modular Router / Managed TCP & HiSLIP 1.1)"]
    ENG["astrolabe_engine (HostEngine: VSA/VSG / Bidirectional Guardrails / Multi-DUT DDC)"]
    PLUGIN["astrolabe_plugin (StandardRegistry + ScpiParamRule + Isolated C-ABI Loader)"]
    CAL["astrolabe_cal (SQLite3 WAL: cal_records + fixture_path_loss + host_settings)"]
    WAVE["astrolabe_waveform (SigMF v1.2 cf32_le / ci16_le Codec)"]
    DSP["astrolabe_dsp (NEON/AVX2 SIMD / FIR / Resampler / FFTW3+vDSP+Native FFT / Stitcher)"]
    CORE["astrolabe_core (64B Slab Pool / SPSC / ThreadPool / Epoch-RCU / 24h AsyncLogger)"]

    subgraph PureStandards["Pure-Baseband Standards — Depend ONLY on core + plugin + dsp (+ 3gpp_common) (Zero HAL/Cal)"]
        STD_GPRF["astrolabe_std_gprf (CW / Dual- & Multi-Tone / Gated & Channel Power / Sub-Hz CFO)"]
        STD_BT["astrolabe_std_bt (BR / EDR2 / EDR3 / BLE 1M & 2M & Coded S2/S8)"]
        STD_WIFI["astrolabe_std_wifi (11b / a / g / n / ac / ax / be 320M 4096-QAM 4x4 MIMO)"]
        STD_3GPP["astrolabe_std_3gpp_common (Gold/ZC / CRC / PAM LLR / Annex F EVM / SEM / 2CC CA)"]
        STD_LTE["astrolabe_std_lte (1.4-20M + 2CC 40M / PUSCH/PUCCH/PRACH/SRS / TBCC + Turbo)"]
        STD_NR["astrolabe_std_nr (FR1 5-100M + 2CC 200M / SCS 15/30/60k / Polar + QC-LDPC)"]
        ABI["External Pure-C11 Plugins (.dylib / .so / .dll -> sample_zigbee)"]
    end

    subgraph HardwareFrontends["Hardware + Specific Calibration Layer — Depend ONLY on core + dsp"]
        HAL_COM["astrolabe_hal_common (Shared 2D/Per-Band LinearCalibration + VSA/VSG Guardrails)"]
        HAL_SIM["astrolabe_hal_virtual (Virtual B200/X410 + VirtualCalibrator + Zero-Copy Loopback)"]
        HAL_UHD["astrolabe_hal_uhd (Opt-in ASTROLABE_ENABLE_UHD=ON: libuhd B200/X410)"]
    end

    HOST --> WEB
    HOST --> STD_GPRF
    HOST --> STD_BT
    HOST --> STD_WIFI
    HOST --> STD_LTE
    HOST --> STD_NR
    HOST --> HAL_SIM
    HOST -.->|"ASTROLABE_ENABLE_UHD=ON"| HAL_UHD

    WGEN --> WAVE
    WGEN --> STD_GPRF
    WGEN --> STD_BT
    WGEN --> STD_WIFI
    WGEN --> STD_LTE
    WGEN --> STD_NR

    WEB --> SCPI
    WEB --> DSP
    WEB --> CORE
    SCPI --> ENG
    ENG --> PLUGIN
    ENG --> CAL
    ENG --> WAVE
    ENG --> DSP
    ENG --> CORE

    STD_GPRF --> DSP
    STD_GPRF --> PLUGIN
    STD_BT --> DSP
    STD_BT --> PLUGIN
    STD_WIFI --> DSP
    STD_WIFI --> PLUGIN
    STD_LTE --> STD_3GPP
    STD_LTE --> PLUGIN
    STD_NR --> STD_3GPP
    STD_NR --> PLUGIN
    STD_3GPP --> DSP
    STD_3GPP --> CORE
    ABI -.->|"plugin_abi.h v1 (--plugins-dir)"| PLUGIN

    HAL_SIM --> HAL_COM
    HAL_UHD -.-> HAL_COM
    HAL_COM --> DSP
    HAL_COM --> CORE
    PLUGIN --> CORE
    CAL --> CORE
    WAVE --> CORE
    DSP --> CORE
```

### 2.1 The Sacred Baseband Contract (`CalibratedIqBurst` & `IdealBasebandWaveform`)

This contract is the sole interface separating the hardware domain from the DSP/standards domain:

- **RX Path (`CalibratedIqBurst`)**:
  - Before delivering IQ samples to the VSA pipeline, the active hardware backend uses its `IHardwareCalibrator` and active RCU snapshot to apply:
    1. DC offset subtraction and per-channel 2×2 IQ imbalance compensation (`compute_iq_compensation_matrix`);
    2. Per-channel 2D `(freq_hz, gain_db)` RX power calibration and external fixture path-loss amplitude scaling (steps 1–2 fused into one SIMD pass in `dsp::apply_rx_linear_cal_inplace()`);
    3. Reference crystal frequency offset compensation (`freq_ppm`) via `dsp::frequency_shift_inplace()`.
  - Samples are laid out channel-major and scaled to **$\sqrt{\text{mW}}$ (root-milliwatts) at the DUT reference plane**, so absolute power in any demodulator is always pure math:
    $$P_{\text{dBm}} = 10 \log_{10}\!\left(\frac{1}{N}\sum_{n=0}^{N-1} |x[n]|^2\right)$$
  - Standard modules **never know** USRP gain tables, ADC full-scale voltages, B200 vs. X410 differences, or future board-specific compensation models.
- **TX Path (`IdealBasebandWaveform`)**:
  - Waveform generators output unit-RMS (`RMS = 1.0`) complex baseband samples with sample rate, occupied bandwidth, and PAPR metadata.
  - The HAL backend and its `IHardwareCalibrator` resolve the 2D analog TX gain for target DUT power + fixture loss, apply high-PAPR digital backoff (`0.85 / max(1.0, peak_mag)` on UHD to avoid DAC clipping) plus residual digital scaling, pre-distort per-channel TX IQ/DC and TX PPM, and stream 4,096-sample DMA chunks with per-channel `ch_stop_epoch` instant cancellation and explicit EOB mute packets.

### 2.2 Extensible 2D Calibration Persistence, Saturation Knee Detection & Hot Swap

`astrolabe_cal` (`src/cal/sqlite_calibration_store.cpp`, `sqlite_fixture_store.cpp`) persists three SQLite3 WAL tables inside `astrolabe_cal.db`:

- `cal_records(record_id, backend_type, device_serial, model_type, version, created_utc, is_active, payload_format, payload_blob)` (with `idx_cal_active`): Handles transactional versioning and active pointers while keeping payload interpretation inside each backend&rsquo;s `IHardwareCalibrator`. Both Virtual and UHD backends currently share the compact `kv_v1` format (`include/astrolabe/hal/linear_cal_codec.hpp`) encoding per-channel 2D `(freq_hz, gain_db)` RX/TX offset tables, linear gain ceiling tables (`rx_ceil`, `tx_ceil`), per-channel RX/TX IQ/DC corrections, and `freq_ppm`.
- `fixture_path_loss(port_id, fixture_id, freq_hz, loss_db)`: Reusable across all hardware front-ends with piecewise-linear frequency interpolation. Effective loss resolution follows strict precedence: **per-channel override → uniform per-test override → role-specific port (`VSA<n>`/`VSG<n>`) → shared bidirectional `PORT<n>` → primary role (`VSA1`/`VSG1`) → `PORT1` → `0.0 dB`**.
- `host_settings(key, value)`: Persists host-level settings such as `active_fixture` across restarts.

**Key Calibration Engineering Details (`include/astrolabe/hal/linear_cal_table.hpp`)**:
- **Zero-Allocation Hot-Path Lookup**: At commit time, 2D calibration points are pre-indexed into `IndexedCalTable2D` and `IndexedGainCeilingTable` (zero heap allocations or sorting during captures). TX analog gain lookup uses a 24-step monotonic bisection (`resolve_tx_gain_offset()`, `< 1e-5 dB` error).
- **Automatic Saturation Knee Detection**: During stepped gain sweeps (`CAL:VSA:MEAS?` / `CAL:VSG:MEAS?`), `check_and_upsert_cal_gain_point()` compares each new point against nearby lower-gain points (within `±5 MHz`, step `>= 0.5 dB`). When compression triggers (`>= 1.0 dB` offset jump AND `>= 45%` slope loss — or live ADC clipping via `mark_gain_saturated()`), the distorted point is discarded, the linear gain ceiling (`rx_ceil` / `tx_ceil`) is locked, and `,SATURATED,<max_linear_gain_db>` is returned so automated ATE scripts smoothly advance to the next frequency without halting.
- **Zero-Restart Atomic Hot Swap**: After SQLite commit, the active `IHardwareCalibrator` compiles a new immutable `ICalibrationSnapshot` and swaps it atomically via `AtomicSnapshot<T>` — in-flight bursts complete cleanly while the very next burst uses the new calibration with zero hot-path locks.

### 2.3 Bidirectional Dynamic Range Guardrails (Hardware × Signal)

Both **RX (VSA)** and **TX (VSG)** paths enforce hardware/signal dynamic-range guardrails without coupling standards to hardware:

- **HAL Side**: Declares physical envelopes in `HardwareCapabilities` (`rx_max_peak_input_dbm`, `rx_min/max_ref_level_dbm`, `rx_noise_figure_db`, `rx_instantaneous_dr_db`, `typical_evm_floor_db`, `rx_min/max_gain_db`, `tx_min/max_gain_db`) and per-capture `is_saturated` clipping flags.
- **Standard Side**: Declares `SignalCharacteristics` (`papr_db`, `occupied_bw_hz`, `min_required_snr_db`, `required_evm_floor_db`).
- **RX Pre-, Mid-, and Post-Capture Checks**:
  1. **Pre-capture** (`host_engine_guardrail.cpp`): In auto-gain mode, checks `REFL` bounds, `REFL + PAPR` against peak input limits, and whether hardware `typical_evm_floor_db` supports `required_evm_floor_db` (manual `VSA:GAIN` skips `REFL` bounds, relying on gain ceilings and post-capture clipping checks);
  2. **Gain-ceiling enforcement**: Rejects RX gains exceeding calibrated `rx_ceil` (with `+0.55 dB` UHD DSA quantization slack);
  3. **Post-capture**: Checks `is_saturated` ADC clipping and whether measured signal power falls below thermal or ADC quantization noise floors.
- **TX Guardrails** (`virtual_rf_tx.cpp`, `uhd_rf_tx.cpp`): Rejects calibrated TX analog gains exceeding `tx_ceil` (`DynamicRangeOverload`) and digital DAC backoffs exceeding `30 dB` below `tx_min_gain_db` (`DynamicRangeUnderload`). Any violation pushes IEEE 488.2 **`-222`** with actionable guidance into `SYSTem:ERRor?`.

---

## 3. Hardware Envelopes, Virtual Profiles & Adaptive Spectrum Stitching

`VirtualRfDevice` ships two concrete hardware-faithful simulation profiles (`virtual:b200` and `virtual:x410`) for offline development and CI:

| Dimension | USRP B200 (`uhd:type=b200`) | USRP X410 + ZBX (`uhd:type=x4xx`) | Virtual B200 (`virtual:b200`) | Virtual X410 (`virtual:x410`) |
| :--- | :--- | :--- | :--- | :--- |
| **RF Channels** | 1 TX / 1 RX (SISO) | Up to 4 TX / 4 RX (MIMO / Multi-DUT) | 1 TX / 1 RX (SISO) | 4 TX / 4 RX (Coherent MIMO / Multi-DUT) |
| **Frequency Range** | 70 MHz – 6.0 GHz | 1 MHz – 7.2 GHz | 70 MHz – 6.0 GHz | 1 MHz – 7.2 GHz |
| **Max Instantaneous / Flat Usable BW** | 56 MHz / 40 MHz | 400 MHz / 320 MHz | 56 MHz / 40 MHz | 400 MHz / 320 MHz |
| **Max Sample Rate** | 61.44 MSps | 491.52 MSps | 61.44 MSps | 491.52 MSps |
| **Typical EVM Floor** | ~−38 dB | ~−50 dB | −38 dB | −50 dB |
| **Spectral Mask Span** | Auto-stitched (e.g., 2+ halves for 80 MHz) | Single-shot 20/40/80 MHz; auto-stitched 3+ segments for 160/320 MHz (480–960 MHz span) | Full multi-LO segment simulation | Full 3-segment 960 MHz Wi-Fi 7 simulation |
| **ARB Loop Playback** | Host RAM 4,096-sample chunked DMA (`supports_hw_replay = false`) | Host RAM 4,096-sample chunked DMA (`supports_hw_replay = false`; RFNoC Replay deferred) | Zero-copy `shared_ptr` loopback (`supports_hw_replay = false`) | Zero-copy `shared_ptr` loopback (`supports_hw_replay = false`) |

### Adaptive Segmented Spectrum Stitcher (`SegmentedSpectrumStitcher`)

- **Automatic Planning (`plan_segments`)**: Given total span, target RBW (default 100 kHz), and hardware `usable_flat_bw_hz`, selects a power-of-2 FFT size (`256..32768`, Hann ENBW `rbw_hz = 1.5 * df`, up to 256 segments / 1,048,576 bins) and snaps every segment LO to an exact integer multiple of `df` for exact bin-to-bin alignment.
- **Seamless Stitching Safeguards**:
  1. **Flat-Passband Cropping**: Retains only the central `[keep_start_freq_hz, keep_end_freq_hz]` region of each segment, discarding analog/CIC roll-off edges;
  2. **UHD Digital LO Offset**: Physical UHD captures apply `rx_lo_off_hz` / `tx_lo_off_hz` to shift DC LO spikes outside the active passband;
  3. **Per-Segment RCU Calibration & Outer-Shoulder Auto-Gain (`VSA:MASK:AGAIn`)**: Each segment queries its own 2D calibration entry to prevent stitch-seam steps; outer-shoulder segments (`is_outer_shoulder`) receive up to `+20 dB` extra gain (or `-20 dB` lower ref level), clamped against `calibrated_max_rx_gain_db` to lower the noise floor without saturation;
  4. **Deterministic Welch Averaging**: `HostEngine::capture_stitched_spectrum_with_config()` uses `TriggerSource::Immediate` on every segment and averages 50%-overlapped periodic Hann frames in `compute_segment_psd_dbm()` (short bursts `< fft_size` apply an exact-length Hann window before zero-padding to preserve coherent amplitude accuracy).

---

## 4. High-Concurrency Zero-Copy Data Plane, SIMD & Multi-DUT Engine

### 4.1 Core Lock-Free & Concurrency Primitives (`astrolabe_core`)

1. **64-Byte Aligned Slab Pool (`AlignedSlabPool<T>`)**: Compile-time `std::is_trivially_copyable_v<T>` check with RAII `Lease`; backs `HostEngine::ddc_slab_pool_` (8 slabs × 262,144 `ComplexF`) for zero-malloc Multi-DUT DDC processing.
2. **Lock-Free SPSC Ring (`SpscRingBuffer<T>`) & Bounded Multi-Burst Pipeline**: `astrolabe_core` provides a power-of-2, 64-byte padded `SpscRingBuffer<T>` lock-free queue primitive; in `HostEngine::run_multi_burst_measurement()`, `VSA:COUNt` (2..1024) captures are pipelined with parallel `ThreadPool` demodulation under a bounded `std::counting_semaphore<1024>` backpressure gate (`clamp(worker_count * 2, 2, 1024)` permits) and physical quantity-aware aggregation (`LinearDbm`, `LinearRatioDb`, `RmsPct`, `MaxPeak`, `MinMargin`, `Discrete`, `ArithMean`).
3. **Deterministic Worker Pool (`ThreadPool`)**: Mutex + `std::condition_variable` + shared task queue (default `max(2, hardware_concurrency())` threads) with deterministic `shutdown_and_join()`. Declared **last** in `HostEngine` so workers always join before `ddc_slab_pool_`, `standards_`, `cal_store_`, or `device_` are destroyed.
4. **Cross-Platform Epoch-RCU (`AtomicSnapshot<T>`)**: 128 cache-line-aligned `ReaderSlot`s plus a lock-free append-only `OverflowSlot` list for >128 concurrent/nested readers, with deterministic lock-free reclamation outside locks.
5. **Opt-In 24-Hour Async Logger (`AsyncLogger`)**: OFF by default (~0.3 ns relaxed atomic check), toggled live via SCPI or Web Console; bounded 8,192-entry queue, UTC 24-hour file rotation (`astrolabe_YYYY-MM-DD.log`), and 14-file retention cap.

### 4.2 Native SIMD & Multi-Backend FFT (`astrolabe_dsp`)

- **Cross-Platform SIMD (`src/dsp/simd_ops.cpp`, `fir_filter.cpp`)**: Compile-time selection of **ARM64-NEON**, **x86-AVX2**, or **Scalar-C++23**:
  - `apply_rx_linear_cal_inplace()`: Single-pass fused DC subtraction + 2×2 IQ/gain scaling matrix;
  - `compute_power_stats_mw()`: Chunked (`1024`-sample) vectorized mean and peak power;
  - `apply_real_window()` & `convolve_same_real_fir()`: Vectorized real windowing and linear FIR convolution;
  - `frequency_shift_inplace()`: 256-sample block-reanchored NCO shift (`< 1e-14 rad` phase drift on long bursts).
- **Multi-Backend FFT & Frequency Estimator (`src/dsp/fft.cpp`, `fft_freq_estimator.cpp`)**:
  - Default **`FFTW3-Single-SIMD`** (`GlobalFftwPlanRegistry` pre-warms sizes 64..8192 + `thread_local` plan mirrors and aligned scratch buffers executing `fftwf_execute_dft` lock-free);
  - Automatic fallback to Apple Accelerate **`vDSP`** (pre-warmed `log2n` 6..13) on macOS or **`Native-Radix2-Bluestein`** (arbitrary lengths) on Linux/Windows;
  - `estimate_cw_frequency_hz()` combines windowed FFT peak interpolation with unwrapped-phase linear regression for sub-Hz CW accuracy.

### 4.3 Multi-DUT Scheduling & Hardware Arbitration (`astrolabe_engine`)

- **RX Channel & LO Arbiter (`capture_burst_arbitrated`)**: Permits concurrent RX across non-conflicting channels/daughterboards while transparently serializing captures sharing a physical channel or 2-channel LO/clock bank (`req_ch / 2 == act_ch / 2`) with differing frequency, rate, or bandwidth.
- **`RF_BURST` Trigger & Capture Visuals**: Extends acquisition duration (up to 2× requested, capped at 50 ms for short bursts / 64M samples), detects burst onset via 16-sample sliding power against `trigger_level_dbm`, slices with 16-sample pre-guard; `attach_capture_visuals()` attaches a 1,024-bucket peak-preserving `TimeDomainEnvelope` (~12 KB) plus lightweight Welch PSD fallback for Web visualization.
- **Shared-LO Polyphase DDC (`host_engine_multidut.cpp`)**: `build_schedule_plan()` verifies disjoint channels, uniform sample rate & gain mode, ≤64M wideband samples, `decim <= 256`, and total frequency span within `usable_flat_bw_hz`; compatible stations run a single wideband multi-channel capture followed by parallel NCO shift + Blackman-sinc FIR decimation and demodulation, while wider spans safely serialize.
- **Strict Lock Hierarchy & Per-Channel TX Ownership**: `{tx_op_mu_, cal_op_mu_} -> state_mu_`. Waveform synthesis executes outside `tx_op_mu_` so urgent `VSG:PLAY:STAT OFF` / `stop_tx_channels()` never waits on DSP generation. `HostEngine` tracks per-channel TX ownership & launch sequence snapshots (`GlobalTxOwnershipSnapshot`, `TxStopEpochs`, `stop_tx_channels_if_owned()`), pairing with `ScpiRouter`'s atomic TX/CW ownership & parked-channel recovery so overlapping `VSG:PLAY`, `CAL:VSG:CW`, and `INST<n>` channels never collide or leave stale hardware state.

---

## 5. Implemented Wireless Standards & C-ABI Plugin System

All built-in standards and the sample external plugin are fully implemented and loopback-verified (for first-principles Wi-Fi, Bluetooth, 3GPP LTE & 5G NR demodulation theory, interactive labs, citations, and function-by-function C++23 walkthroughs, see [`docs/theory/demodulation_theory_en.html`](../theory/demodulation_theory_en.html)):

- **GPRF (`astrolabe_std_gprf`)**: RMS/Peak power, PAPR, gated/burst power (`mode=GATED|BURST`, `gate_dbm`), FFT-integrated channel power (`chan_bw_hz`), sub-Hz CW frequency error, and unit-RMS CW / dual-tone / 3–64 multi-tone (Newman low-PAPR phase) synthesis.
- **Bluetooth (`astrolabe_std_bt`, 7 modular files)**: BR (1M GFSK), EDR 2M ($\pi/4$-DQPSK), EDR 3M (8DPSK), BLE 1M, BLE 2M, and BLE Coded (S=2 & S=8); Catmull-Rom cubic fractional sample-rate resampling (15.36/30.72/61.44 MSps → exact integer SPS), 12 μs internal gap tolerance for EDR 5 μs guard, Welch power density / 20 dB BW / ENBW-corrected ACP, $\Delta f_1/\Delta f_2$, balanced-preamble ICFT, Gaussian ISI-subtracted drift & drift rate, BLE Coded 8-state Viterbi CI decode, and EDR relative power, $\omega_i/\omega_0$, and RMS/Peak/99% DEVM.
- **Wi-Fi 11b/a/g/n/ac/ax/be (`astrolabe_std_wifi`, 27 modular files)**:
  - **802.11b**: 1/2 Mbps Barker-11 DSSS and 5.5/11 Mbps CCK TX/RX (RRC $\alpha=0.35$, block-capped Viterbi-Viterbi 4th-power CFO & phase lock, chip EVM/phase error, 11b SEM);
  - **802.11a/g/n/ac/ax/be Unified OFDM**: 20–320 MHz (up to 4096-pt FFT), up to 4×4 coherent MIMO, BPSK through **4096-QAM (MCS 13)**, Partial-RU OFDMA (26–996 tones) & HE TB, blind format detection (`L-SIG`, `HT-SIG`, `VHT-SIG-A/B`, `HE-SIG-A/B`, `U-SIG` + `EHT-SIG`), 1×/2×/4× LTF P-matrix channel estimation with polar linear-phase interpolation, regularized ZF/MMSE equalization, pilot CPE/SCO & clock ppm tracking, punctured BCC Viterbi + all 12 IEEE Annex F 648/1296/1944 QC-LDPC Layered Normalized Min-Sum BP + HE/EHT LDPC tone mapping, A-MPDU FCS-32 verification, LO leakage, flatness, and single-shot or stitched SEM.
- **3GPP LTE (`astrolabe_std_lte` + `astrolabe_std_3gpp_common`, 12 + 13 modular files)**: FDD & TDD across 1.4, 3, 5, 10, 15, and 20 MHz (15 kHz SCS) plus Intra-band Contiguous 2CC Carrier Aggregation (~40 MHz), 1×1 SISO; full Uplink `PUSCH` (DFT-s-OFDM up to 256-QAM + multiplexed UCI), `PUCCH` (Formats 1/1a/1b/2/2a/2b/3/4/5), `PRACH` (Formats 0..4), and `SRS` analysis + TX synthesis, alongside Downlink RMC (`R.4..R.9`, `DL_RMC_10M/20M`) and `E-TM 1.1..3.3` synthesis; two-way TBCC Viterbi + 8-state Max-Log-MAP QPP Turbo CRC-24A BLER, 3GPP TS 36.101 Annex F High/Low Dual-Window EVM, IQ origin offset, partial-RB in-band emissions, 99% OBW, ACLR, TDD ON/OFF mask, and stitched SEM (`LTE:MASK:STIT?`).
- **5G NR FR1 (`astrolabe_std_nr` + `astrolabe_std_3gpp_common`, 12 + 13 modular files)**: FDD & TDD across 5–100 MHz (`SCS = 15 / 30 / 60 kHz`, including RedCap) plus Intra-band Contiguous 2CC Carrier Aggregation (up to 200 MHz), 1×1 SISO; full Uplink `PUSCH` (CP-OFDM & DFT-s-OFDM $\pi/2$-BPSK..256-QAM + multiplexed UCI), `PUCCH` (Formats 0..4), `PRACH` (`0..3`, `A1..C2`), and `SRS` (Comb-2/4) analysis + TX synthesis, alongside Downlink RMC and `NR-FR1-TM1.1..3.3` synthesis; two-way CA-SCL Polar + BG1/BG2 Layered Normalized Min-Sum QC-LDPC BLER, 3GPP TS 38.521-1 Annex F High/Low Dual-Window EVM, UTRA/NR ACLR, TDD ON/OFF mask, and stitched SEM (`NR5G:MASK:STIT?`). Non-30.72M sample rates route automatically through `dsp::RationalResampler`.
- **External C-ABI Plugins (`astrolabe_plugin` + `plugins/sample_zigbee`)**: Runtime loading of `.dylib`/`.so`/`.dll` libraries via `--plugins-dir` over versioned `include/astrolabe/plugin/plugin_abi.h` (`ASTROLABE_PLUGIN_ABI_VERSION == 1u`). Reference plugin `libastrolabe_plugin_zigbee` is **pure C11 with zero C++ runtime dependencies**, implementing IEEE 802.15.4 O-QPSK DSSS power, lag-1 CW / SHR-despread frequency error, and 1000-chip O-QPSK EVM (`ZIGB:*`).

---

## 6. Embedded Offline Web Console (`astrolabe_web` + `web/`)

`astrolabe-host` embeds a lightweight HTTP/1.1 + SSE Web Console (default `:8080`, disable with `--web-port 0`) built for offline lab bring-up, calibration, and real-time visualization with **zero internet, Node.js, or Python build dependencies**:

- **Pure-CMake Asset Embedding**: `cmake/EmbedWebAssets.cmake` stitches `index.html` + 5 HTML view partials (`web/partials/*.html`) and compiles all 12 static UI assets (`index.html`, `base.css`, `app.css`, `i18n.js`, `std_tables.js`, `std_builder.js`, `api.js`, `views.js`, `plots.js`, `cellular_plots.js`, `controls.js`, `app.js` — 17 source files total) into C++ byte arrays linked into the binary; `--web-root <dir>` supports live UI iteration with canonical path validation (blocks `..`/symlink escapes, 16 MiB cap).
- **Five Views**: Overview, Results & Signal Analysis (interactive Spectrum/Time-Envelope/Constellation canvas + CSV export), Instrument Control, Calibration & Fixtures, and Diagnostics (Logs & SCPI Terminal), featuring bilingual ZH/EN switching, Light/Dark themes, and `GLOBAL` / `INST<n>` station selection.
- **Zero Hot-Path Blocking & Compact Binary Traces (`trace_encoder.cpp`)**:
  - Runs on an isolated `ManagedTcpListener` pool (default 32 max clients, 32 KiB header cap, 2 MiB body cap, 15 s request deadline) reading immutable `InstStateSnapshot` and `shared_ptr<const MeasurementResult>`;
  - Live updates stream over `GET /api/v1/events` (SSE, bounded to `max(4, max_clients/2)` streams, 10 s heartbeats, clean wakeup on `stop()`);
  - High-density plot traces stream as little-endian binary payloads:
    - **`ASPC` v1** (40B header + `float32 min/max`): Peak-preserving Min/Max decimated spectrum (32–4096 bins) with server-side `start_hz`/`stop_hz` zoom slicing;
    - **`ATDM` v1** (48B header + `float32 min/avg/max`): Peak-preserving time-domain IQ envelope (16–2048 buckets) with trigger, ADC full-scale, and saturation metadata;
    - **`ACNS` v1** (32B header + payload): Mode `0` stratified `(I, Q)` scatter (64–8192 pts); Mode `1` sparse 2D persistence density histogram (64²–256² grid).
- **Read-Only Default & Security Hardening**:
  - Mutating REST APIs return `403 CONTROL_LOCKED` unless `X-Astrolabe-Control: unlock` is sent; when `--web-token <secret>` is configured, constant-time `X-Astrolabe-Token` verification is also enforced;
  - Locked-mode Web SCPI terminal (`POST /api/v1/scpi`) executes strictly read-only queries via `ScpiRouter::execute_read_only_line()` without mutating or popping the live ATE `SYST:ERR?` queue;
  - Loopback binds (`127.0.0.1` / `localhost` / `::1`) enforce loopback `Host` headers against DNS-rebinding; mutating requests block `Sec-Fetch-Site: cross-site`, `Origin: null`, or cross-origin `Origin`; `POST /api/v1/rf/emergency-stop` provides immediate global RF mute.

---

## 7. Executables, CLI Flags & SCPI-1999 / HiSLIP 1.1 Reference

### 7.1 CLI Executables

- **`astrolabe-host`**: `--bind <ip>` (default `127.0.0.1`), `--port <port>` (Raw TCP default `5025`), `--inst-ports <list>` (e.g., `5101,5102` or MIMO `5101:0+1,5102:2+3`), `--inst-base-port <p>` (auto-binds `INST1..INST<N>`), `--hislip-port <port>` (default `4880`), `--web-port <port>` (default `8080`), `--web-token <secret>`, `--web-root <dir>`, `--device <virtual:x410|virtual:b200|uhd:...>`, `--cal-db <path>` (default `./astrolabe_cal.db`), `--plugins-dir <dir>`, `--loopback`.
- **`astrolabe-wavegen`**: `--standard <gprf|bt|wifi|lte|nr5g|plugin>`, `--params "<k=v;...>"`, `--out <stem>`, `--encoding <cf32|fc32|ci16|sc16>`, `--export-raw <path>`, `--import-raw <path>`, `--srate <hz>` (`--sample-rate`), `--plugins-dir <dir>`, `--inspect <path>`.

### 7.2 Transport Hardening & SCPI-1999 Command Summary

`ManagedTcpListener` provides bounded session pools, Slowloris timeouts, `SIGPIPE` immunity, and deterministic teardown across TCP, HiSLIP, and Web servers, while `scpi_numeric.hpp` enforces strict finite SCPI-1999 numeric/unit parsing across all command handlers. **HiSLIP 1.1 (`:4880`)** supports subaddress routing (`hislip0` global; `hislip1` / `INST1` / `hislip0/INST2` routed to isolated `InstContext` instances), exclusive/shared `AsyncLock` arbitration, `RMT-Delivered` / SRQ signaling, and clear-epoch race protection on `AsyncDeviceClear`.

- **System, Standards & Logging**: `*IDN?`, `*CLS`, `*RST` (scoped to station on `INST<n>`), `*OPC?`, `SYSTem:ERRor?`, `SYSTem:INSTance?`, `SYSTem:STD:LIST?`, `HW:STANdards?` (`HW:LIST?` alias returning registered standard prefixes), `HW:CAPabilities?`, `SYSTem:LOG:STATe ON|OFF`, `SYSTem:LOG:LEVel DEBUG|INFO|WARN|ERROR`, `SYSTem:LOG:DIRectory "<path>"`, `SYSTem:LOG:STATus?`, `SYSTem:LOG:ROTate`
- **Fixture Loss & Multi-DUT Routing**: `ROUTe:INSTance?`, `ROUTe:FIXTure [SELect] <id>`, `ROUTe:FIXTure:LIST?`, `ROUTe:FIXTure:CLEar [<id>]`, `ROUTe:<PORTn|VSAn|VSGn>:LOSS:TABLe[?] ...`, `ROUTe:<PORT>:LOSS:ADD`, `ROUTe:<PORT>:LOSS? [<freq_hz>]`, `ROUTe:<PORT>:LOSS:CLEar [ALL]` (explicitly rejects ambiguous `ROUT:RX/TX:LOSS` and `CAL:RX/TX` with `-113`), `ROUTe:INST<n>:BIND <ch>`, `ROUTe:INST<n>:CONF <std>,<freq_hz>[,"<k=v;...>"]`, `ROUTe:INST:LIST?`, `ROUTe:INST:PAR:RUN?`
- **Host Auto-Calibration & Hot Reload**: `CALibration:VSA:LOSS[?] <db|AUTO>`, `CALibration:VSA:LOSS:EFFective?`, `CALibration:VSA:MEASure? <sg_dbm>[,<loss_db>[,<gain_db>]]`, `CALibration:VSA:POINt` / `OFFSet` (optional `[,<ch>]`), `CALibration:VSG:LOSS[?] <db|AUTO>`, `CALibration:VSG:LOSS:EFFective?`, `CALibration:VSG:CW[?] ON|OFF[,<offset_hz>[,<gain_db>]]`, `CALibration:VSG:MEASure? <sa_dbm>[,<loss_db>[,<gain_db>]]`, `CALibration:VSG:POINt` / `OFFSet`, `CALibration:FREQuency:MEASure? [<expected_offset_hz>]`, `CALibration:FREQuency:PPM <ppm>`, `CALibration:IQDC` / `TXIQdc` (optional `[,<ch>]`), `CALibration:CLEar`, `CALibration:COMMit[?]`, `CALibration:ACTivate <ver>`, `CALibration:STATus?`
- **VSA / VSG & SigMF**: `VSA:FREQuency`, `VSA:SRATe`, `VSA:BANDwidth` (`VSA:BW`), `VSA:REFLevel`, `VSA:GAIN [<db>|AUTO]`, `VSA:GAIN:EFFective?`, `VSA:TRIGger:SOURce`, `VSA:TRIGger:LEVel`, `VSA:LOSS` (scalar, `AUTO`, or MIMO per-channel list), `VSA:LOSS:EFFective?`, `VSA:CHANnels`, `VSA:CAPTure:TIME` (`VSA:TIME`), `VSA:CAPTure:COUNt` (`VSA:COUNt`, 1..1024), `VSA:MASK:STITch`, `VSA:MASK:AGAIn`, `VSA:SPECtrum:STITch [<span_hz>[,<rbw_hz>][,loss_db=...]]`, `VSG:FREQuency`, `VSG:POWer`, `VSG:GAIN [<db>|AUTO]`, `VSG:GAIN:EFFective?`, `VSG:CHANnels`, `VSG:LOSS`, `VSG:LOSS:EFFective?`, `VSG:WAVEform:LOAD`, `VSG:WAVEform:GENerate "<path>",<STD>[,<params>]`, `VSG:PLAY:COUNt` (`0` = continuous, `N` = exact packets), `VSG:PLAY:STATe`
- **Standards & `FETCh:` Subtree**: `<STD>:MODE` / `STANdard`, `<STD>:CONFig`, `<STD>:INITiate`, `<STD>:MASK:STITch`, plus declarative hierarchical subtrees via `ScpiParamRule` (e.g., `LTE:CC0:PUSCh:RB`, `NR5G:CC0:PUSCh:MCS`, `NR5G:CA 2CC` across `GPRF`, `BT`, `WIFI`, `LTE`, `NR5G`, `ZIGB`, etc.); `FETCh:SPECtrum:BINary?`, `FETCh:<STD|INSTn>:{PASS?|SUMMary?|ALL?|POWer?|FERRor?|MODulation?|DEVM?|EVM?|PHASe?|MASK?|ACP?|TRACe:CONStellation?|<METRIC_NAME>?}` (binary traces use IEEE 488.2 definite-length blocks `#<d><len><bytes>`).

---

## 8. Build Presets, Verification Suites & Cross-Platform Packaging

- **8 CMake Presets (`CMakePresets.json`)**: `default` (Release + FFTW3 + SIMD), `debug`, `tsan` (ThreadSanitizer), `asan-ubsan` (AddressSanitizer + UBSan), `fallback-fft` (verifies non-FFTW3 `vDSP`/Native FFT fallback), `coverage` (source-based coverage), `uhd-release` (enables Ettus `libuhd`), and `windows-msvc`.
- **28 Automated CTest Suites** (all pass offline against `virtual:b200` / `virtual:x410`):
  - **Unit, Fuzz, Truth-Table, Soak & Mock-UHD (17)**: `unit_core_dsp_cal`, `unit_3gpp_common_and_dsp`, `unit_std_nr`, `unit_std_lte`, `unit_std_wifi`, `unit_std_bt_gprf`, `unit_engine_gmock`, `unit_scpi_hislip`, `unit_waveform_plugin_cal`, `unit_web_codecs`, `unit_concurrency_and_vsg_race`, `unit_web_server`, `unit_fuzz_parsers_codecs`, `unit_fuzz_rf_standards`, `unit_spec_truth_tables`, `unit_soak_memory_and_perf`, and `unit_uhd_hal_mock`;
  - **Loopback (6)**: `loopback_gprf_and_hotcal`, `loopback_bt_and_sigmf`, `loopback_wifi_mimo_and_mask`, `loopback_lte_ul_dl_ca`, `loopback_nr5g_fr1_ca`, `loopback_phase4_wifi7_multidut_plugin`;
  - **Python E2E, Golden Vectors, Fuzzer & Static Gate (5)**: `e2e_scpi_tcp`, `e2e_web_console`, `e2e_golden_vectors`, `e2e_protocol_fuzzer`, and `e2e_static_architecture_gate`.
- **Cross-Platform CPack Packaging (`cmake/AstrolabePackaging.cmake`)**: Separates `Runtime` (executables, sample plugin, docs) and `Development` (`plugin_abi.h`), producing macOS `.pkg` / `.tar.gz`, Linux `.deb` / `.rpm` / `.tar.gz`, and Windows NSIS `.exe` / `.zip`.
