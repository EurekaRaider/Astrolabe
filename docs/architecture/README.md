# Architecture

[Back to README](../../README.md)

`astrolabe-host` runs the full manufacturing RF test stack inside a single low-latency C++23 process, controlled externally over **SCPI-1999** via Raw TCP Socket (`:5025`) or **IVI-6.1 HiSLIP 1.1** (`:4880`). All communication standards operate strictly behind a calibrated baseband contract (`CalibratedIqBurst` in $\sqrt{\text{mW}}$ and unit-RMS `IdealBasebandWaveform`) and a versioned pure-C plugin ABI (`plugin_abi.h`), keeping hardware drivers, hardware-specific calibration math, and the optional GPLv3 Ettus UHD backend completely isolated from pure MIT DSP code.

![Astrolabe architecture](astrolabe-architecture.svg)

[Diagram viewer](astrolabe-architecture.html) · [Chinese detailed design (中文设计文档)](../architecture.md)

## Module map

| Target / Module | Responsibility |
|---|---|
| `astrolabe_core` | Core domain types, 64B cache-line-aligned `AlignedSlabPool`, lock-free `SpscRingBuffer`, `ThreadPool`, cross-platform lock-free Epoch-RCU `AtomicSnapshot<T>`, `StandardRegistry`, `DynamicPluginLoader`, and opt-in 24-hour rotating `AsyncLogger`. |
| `astrolabe_dsp` | Cross-platform SIMD kernels (`ARM64-NEON`, `x86-AVX2`, scalar fallback), pluggable FFT backend (Apple Accelerate `vDSP` on macOS, built-in Radix-2 / Bluestein FFT on Linux/Windows), burst envelope trigger, and `SegmentedSpectrumStitcher`. |
| `astrolabe_cal` | Hardware-extensible Envelope + Payload `SQLite3` WAL persistence (`astrolabe_cal.db`) and reusable `fixture_path_loss` tables; coordinates with `IHardwareCalibrator` to compile immutable snapshots swapped live via `AtomicSnapshot<T>`. |
| `astrolabe_waveform` | Native **SigMF v1.2** codec (`.sigmf-meta` + `.sigmf-data`, `cf32_le` and `ci16_le`) and raw binary IQ import/export. |
| `astrolabe_std_gprf` | Pure-baseband GPRF CW RMS/Peak power, PAPR, sub-Hz CW frequency error, and CW tone generation. |
| `astrolabe_std_bt` | Pure-baseband Bluetooth SIG RF-PHY: BR (1M GFSK), EDR 2M ($\pi/4$-DQPSK), EDR 3M (8DPSK), BLE 1M & 2M demodulation and compliant waveform generation. |
| `astrolabe_std_wifi` | Pure-baseband IEEE 802.11 b/a/g/n/ac/ax/be (DSSS/CCK + unified OFDM up to 320 MHz / 4096-QAM MCS13, Partial Single-RU TB OFDMA, BCC & QC-LDPC, coherent 2×2/4×4 MIMO, and IEEE Spectral Emission Mask). |
| `astrolabe_hal_virtual` | MIT-licensed Virtual USRP simulator (B200 56 MHz SISO and X410 400 MHz 4×4 MIMO profiles), `VirtualHardwareCalibrator`, windowed-sinc DDC decimation, and configurable channel impairments. |
| `astrolabe_hal_uhd` | Opt-in, compile-time isolated Ettus `libuhd` (GPLv3) hardware backend (`-DASTROLABE_ENABLE_UHD=ON|OFF`, `OFF` by default) for physical USRP B200 / X410. |
| `astrolabe_engine` | `HostEngine` orchestrating VSA capture, VSG playback, Hardware × Signal Dynamic Range Guardrails (`-222`), Segmented Spectrum Stitching, Multi-DUT station binding & shared-LO conflict arbitration. |
| `astrolabe_scpi` | SCPI-1999 parser, dynamic command router, IEEE 488.2 FIFO error queue, non-blocking Raw TCP Socket server (`:5025`), and native IVI-6.1 HiSLIP 1.1 server (`:4880`). |
| `astrolabe-host` | Primary headless RF test host executable (`src/app/astrolabe_host/`). |
| `astrolabe-wavegen` | Standalone offline compliant waveform generator and SigMF inspector CLI (`src/app/astrolabe_wavegen/`). |
| `plugins/sample_zigbee` | Zero-C++ pure-C11 dynamic plugin (`libastrolabe_plugin_zigbee`) demonstrating IEEE 802.15.4 O-QPSK demodulation over `plugin_abi.h` v1. |

## Runtime paths

| Path in the diagram | Implementation |
|---|---|
| VISA / ATE client → `astrolabe-host` | [`TcpScpiServer`](../../src/scpi/tcp_scpi_server.cpp) (`:5025`) and [`HiSlipServer`](../../src/scpi/hislip_server.cpp) (`:4880`) feed commands into [`ScpiParser`](../../src/scpi/scpi_parser.cpp) and [`ScpiRouter`](../../src/scpi/scpi_router.cpp). |
| `ScpiRouter` → `HostEngine` → VSA/VSG | [`HostEngine`](../../src/core/host_engine.cpp) runs pre-capture dynamic-range checks, dispatches capture or stitched multi-segment sweeps through `IRfDevice`, validates post-capture ADC clipping/SNR, and invokes registered `IStandardModule` instances. |
| `IRfDevice` + `IHardwareCalibrator` → Standards | Every HAL backend applies its active `ICalibrationSnapshot` (DC, IQ imbalance, gain, PPM, and fixture loss) before emitting a unit-normalized `CalibratedIqBurst` ($\sqrt{\text{mW}}$), so standard modules perform hardware-agnostic math. |
| `CAL:COMMIT` → live zero-restart hot-reload | [`SqliteCalibrationStore`](../../src/cal/sqlite_calibration_store.cpp) commits the new version in WAL mode, the active `IHardwareCalibrator` compiles a fresh immutable snapshot, and [`AtomicSnapshot<T>`](../../include/astrolabe/core/atomic_snapshot.hpp) atomically swaps the pointer with zero hot-path locks. |
| `ROUT:INST:PAR:RUN?` → Multi-DUT arbiter | `HostEngine` evaluates the span across all bound DUT center frequencies against the hardware analog LO window; compatible DUTs execute in parallel on multi-RX hardware, while wider spans safely serialize. |
| `astrolabe-wavegen` ↔ Station storage | Offline CLI synthesizes standard waveforms via pure standard modules and serializes SigMF v1.2 pairs through [`SigMfCodec`](../../src/waveform/sigmf.cpp), which `astrolabe-host` loads via `VSG:WAVEform:LOAD`. |

## Decoupling, ABI, and license boundaries

- **Acyclic CMake DAG.** Pure standards (`astrolabe_std_*`) link **only** `astrolabe_core` and `astrolabe_dsp`; they never include any HAL or calibration headers. Adding a new SDR front-end or a completely new calibration math model requires zero edits to any demodulator or generator.
- **MIT purity vs. GPLv3 UHD isolation.** Default builds compile strictly MIT-licensed code (`ASTROLABE_ENABLE_UHD=OFF`). Enabling `-DASTROLABE_ENABLE_UHD=ON` links the isolated `astrolabe_hal_uhd` backend against Ettus `libuhd`.
- **Versioned pure-C plugin boundary.** External shared libraries loaded via `--plugins-dir` depend only on [`plugin_abi.h`](../../include/astrolabe/plugin/plugin_abi.h), keeping external cellular, IoT, or proprietary standards independent of C++ compiler ABI and host rebuilds.
- **Zero-overhead opt-in logging.** [`AsyncLogger`](../../include/astrolabe/core/async_logger.hpp) defaults to `OFF` (one relaxed atomic load on the hot path), toggles dynamically via `SYSTem:LOG:STATe ON|OFF`, and rotates strictly every 24 hours on UTC day boundaries.
