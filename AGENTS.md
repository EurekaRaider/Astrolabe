# Astrolabe

Cross-platform **C++23** SDR manufacturing RF test host (non-signaling VSA/VSG) built for Ettus USRP (B200 / X410) and extensible SDR front-ends, controlled via **SCPI-1999** (Raw TCP `:5025`, optional per-INST ports, and IVI-6.1 **HiSLIP 1.1** `:4880`). Zero GNU Radio dependency; licensed under **GPL-3.0-or-later** (enables direct `libfftw3f` and optional `libuhd` linkage).

## Build, Test, and Verification Commands

Run all commands from the repository root (requires C++23 compiler, CMake 3.25+, Ninja, SQLite3; optional `libfftw3f` falls back automatically to Apple `vDSP` / native FFT; Windows uses `--preset windows-msvc`):

```bash
# Default Release build & full CTest suite (Virtual USRP, no hardware needed)
cmake --preset default
cmake --build --preset default
ctest --preset default --output-on-failure

# Debug build
cmake --preset debug && cmake --build --preset debug && ctest --preset debug --output-on-failure

# ThreadSanitizer race check (REQUIRED for threading, socket, VSG, logger, or calibration concurrency changes)
cmake --preset tsan && cmake --build --preset tsan && ctest --preset tsan --output-on-failure

# AddressSanitizer + UndefinedBehaviorSanitizer, LLVM coverage & non-FFTW3 platform FFT fallback
cmake --preset asan-ubsan && cmake --build --preset asan-ubsan && ctest --preset asan-ubsan --output-on-failure
cmake --preset coverage && cmake --build --preset coverage && ctest --preset coverage --output-on-failure
cmake --preset fallback-fft && cmake --build --preset fallback-fft && ctest --preset fallback-fft --output-on-failure

# Standalone live E2E verification (also executed automatically inside CTest)
python3 tests/e2e/test_scpi_tcp.py \
  ./build/default/astrolabe-host \
  ./build/default/astrolabe-wavegen \
  ./build/default/plugins
python3 tests/e2e/test_web_console.py \
  ./build/default/astrolabe-host \
  ./build/default/plugins

# Optional physical Ettus UHD hardware backend (requires libuhd 4.0+)
cmake --preset uhd-release && cmake --build --preset uhd-release

# Platform installer packaging (.pkg / .deb / .rpm / NSIS .exe)
cpack --config build/default/CPackConfig.cmake -B build/packages
```

## Architecture & Strict Dependency DAG

`CMakeLists.txt` enforces an acyclic target graph. **Never break these boundaries:**

- `astrolabe_core`: Pure C++23 domain types, `AlignedSlabPool`, `SpscRingBuffer`, `ThreadPool`, lock-free Epoch-RCU `AtomicSnapshot<T>`, `AsyncLogger`, string utilities.
- `astrolabe_plugin` → `astrolabe_core` (+ `dl`): `IStandardModule`, `ScpiParamRule`, `StandardRegistry`, C-ABI plugin loader.
- `astrolabe_dsp` → `astrolabe_core`: SIMD kernels (NEON/AVX2/scalar), FIR, `RationalResampler`, FFTW3/vDSP/native FFT, `SegmentedSpectrumStitcher`.
- `astrolabe_cal` → `astrolabe_core` (+ SQLite3): WAL-mode calibration DB (`astrolabe_cal.db`) and fixture path-loss store.
- `astrolabe_waveform` → `astrolabe_core`: SigMF v1.2 (`cf32_le` / `ci16_le`) and raw IQ codec.
- `astrolabe_std_3gpp_common` → **ONLY** `astrolabe_core` + `astrolabe_dsp`.
- `astrolabe_std_gprf`, `astrolabe_std_bt`, `astrolabe_std_wifi` → **ONLY** `astrolabe_core` + `astrolabe_plugin` + `astrolabe_dsp`; `astrolabe_std_lte`, `astrolabe_std_nr` → **ONLY** `astrolabe_core` + `astrolabe_plugin` + `astrolabe_dsp` + `astrolabe_std_3gpp_common`.
  - **Zero HAL or calibration coupling**: Never include `hal/` or `cal/` headers in any standard module.
- `astrolabe_hal_common` → **ONLY** `astrolabe_core` + `astrolabe_dsp` (shared 2D/per-band `LinearCalibrationSnapshot`, `LinearHardwareCalibrator`, and VSA/VSG HAL guardrails).
- `astrolabe_hal_virtual`, `astrolabe_hal_uhd` → **ONLY** `astrolabe_hal_common` (`astrolabe_core` + `astrolabe_dsp`).
  - **Zero standard, SCPI, or dynamic-loader coupling** in HAL backends.
- `astrolabe_engine` → `core`, `plugin`, `dsp`, `cal`, `waveform` (zero concrete HAL or concrete standard dependencies).
- `astrolabe_scpi` → `astrolabe_engine`: SCPI-1999 parser/router, Raw TCP server, HiSLIP 1.1 server.
- `astrolabe_web` → `astrolabe_scpi` (+ `core`, `dsp`): Embedded offline HTTP/1.1 + SSE + binary trace (`ASPC`/`ATDM`/`ACNS`) Web Console (`:8080`).
- `astrolabe-host` / `astrolabe-wavegen`: Composition executables (`src/app/astrolabe_host/`, `src/app/astrolabe_wavegen/`).
- `plugins/sample_zigbee` (`astrolabe_plugin_zigbee`): **Pure C11**, zero C++ runtime dependencies; depends only on `include/astrolabe/plugin/plugin_abi.h` (`ASTROLABE_PLUGIN_ABI_VERSION == 1u`).

### Sacred Baseband Contract

- **RX (`CalibratedIqBurst`)**: Channel-major contiguous `ComplexF` samples expressed in **`sqrt(mW)`** at the DUT reference plane (`mean(|x|^2)` = mW; `10 * log10(mean(|x|^2))` = dBm), already compensated for DC offset, IQ imbalance, gain, fixture path loss, and frequency PPM.
- **TX (`IdealBasebandWaveform`)**: Unit-RMS ideal baseband IQ produced by standard generators; HAL applies hardware scaling and TX calibration.

## Repository Layout

- `include/astrolabe/<module>/`: Public `#pragma once` headers (`core`, `cal`, `dsp`, `engine`, `hal`, `plugin`, `scpi`, `standards`, `waveform`, `web`).
  - Canonical `HostEngine` header is `include/astrolabe/engine/host_engine.hpp` (`include/astrolabe/core/host_engine.hpp` is a compatibility forwarding header).
- `src/<module>/` & `web/`: Matching implementations (including embedded offline Web Console assets in `web/`), plus `src/app/astrolabe_host/` and `src/app/astrolabe_wavegen/`.
- `plugins/sample_zigbee/`: Reference pure-C11 external plugin.
- `tests/unit/`, `tests/loopback/`, `tests/e2e/`: 28 CTest suites — 23 GoogleTest/GMock C++ unit/loopback/fuzz/soak/truth-table/mock-UHD suites (`unit_core_dsp_cal`, `unit_3gpp_common_and_dsp`, `unit_std_{nr,lte,wifi,bt_gprf}`, `unit_engine_gmock`, `unit_scpi_hislip`, `unit_waveform_plugin_cal`, `unit_web_codecs`, `unit_concurrency_and_vsg_race`, `unit_web_server`, `unit_fuzz_{parsers_codecs,rf_standards}`, `unit_spec_truth_tables`, `unit_soak_memory_and_perf`, `unit_uhd_hal_mock`, plus 6 loopback suites) and 5 Python suites (`e2e_scpi_tcp`, `e2e_web_console`, `e2e_golden_vectors`, `e2e_protocol_fuzzer`, `e2e_static_architecture_gate`).
- `cmake/`: Compiler options (`AstrolabeCompilerOptions.cmake`), CTest suite definitions (`AstrolabeTests.cmake`), CPack packaging (`AstrolabePackaging.cmake`), GoogleTest v1.15.2 integration (`AstrolabeGTest.cmake`), and offline Web asset embedding (`EmbedWebAssets.cmake`).

## Code Style, Modularity & Size Guardrails

- **Language & warnings**: C++23 with `CMAKE_CXX_EXTENSIONS OFF`. Keep builds warning-free under `-Wall -Wextra -Wpedantic` (GCC/Clang) and `/W4 /permissive- /Zc:__cplusplus /utf-8` (MSVC).
- **Error handling**: Use `astrolabe::Result<T>` (`std::expected<T, Error>`) and `make_error(ErrorCode::..., msg)` rather than exceptions for operational/protocol/RF errors. Mark pure getters and `Result<T>` APIs `[[nodiscard]]`. Validate inputs at boundaries and never silently swallow errors.
- **Naming & comments**: Namespace `astrolabe`; `snake_case` files, functions, and variables with explicit physical units (`_hz`, `_dbm`, `_db`, `_ms`, `_ns`); `PascalCase` types with `I`-prefixed abstract interfaces (`IRfDevice`, `IStandardModule`, `ICalibrationSnapshot`); trailing underscore `member_` for private fields. Comments explain *why* (invariants, RF/math trade-offs, subtle edge cases, `TODO(owner/issue):`), never *what*.
- **Core engineering discipline (Google-inspired)**:
  - Optimize for the reader (boring, obvious code over clever tricks); solve today's problem cleanly (YAGNI—no speculative abstractions or dead knobs).
  - Keep changes small and focused on one logical task; do not mix unrelated refactors or formatting churn into feature/bugfix diffs.
  - Ship deterministic unit/loopback tests with every behavior change, asserting observable RF/protocol behavior rather than brittle internals.
- **High cohesion & low coupling**:
  - Give each module/file one clear responsibility and keep co-changing code together. Lower layers must never depend on upper layers.
  - Keep helpers `private`, in anonymous namespaces, or in `*_internal.hpp`; expose minimal narrow public interfaces. Prefer composition over deep inheritance; forbid circular dependencies and unused/transitive includes (Include What You Use).
- **Function & file size guardrails**:
  - **Functions (~40-line soft limit)**: Keep functions short, single-purpose, and flat (early returns; nesting <= 3 levels). Split cohesive helpers above ~40 lines unless splitting hurts clarity.
  - **Source files (~500-line soft limit)**: Avoid "god files". Split growing files along natural domain boundaries (following existing splits like `wifi_ofdm_{sync,tx,rx}.cpp`, `bt_{framing,tx,rx_gfsk,rx_edr}.cpp`, `host_engine_multidut{,_plan,_ddc}.cpp`) without over-fragmenting into trivial tiny files.

## Concurrency, Lifecycle & Runtime Invariants

- **Simplify first**: Prefer immutability, single-thread ownership, or lock-free queues (`SpscRingBuffer`) over shared mutable state.
- **Explicit synchronization & safe locking**: Document what guards every shared mutable field (mutex, atomic ordering, or owning thread). Keep critical sections minimal; **never** hold locks on the DSP hot path or across blocking I/O, socket ops, hardware calls, sleeps, or external callbacks; enforce consistent lock ordering.
- **Lock-free hot-calibration**: Live `CAL:COMMIT` updates compile an immutable `ICalibrationSnapshot` and swap via lock-free Epoch-RCU `AtomicSnapshot<T>`.
- **Deterministic lifecycle & teardown**: All socket sessions, worker pools, logger threads, and VSG playback loops must stop and join cleanly before shared resources are destroyed so `VSG:PLAY:STAT OFF` and HiSLIP `AsyncDeviceClear` halt RF output immediately without data races or use-after-free.
- **Dynamic race verification**: Run `--preset tsan` whenever concurrency, socket, VSG, logger, or calibration code changes—do not rely on unit tests alone.
- **Runtime defaults & repo hygiene**:
  - `AsyncLogger` stays **off by default** and is toggled via SCPI (`SYST:LOG:STAT ON`); do not auto-enable file logging on startup.
  - Keep `ASTROLABE_ENABLE_UHD=OFF` by default; every core/DSP/standard/SCPI change must pass offline against `virtual:b200` / `virtual:x410`.
  - Never commit runtime artifacts: `build/`, `*.db*`, `*.log`, `logs/`, `*.sigmf-*`, and `compile_commands.json` are gitignored.

## Code Review Protocol (Google `eng-practices`)

- **Core bar — Progress over perfection**: Approve changes that clearly improve overall codebase health; do not block solely over personal preference.
- **Review checklist (in priority order)**:
  1. **Design & Boundaries**: CMake DAG integrity, Sacred Baseband Contract, C-ABI `v1` compatibility, and cohesion/coupling/size guardrails.
  2. **Functionality & Concurrency**: RF/math/protocol edge cases, plus strict audit for data races, TOCTOU bugs, deadlocks, resource leaks, unsafe teardown, and security flaws.
  3. **Complexity**: Can a teammate understand and safely modify this quickly?
  4. **Tests**: Deterministic unit/loopback/E2E coverage (plus TSan pass for concurrency edits) that fails when behavior regresses.
  5. **Naming & Comments**: Clear names with units; comments explain *why*.
  6. **Style**: Warning-clean C++23 matching repo conventions.
- **Severity labels (use on every review finding)**:
  - `[Blocker]`: Bugs, broken DAG/Baseband/ABI contracts, security issues, or **any** potential data race / deadlock / unsafe teardown. Must fix.
  - `[Suggestion]`: Better readability, modularity, or test coverage. Worth discussing.
  - `[Nit]`: Minor polish or style preference. Optional; never blocks approval.
- **Etiquette**: Critique the **code**, never the author; back opinions with invariants, facts, or trade-offs and offer concrete alternatives.

## Deeper Documentation

- `docs/architecture/README.md` — CMake target map, runtime paths, and ABI/license boundaries.
- `docs/architecture/architecture_en.md` / `docs/architecture/architecture_zh.md` — Detailed design specifications (English & Chinese), 2D calibration, stitcher rules, Web Console, and SCPI reference.
- `docs/theory/demodulation_theory_{en,zh}.html` — Illustrated first-principles Wi-Fi, Bluetooth, 3GPP LTE & 5G NR (FR1) demodulation theory, interactive labs, citations, and C++23 code walkthroughs.
- `docs/user-guide/scpi_manual_{en,zh}.html` — Bilingual interactive SCPI-1999 & HiSLIP 1.1 command reference, standard parameters, recipes, and error codes.
- `include/astrolabe/plugin/plugin_abi.h` — Versioned C-ABI contract (`v1`) for external standard plugins.
