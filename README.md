<div align="center">

<img src="assets/brand/astrolabe-icon.svg" width="96" alt="Astrolabe" />

# Astrolabe

### Cross-platform SDR manufacturing RF test host

Native C++23 DSP · Zero GNU Radio · Atomic Hot-Calibration · SCPI-1999 &amp; HiSLIP 1.1

<p>
  <a href="#-quick-start"><img alt="C++23" src="assets/brand/badges/cpp23.svg" /></a>
  <a href="#-quick-start"><img alt="CMake 3.25+" src="assets/brand/badges/cmake.svg" /></a>
  <a href="#-connect-a-visa-or-scpi-client"><img alt="VISA: SCPI · HiSLIP 1.1" src="assets/brand/badges/visa.svg" /></a>
  <a href="#-platforms-and-packaging"><img alt="Windows · Linux · macOS" src="assets/brand/badges/platforms.svg" /></a>
  <a href="LICENSE"><img alt="MIT License" src="assets/brand/badges/license.svg" /></a>
</p>

<a href="#-quick-start"><b>Quick start</b></a> &nbsp;·&nbsp;
<a href="#-capabilities"><b>Capabilities</b></a> &nbsp;·&nbsp;
<a href="#-standards-and-benchmarks"><b>Standards</b></a> &nbsp;·&nbsp;
<a href="#-architecture"><b>Architecture</b></a> &nbsp;·&nbsp;
<a href="#-connect-a-visa-or-scpi-client"><b>SCPI &amp; VISA</b></a> &nbsp;·&nbsp;
<a href="#-platforms-and-packaging"><b>Platforms</b></a> &nbsp;·&nbsp;
<a href="#-documentation"><b>Docs</b></a>

</div>

<br />

**Astrolabe** is a high-performance, cross-platform **C++23 SDR manufacturing RF test host** built for Ettus USRP (**B200 / X410**) and extensible SDR front-ends. It turns general-purpose SDR hardware into a non-signaling factory VSA/VSG instrument controlled externally over **SCPI-1999** (Raw TCP Socket and **IVI-6.1 HiSLIP 1.1**), with a built-in Virtual USRP simulator for offline development and CI. Every synchronization, equalization, spectral analysis, demodulation, and waveform-synthesis pipeline is implemented natively in C++23 with **zero GNU Radio dependency**.

## ✨ Capabilities

<table>
  <tr>
    <td width="50%" valign="top">
      <h4>📡 Native C++23 DSP (zero GNU Radio)</h4>
      Built from scratch with 64-byte aligned zero-copy slab pools, lock-free SPSC queues, cross-platform SIMD (ARM64 NEON / x86 AVX2), and pluggable FFT backends (Apple Accelerate <code>vDSP</code> and Radix-2/Bluestein).
    </td>
    <td width="50%" valign="top">
      <h4>⚡ Zero-restart atomic calibration</h4>
      Hardware-extensible Envelope + Payload calibration and fixture path-loss tables live in SQLite3 WAL (<code>astrolabe_cal.db</code>). <code>CAL:COMMIT</code> compiles an immutable snapshot and swaps it live via lock-free Epoch-RCU (<code>AtomicSnapshot&lt;T&gt;</code>).
    </td>
  </tr>
  <tr>
    <td valign="top">
      <h4>🧩 Low coupling &amp; C-ABI plugins</h4>
      Hardware drivers and calibration math sit strictly behind a unit-normalized baseband contract (<code>CalibratedIqBurst</code> in √mW and <code>IdealBasebandWaveform</code>). External <code>.dylib</code>/<code>.so</code>/<code>.dll</code> standards plug in over <code>plugin_abi.h</code> v1 with no host rebuild.
    </td>
    <td valign="top">
      <h4>📐 Adaptive segmented spectrum stitching</h4>
      <code>SegmentedSpectrumStitcher</code> automatically splits wideband Spectral Emission Mask sweeps into 2 overlapping halves (56 MHz B200 measuring 80 MHz) or <i>N</i> segments (960 MHz 3-segment Wi-Fi 7 mask on X410) with per-segment calibration and RBW bin alignment.
    </td>
  </tr>
  <tr>
    <td valign="top">
      <h4>🛡️ Dynamic range guard &amp; 24h logger</h4>
      Combines hardware limits with signal PAPR, bandwidth, and EVM requirements to surface IEEE 488.2 <code>-222</code> errors on overload or underload. An async logger stays off by default, toggles live via SCPI, and rotates strictly every 24 hours.
    </td>
    <td valign="top">
      <h4>🔌 VISA control &amp; Multi-DUT scheduling</h4>
      Speaks SCPI-1999 over Raw TCP Socket (<code>:5025</code>) and native IVI-6.1 HiSLIP 1.1 (<code>:4880</code>, zero SunRPC). Bind up to 4 stations (<code>ROUT:INST&lt;n&gt;</code>) with automatic analog LO window conflict arbitration.
    </td>
  </tr>
</table>

> [!TIP]
> You can generate compliant SigMF v1.2 waveforms offline with `astrolabe-wavegen` and run full closed-loop tests on macOS, Linux, or Windows using the built-in `--device virtual:b200` or `virtual:x410` simulator with no physical RF hardware attached.

## 🚀 Quick start

### Build and test from source

You need a C++23 compiler (**Apple Clang 17+**, **GCC 13+**, **Clang 17+**, or **MSVC 2022 19.36+**), **CMake 3.25+**, **Ninja**, and **SQLite3** development headers (pre-installed on macOS; `libsqlite3-dev` on Debian/Ubuntu; `sqlite3` via `vcpkg` on Windows). Run these from the repository root:

```bash
cmake --preset default
cmake --build --preset default
ctest --preset default --output-on-failure
```

> [!NOTE]
> Default builds keep the binary strictly **MIT-licensed** (`-DASTROLABE_ENABLE_UHD=OFF`). To enable physical Ettus USRP B200 / X410 hardware via the isolated `astrolabe_hal_uhd` backend (Ettus `libuhd`, GPLv3), configure with `-DASTROLABE_ENABLE_UHD=ON`:
> ```bash
> cmake -B build-uhd -G Ninja -DCMAKE_BUILD_TYPE=Release -DASTROLABE_ENABLE_UHD=ON
> cmake --build build-uhd
> ```

### Run the headless host and waveform CLI

```bash
# Start astrolabe-host with simulated X410, HiSLIP 1.1, TCP SCPI, and external C-ABI plugins
./build/default/astrolabe-host \
  --port 5025 \
  --hislip-port 4880 \
  --device virtual:x410 \
  --cal-db ./astrolabe_cal.db \
  --plugins-dir ./build/default/plugins

# Synthesize and inspect a compliant Wi-Fi 7 320 MHz 4096-QAM SigMF v1.2 waveform offline
./build/default/astrolabe-wavegen --standard wifi \
  --params "std=11be;bw=320;mcs=13;nss=1;srate=320e6" \
  --out ./waveforms/wifi7_320m_mcs13
./build/default/astrolabe-wavegen --inspect ./waveforms/wifi7_320m_mcs13
```

## 📡 Standards and benchmarks

All built-in standards and the sample external C11 plugin operate purely on calibrated baseband IQ and ship with matching TX waveform synthesis. Latencies below are measured on **Apple Silicon** (`ARM64-NEON` + Apple Accelerate `vDSP`, single capture loopback).

| Standard | Modes &amp; modulation | Key measurements | Measured demod latency |
|---|---|---|---|
| **GPRF** | CW, multi-tone | Gated RMS / Peak power, PAPR, sub-Hz CW frequency error | &lt; 0.1 ms |
| **Bluetooth** | BR (1M GFSK), EDR 2M (π/4-DQPSK), EDR 3M (8DPSK), BLE 1M &amp; 2M | Power, power density, 20 dB BW, ACP, Δf1 / Δf2, ICFT, drift, EDR relative power, ω_i / ω_0, RMS / Peak / 99% DEVM | &lt; 0.5 ms |
| **Wi-Fi 11b/a/g/n/ac** | DSSS/CCK (1–11 Mbps), OFDM 20–160 MHz, BPSK–256-QAM, BCC &amp; QC-LDPC, 2×2 / 4×4 MIMO | Power, overall &amp; per-stream EVM, frequency/clock/phase error, flatness, LO leakage, constellation, stitched Spectral Mask | 0.4–2.9 ms |
| **Wi-Fi 6 / 7 (11ax / 11be)** | HE &amp; EHT 4× long symbols (12.8 μs), 20–320 MHz (4096-pt FFT), up to **4096-QAM (MCS13)**, Partial Single-RU TB OFDMA (26/52/106 tones), 2×2 / 4×4 MIMO | Full EVM, auto BW/MCS/RU detection, 3-segment 960 MHz stitched Wi-Fi 7 Spectral Mask (`WIFI:MASK:STIT?`) | 0.42 ms (11ax 20M) · 9.18 ms (11be 320M) |
| **Zigbee (sample C-ABI)** | IEEE 802.15.4 O-QPSK (`plugins/sample_zigbee/`, pure C11) | RMS / Peak power, frequency error, O-QPSK RMS EVM via `ZIGB:*` | &lt; 0.2 ms |

## 🧭 Architecture

`astrolabe-host` hosts SCPI-1999 / HiSLIP transport, zero-copy DSP orchestration, and pure-baseband standard modules in one low-latency process. A strict baseband and versioned C-ABI gate separates software DSP from hardware drivers, per-device calibration math, and runtime-loaded external plugins, while `astrolabe-wavegen` shares the MIT core libraries for offline SigMF v1.2 synthesis.

<p align="center">
  <a href="docs/architecture/astrolabe-architecture.svg"><img src="docs/architecture/astrolabe-architecture.svg" alt="Astrolabe system architecture: astrolabe-host layers (SCPI/HiSLIP, zero-copy Host Engine and SIMD/FFT DSP, pure-baseband GPRF/Bluetooth/Wi-Fi standards) separated by a strict root-milliwatt Baseband and C-ABI gate from external C-ABI plugins, Virtual USRP HAL, and isolated GPLv3 UHD HAL, backed by lock-free Epoch-RCU SQLite3 WAL hot-calibration, opt-in 24h async logger, and the astrolabe-wavegen SigMF CLI." /></a>
</p>
<p align="center"><sub><a href="docs/architecture/README.md">Module map and runtime paths</a> · <a href="docs/architecture/astrolabe-architecture.html">Diagram viewer</a> · <a href="docs/architecture.md">Detailed design (Chinese)</a></sub></p>

### Repository layout

```text
Astrolabe/
├── CMakeLists.txt                 Acyclic CMake DAG, MIT core & opt-in UHD switch
├── CMakePresets.json              Cross-platform build & CTest presets
├── assets/brand/                  Vector Astrolabe emblem, mark & local SVG badges
├── cmake/                         CPack installers (.pkg, .deb, .rpm, NSIS .exe)
├── include/astrolabe/
│   ├── core/                      AlignedSlabPool, SPSC, ThreadPool, AtomicSnapshot, AsyncLogger, HostEngine
│   ├── cal/                       Envelope + Payload SQLite3 WAL calibration store
│   ├── dsp/                       SIMD kernels (NEON/AVX2), pluggable FFT & SegmentedSpectrumStitcher
│   ├── hal/                       IRfDevice, IHardwareCalibrator, Virtual USRP & isolated UHD backends
│   ├── plugin/                    IStandardModule (C++23) & versioned pure-C ABI (plugin_abi.h)
│   ├── scpi/                      SCPI-1999 parser, router, Raw TCP & HiSLIP 1.1 transports
│   ├── standards/                 Built-in pure-baseband standards (gprf, bluetooth, wifi)
│   └── waveform/                  SigMF v1.2 codec (cf32_le / ci16_le)
├── src/
│   ├── core/ cal/ dsp/ waveform/  MIT foundation libraries
│   ├── hal/virtual/               Virtual USRP B200/X410 simulator + VirtualHardwareCalibrator
│   ├── hal/uhd/                   Isolated optional Ettus UHD backend (ASTROLABE_ENABLE_UHD)
│   ├── scpi/                      SCPI router, non-blocking TCP (:5025) & IVI-6.1 HiSLIP 1.1 (:4880)
│   ├── standards/                 Native C++23 GPRF, Bluetooth & Wi-Fi 11b–11be engines
│   └── app/                       astrolabe-host daemon & astrolabe-wavegen offline CLI
├── plugins/sample_zigbee/         Standalone pure-C11 dynamic plugin (libastrolabe_plugin_zigbee)
├── tests/
│   ├── unit/                      Core pools, SIMD, FFT, Stitcher, SQLite WAL & RCU concurrency
│   ├── loopback/                  GPRF + hot-cal, BT + SigMF, Wi-Fi MIMO/Mask & Wi-Fi 7/Multi-DUT/Plugin
│   └── e2e/                       Live TCP, HiSLIP 1.1, C-ABI plugin & CLI end-to-end verification
└── docs/                          Architecture diagram, module map & Chinese design specification
```

> [!IMPORTANT]
> **Strict hardware/DSP boundary.** Pure standards (`astrolabe_std_*`) depend only on `astrolabe_core` and `astrolabe_dsp`. Hardware drivers and hardware-specific calibration algorithms always deliver calibrated $\sqrt{\text{mW}}$ baseband bursts (`CalibratedIqBurst`), so onboarding new SDR hardware or new calibration math requires **zero changes** to any demodulator or waveform generator.

## 🔌 Connect a VISA or SCPI client

1. Start `astrolabe-host` (defaults: Raw TCP `:5025`, IVI-6.1 HiSLIP 1.1 `:4880`).
2. Connect from **PyVISA**, **NI-VISA**, **Keysight IO Libraries**, or any TCP client:
   - **HiSLIP 1.1**: `TCPIP::<host>::hislip0::INSTR` (or `TCPIP::<host>::hislip0,4880::INSTR`)
   - **Raw Socket**: `TCPIP::<host>::5025::SOCKET`
3. Calibrate each physical instrument **once before service** — calibration records persist per hardware serial in `astrolabe_cal.db` and reload automatically on every host restart. Live `CAL:COMMIT` updates swap atomically with zero restart.

```python
import pyvisa

rm = pyvisa.ResourceManager("@py")
# Connect via IVI-6.1 HiSLIP 1.1 (or use TCPIP::127.0.0.1::5025::SOCKET)
host = rm.open_resource("TCPIP::127.0.0.1::hislip0::INSTR")

print(host.query("*IDN?"))          # Astrolabe,Virtual USRP X410,SIM-X410-0001,1.0.0
print(host.query("SYST:STD:LIST?")) # ZIGB,WIFI,BT,GPRF

# Enable 24-hour rotating async logging on demand (off by default)
host.write("SYST:LOG:STAT ON")

# Configure VSA, trigger Wi-Fi 7 320 MHz 4096-QAM measurement, and check guardrails
host.write("VSA:FREQ 6105e6; :VSA:SRAT 320e6; :VSA:BW 320e6; :VSA:REFL -10")
host.write("WIFI:CONF 11BE,320,13,2; :WIFI:INIT")
print("EVM (dB, %, Pwr):", host.query("FETC:WIFI:EVM?"))
print("Errors:", host.query("SYST:ERR?"))

# Commit a live calibration update (takes effect immediately, zero restart)
host.write("CAL:RX:POIN 6105e6,30.0,-10.0; :CAL:COMM")
print("Calibration:", host.query("CAL:STAT?"))
```

| SCPI subtree | Representative commands |
|---|---|
| **System &amp; logging** | `*IDN?`, `*RST`, `*OPC?`, `SYSTem:ERRor?`, `SYSTem:STD:LIST?`, `SYSTem:LOG:STATe ON\|OFF`, `SYSTem:LOG:LEVel`, `SYSTem:LOG:DIRectory`, `SYSTem:LOG:ROTate` |
| **Hardware &amp; Multi-DUT** | `HW:LIST?`, `HW:CAPabilities?`, `ROUTe:PORT1:LOSS:ADD`, `ROUTe:INST<n>:BIND`, `ROUTe:INST<n>:CONF`, `ROUTe:INST:LIST?`, `ROUTe:INST:PAR:RUN?` |
| **Atomic calibration** | `CALibration:RX:POINt`, `CALibration:TX:POINt`, `CALibration:FREQ:PPM`, `CALibration:COMMit`, `CALibration:STATus?` |
| **VSA / VSG &amp; SigMF** | `VSA:FREQuency`, `VSA:SRATe`, `VSA:BANDwidth`, `VSA:REFLevel`, `VSA:CAPTure:TIME`, `VSA:MASK:STITch`, `VSG:FREQuency`, `VSG:POWer`, `VSG:WAVEform:LOAD`, `VSG:PLAY:STATe` |
| **Standards (dynamic)** | `GPRF:*`, `BT:*`, `WIFI:*` (`WIFI:MASK:STIT?`), `ZIGB:*` (external C-ABI plugin) |

## 💻 Platforms and packaging

| Platform | Compiler &amp; acceleration | CPack deliverables |
|---|---|---|
| **macOS** (Apple Silicon / Intel) | Apple Clang 17+ · ARM64 NEON + Accelerate `vDSP` | Native `.pkg` (`productbuild`) · `.tar.gz` |
| **Linux** (x86_64 / ARM64) | GCC 13+ / Clang 17+ · AVX2 or NEON + built-in FFT | Debian `.deb` · RPM `.rpm` · `.tar.gz` |
| **Windows** (x64) | MSVC 2022 (19.36+) · AVX2 + built-in FFT | NSIS `.exe` installer (auto `PATH`) · `.zip` |

Build native installers for the current platform with CPack:

```bash
cmake --preset default && cmake --build --preset default
cpack --config build/default/CPackConfig.cmake -B build/packages
```

- **Hardware envelope.** USRP **B200** covers 70 MHz–6.0 GHz SISO (56 MHz coherent BW; wideband masks stitched automatically in 2+ segments). USRP **X410 + ZBX** covers 1 MHz–7.2 GHz up to 4×4 MIMO / 4-DUT parallel testing (400 MHz/ch coherent BW; 960 MHz Wi-Fi 7 mask stitched in 3 segments).
- **Calibration lifecycle.** Calibrate each hardware serial once before production deployment; `astrolabe_cal.db` persists records across restarts and supports zero-downtime live recalibration via `CAL:COMMIT`.
- **Portability.** SigMF v1.2 waveforms, `astrolabe_cal.db`, daily log formats, SCPI/HiSLIP wire schemas, and `plugin_abi.h` v1 are identical across all three operating systems.

## 📚 Documentation

| | Guide | Contents |
|---|---|---|
| **Understand** | [Architecture map &amp; runtime paths](docs/architecture/README.md) | CMake target map, runtime data paths, ABI and license boundaries |
| | [Architecture diagram viewer](docs/architecture/astrolabe-architecture.html) | Light/dark interactive Precision-theme system topology |
| | [Detailed design specification (Chinese)](docs/architecture.md) | Full architectural design, stitcher rules, and RF calibration rationale |
| **Extend** | [Pure-C plugin ABI header](include/astrolabe/plugin/plugin_abi.h) | Versioned C-ABI contract for external standard shared libraries |
| | [Sample Zigbee C11 plugin](plugins/sample_zigbee/zigbee_plugin.c) | Zero-C++ IEEE 802.15.4 O-QPSK dynamic plugin example |
| **Verify &amp; ship** | [Live TCP / HiSLIP E2E harness](tests/e2e/test_scpi_tcp.py) | End-to-end verification of TCP, HiSLIP 1.1, wavegen, hot-cal, guardrails, logger &amp; plugins |
| | [CPack packaging config](cmake/AstrolabePackaging.cmake) | macOS `.pkg`, Linux `.deb`/`.rpm`, and Windows NSIS `.exe` installer configuration |

## 📄 License

Astrolabe core source code is released under the [MIT License](LICENSE). When explicitly compiled with `-DASTROLABE_ENABLE_UHD=ON`, the resulting binary links against Ettus UHD (`libuhd`), which is distributed under GPLv3 unless covered by a commercial NI/Ettus license.

<div align="center">
<br />
<img src="assets/brand/astrolabe-mark.svg" width="28" alt="" />
</div>
