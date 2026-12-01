<div align="center">

<img src="assets/brand/astrolabe-icon.svg" width="96" alt="Astrolabe" />

# Astrolabe

### Cross-platform SDR manufacturing RF test host

Native C++23 DSP · Zero GNU Radio · Atomic Hot-Calibration · SCPI-1999 &amp; HiSLIP 1.1

<p>
  <a href="#-quick-start"><img alt="C++23" src="assets/brand/badges/cpp23.svg" /></a>
  <a href="#-quick-start"><img alt="CMake 3.25+" src="assets/brand/badges/cmake.svg" /></a>
  <a href="#-connect-a-visa-or-scpi-client"><img alt="VISA: SCPI · HiSLIP 1.1" src="assets/brand/badges/visa.svg" /></a>
  <a href="#-platforms-and-packaging"><img alt="Windows" src="assets/brand/badges/windows.svg" /></a>
  <a href="#-platforms-and-packaging"><img alt="Linux" src="assets/brand/badges/linux.svg" /></a>
  <a href="#-platforms-and-packaging"><img alt="macOS" src="assets/brand/badges/macos.svg" /></a>
  <a href="LICENSE"><img alt="GPL-3.0 License" src="assets/brand/badges/license.svg" /></a>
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

**Astrolabe** is a high-performance, cross-platform **C++23 SDR manufacturing RF test host** built for Ettus USRP (**B200 / X410**) and extensible SDR front-ends. It turns general-purpose SDR hardware into a non-signaling factory VSA/VSG instrument covering **GPRF, Bluetooth BR/EDR/BLE, Wi-Fi 4/5/6/7 (802.11b–11be), 3GPP LTE, and 5G NR (FR1)**, controlled externally over **SCPI-1999** (Raw TCP Socket and **IVI-6.1 HiSLIP 1.1**) with a built-in Virtual USRP simulator for offline development and CI. Every synchronization, equalization, channel-coding, spectral analysis, demodulation, and waveform-synthesis pipeline is implemented natively in C++23 with **zero GNU Radio dependency**.

## ✨ Capabilities

<table>
  <tr>
    <td width="50%" valign="top">
      <h4>📡 Native C++23 DSP (zero GNU Radio)</h4>
      Built from scratch with 64-byte aligned zero-copy slab pools, lock-free SPSC queues, cross-platform SIMD (ARM64 NEON / x86 AVX2), polyphase Kaiser rational resampling, and high-throughput <b>FFTW3</b> single-precision SIMD FFT (<code>libfftw3f</code>, with automatic fallback to Apple <code>vDSP</code> / Radix-2+Bluestein).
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
      <code>SegmentedSpectrumStitcher</code> automatically splits wideband Spectral Emission Mask sweeps into 2 overlapping halves (56 MHz B200 measuring 80 MHz) or <i>N</i> segments (360 MHz 5G NR FR1 / 960 MHz Wi-Fi 7 masks on X410) with per-segment calibration and RBW bin alignment.
    </td>
  </tr>
  <tr>
    <td valign="top">
      <h4>🛡️ Dynamic range guard &amp; 24h logger</h4>
      Combines hardware limits with signal PAPR, bandwidth, and EVM requirements to surface IEEE 488.2 <code>-222</code> errors on overload or underload. An async logger stays off by default, toggles live via SCPI, and rotates strictly every 24 hours.
    </td>
    <td valign="top">
      <h4>🔌 VISA, Multi-DUT &amp; Web Console</h4>
      Speaks SCPI-1999 over Raw TCP (<code>:5025</code>) and IVI-6.1 HiSLIP 1.1 (<code>:4880</code>), plus an embedded offline Web Console (<code>:8080</code>) streaming binary spectrum, time-envelope, and constellation traces over SSE. Bind up to 4 stations (<code>ROUT:INST&lt;n&gt;</code>) with automatic LO arbitration.
    </td>
  </tr>
</table>

> [!TIP]
> You can generate compliant SigMF v1.2 waveforms offline with `astrolabe-wavegen` and run full closed-loop tests on macOS, Linux, or Windows using the built-in `--device virtual:b200` or `virtual:x410` simulator with no physical RF hardware attached.

## 🚀 Quick start

### Build and test from source

You need a C++23 compiler (**Apple Clang 17+**, **GCC 13+**, **Clang 17+**, or **MSVC 2022 19.36+**), **CMake 3.25+**, **Ninja**, **SQLite3**, and optionally **FFTW3** (`fftw` via Homebrew on macOS, `libfftw3-dev` on Debian/Ubuntu, `fftw3` via `vcpkg` on Windows; falls back automatically if absent). Run these from the repository root:

```bash
cmake --preset default
cmake --build --preset default
ctest --preset default --output-on-failure

# Run ThreadSanitizer (-fsanitize=thread) concurrency & VSG loop-stop race verification
cmake --preset tsan && cmake --build --preset tsan && ctest --preset tsan --output-on-failure
```

> [!NOTE]
> Default builds use the built-in Virtual USRP simulator (`-DASTROLABE_ENABLE_UHD=OFF`) so no physical SDR hardware is required. To enable physical Ettus USRP B200 / X410 hardware via the `astrolabe_hal_uhd` backend (`libuhd`), configure with `-DASTROLABE_ENABLE_UHD=ON`:
> ```bash
> cmake -B build-uhd -G Ninja -DCMAKE_BUILD_TYPE=Release -DASTROLABE_ENABLE_UHD=ON
> cmake --build build-uhd
> ```

### Run the headless host and waveform CLI

```bash
# Start astrolabe-host with simulated X410, HiSLIP 1.1, Web Console (:8080), INST1..INST4 ports, and C-ABI plugins
./build/default/astrolabe-host \
  --port 5025 \
  --inst-base-port 5101 \
  --hislip-port 4880 \
  --web-port 8080 \
  --device virtual:x410 \
  --cal-db ./astrolabe_cal.db \
  --plugins-dir ./build/default/plugins

# Synthesize and inspect compliant Wi-Fi 7 320 MHz or 5G NR FR1 100 MHz SigMF v1.2 waveforms offline
./build/default/astrolabe-wavegen --standard wifi \
  --params "std=11be;bw=320;mcs=13;nss=1;srate=320e6" \
  --out ./waveforms/wifi7_320m_mcs13
./build/default/astrolabe-wavegen --standard nr5g \
  --params "preset=UL_CP_256QAM;bw=100;scs=30" \
  --out ./waveforms/nr5g_100m_256qam
./build/default/astrolabe-wavegen --inspect ./waveforms/nr5g_100m_256qam
```

## 📡 Standards and benchmarks

All built-in standards and the sample external C11 plugin operate purely on calibrated baseband IQ and ship with matching TX waveform synthesis. Latencies below are measured on **Apple Silicon** (`ARM64-NEON` + FFTW3 / Apple Accelerate `vDSP`, single capture loopback).

| Standard | Modes &amp; modulation | Key measurements | Measured demod latency |
|---|---|---|---|
| **GPRF** | CW, dual-tone, multi-tone | Gated / channel / RMS / Peak power, PAPR, sub-Hz CW frequency error | &lt; 0.1 ms |
| **Bluetooth** | BR (1M GFSK), EDR 2M (π/4-DQPSK), EDR 3M (8DPSK), BLE 1M, BLE 2M, BLE Coded (S=2 &amp; S=8) | Power, power density, 20 dB BW, ACP, Δf1 / Δf2, ICFT, drift, EDR relative power, ω_i / ω_0, RMS / Peak / 99% DEVM | &lt; 0.5 ms |
| **Wi-Fi 11b/a/g/n/ac** | DSSS/CCK (1–11 Mbps), OFDM 20–160 MHz, BPSK–256-QAM, IEEE BCC interleaver &amp; Annex F 648/1296/1944 QC-LDPC, 2×2 / 4×4 MIMO | Power, overall &amp; per-stream EVM, SIG &amp; PSDU FCS-32 check, frequency/clock/phase error, flatness, LO leakage, stitched Spectral Mask | 0.4–2.9 ms |
| **Wi-Fi 6 / 7 (11ax / 11be)** | HE &amp; EHT 4× long symbols (12.8 μs), 20–320 MHz (4096-pt FFT), up to **4096-QAM (MCS13)**, IEEE Partial-RU OFDMA &amp; HE TB (26–996 tones), `D_TM` LDPC tone mapper, 2×2 / 4×4 MIMO | Full EVM, auto BW/MCS/RU detection (`HE-SIG-A/B`, `U-SIG` + `EHT-SIG`), 3-segment 960 MHz stitched Wi-Fi 7 Spectral Mask (`WIFI:MASK:STIT?`) | 0.25 ms (11ax 20M) · 2.71 ms (11be 320M) |
| **3GPP LTE** | FDD &amp; TDD, 1.4–20 MHz (15 kHz SCS) + **2CC 40 MHz CA** (1×1 SISO), UL `PUSCH` (DFT-s-OFDM up to 256-QAM + MUX UCI), `PUCCH` (1..5), `PRACH` (0..4), `SRS`, DL RMC &amp; `E-TM 1.1..3.3`, TBCC + Max-Log-MAP Turbo | 3GPP Annex F High/Low Dual-Window EVM, UL-SCH CRC-24A &amp; UCI BLER, PRACH TA, IQ offset, partial-RB in-band emissions, 99% OBW, ACLR, TDD ON/OFF mask, stitched SEM (`LTE:MASK:STIT?`) | 0.16 ms (1.4M) · 3.80 ms (20M 256-QAM) |
| **5G NR (FR1)** | FDD &amp; TDD, 5–100 MHz (SCS 15/30/60 kHz, incl. RedCap) + **2CC 200 MHz CA** (1×1 SISO), UL `PUSCH` (CP-OFDM &amp; DFT-s-OFDM π/2-BPSK–256-QAM + MUX UCI), `PUCCH` (0..4), `PRACH` (`0..3`, `A1..C2`), `SRS`, DL RMC &amp; `NR-FR1-TM`, CA-SCL Polar + BG1/BG2 QC-LDPC | 3GPP TS 38.521-1 Annex F High/Low Dual-Window EVM, UL-SCH LDPC &amp; Polar UCI BLER, PRACH TA, IQ offset, in-band emissions, 99% OBW, UTRA/NR ACLR, TDD ON/OFF mask, stitched SEM (`NR5G:MASK:STIT?`) | 1.96 ms (20M) · 10.79 ms (100M 256-QAM) |
| **Zigbee (sample C-ABI)** | IEEE 802.15.4 O-QPSK (`plugins/sample_zigbee/`, pure C11) | RMS / Peak power, frequency error, O-QPSK RMS EVM via `ZIGB:*` | &lt; 0.2 ms |

## 🧭 Architecture

`astrolabe-host` hosts SCPI-1999 / HiSLIP transport, the embedded offline Web Console (`:8080`), zero-copy DSP orchestration, pure-baseband standard modules, and runtime-loaded C-ABI standard plugins in one low-latency process. A strict baseband gate separates software DSP and standards from hardware drivers and per-device calibration math, while `astrolabe-wavegen` shares the core DSP/waveform libraries for offline SigMF v1.2 synthesis.

<p align="center">
  <a href="docs/architecture/astrolabe-architecture.svg"><img src="docs/architecture/astrolabe-architecture.svg" alt="Astrolabe system architecture: astrolabe-host layers (SCPI/HiSLIP and embedded Web Console :8080, zero-copy Host Engine and SIMD/FFTW3 DSP, pure-baseband GPRF/Bluetooth/Wi-Fi/3GPP LTE/5G NR standards and C-ABI plugins) separated by a strict root-milliwatt Baseband Gate from Virtual USRP HAL and Ettus UHD HAL, backed by lock-free Epoch-RCU SQLite3 WAL hot-calibration, opt-in 24h async logger, and the astrolabe-wavegen SigMF CLI." /></a>
</p>
<p align="center"><sub><a href="docs/architecture/README.md">Module map and runtime paths</a> · <a href="docs/architecture/astrolabe-architecture.html">Diagram viewer</a> · <a href="docs/architecture/architecture_en.md">Detailed design (English)</a> · <a href="docs/architecture/architecture_zh.md">Detailed design (中文)</a></sub></p>

### Repository layout

```text
Astrolabe/
├── CMakeLists.txt                 Acyclic CMake DAG, FFTW3 SIMD, TSan/ASan & opt-in UHD switches
├── CMakePresets.json              Release, Debug, TSan, ASan+UBSan, fallback-fft, UHD & MSVC presets
├── assets/brand/                  Vector Astrolabe emblem, mark & local SVG badges
├── cmake/                         CPack installers (.pkg/.deb/.rpm/.exe) & EmbedWebAssets.cmake
├── include/astrolabe/
│   ├── core/                      AlignedSlabPool, SPSC, ThreadPool, AtomicSnapshot, AsyncLogger, string_utils
│   ├── engine/                    HostEngine VSA/VSG, Calibration, Fixture & Multi-DUT orchestrator
│   ├── cal/                       Envelope + Payload SQLite3 WAL calibration & fixture loss store
│   ├── dsp/                       SIMD kernels (NEON/AVX2), FIR, RationalResampler, FFTW3/vDSP/Native FFT & Stitcher
│   ├── hal/                       IRfDevice, IHardwareCalibrator, 2D cal tables, Virtual & UHD backends
│   ├── plugin/                    IStandardModule (C++23), ScpiParamRule, StandardRegistry & pure-C ABI (plugin_abi.h)
│   ├── scpi/                      SCPI-1999 parser, fine-grained router, Raw TCP & HiSLIP 1.1 transports
│   ├── standards/                 Built-in pure-baseband standards (gprf, bluetooth, wifi, 3gpp, lte, nr)
│   ├── waveform/                  SigMF v1.2 codec (cf32_le / ci16_le)
│   └── web/                       Embedded HTTP/1.1 + SSE + binary trace Web Console server
├── src/
│   ├── core/ cal/ dsp/ waveform/  Pure C++23 foundation libraries (modularized <= 500L/file)
│   ├── plugin/ engine/            Isolated C-ABI plugin loader, declarative SCPI rules & modular HostEngine
│   ├── hal/virtual/               Virtual USRP B200/X410 simulator + VirtualHardwareCalibrator
│   ├── hal/uhd/                   Optional Ettus UHD backend (ASTROLABE_ENABLE_UHD=ON)
│   ├── scpi/                      Modular SCPI router, managed TCP (:5025) & IVI-6.1 HiSLIP 1.1 (:4880)
│   ├── web/                       HTTP/1.1, JSON, SSE, binary trace encoders & read-only/token guard
│   ├── standards/                 Modular C++23 GPRF, Bluetooth, Wi-Fi 11b–11be, 3GPP LTE & 5G NR (FR1) engines
│   └── app/                       astrolabe-host daemon & astrolabe-wavegen offline CLI
├── web/                           Offline embedded Web UI (index.html, base/app.css, modular JS plots & controls)
├── plugins/sample_zigbee/         Standalone pure-C11 dynamic plugin (libastrolabe_plugin_zigbee)
├── tests/
│   ├── unit/                      Core/DSP/Cal, 3GPP common math, TSan concurrency/VSG race & Web Server security tests
│   ├── loopback/                  GPRF + hot-cal, BT + SigMF, Wi-Fi MIMO/Mask, LTE UL/DL/2CC, NR5G FR1/2CC & Multi-DUT
│   └── e2e/                       Live TCP/HiSLIP/CLI & live Web Console (ASPC/ATDM/ACNS/SSE) E2E tests
└── docs/
    ├── architecture/              Module map, Precision SVG/HTML diagram & design specs (architecture_en.md / architecture_zh.md)
    ├── theory/                    First-principles Wi-Fi, Bluetooth, LTE & 5G NR theory + C++23 walkthrough HTML (EN / ZH)
    └── user-guide/                SCPI-1999 & HiSLIP 1.1 interactive HTML command reference & user manual (EN / ZH)
```

> [!IMPORTANT]
> **Strict hardware/DSP boundary.** Pure standards (`astrolabe_std_*`) depend only on `astrolabe_core`, `astrolabe_plugin`, and `astrolabe_dsp`. Hardware drivers and hardware-specific calibration algorithms always deliver calibrated $\sqrt{\text{mW}}$ baseband bursts (`CalibratedIqBurst`), so onboarding new SDR hardware or new calibration math requires **zero changes** to any demodulator or waveform generator.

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
print(host.query("SYST:STD:LIST?")) # ZIGB,NR5G,LTE,WIFI,BT,GPRF

# Enable 24-hour rotating async logging on demand (off by default)
host.write("SYST:LOG:STAT ON")

# Configure 2-channel MIMO VSA, trigger Wi-Fi 7 320 MHz 4096-QAM 2x2 measurement, and check guardrails
host.write("VSA:FREQ 6105e6; :VSA:SRAT 320e6; :VSA:BW 320e6; :VSA:REFL -10; :VSA:CHAN 0,1")
host.write("WIFI:CONF 11BE,320,13,2; :WIFI:INIT")
print("EVM (dB, %, Pwr):", host.query("FETC:WIFI:EVM?"))
print("Errors:", host.query("SYST:ERR?"))

# Host-driven VSA / VSG auto-calibration with external cable loss (takes effect immediately, zero restart)
host.write("ROUT:FIXT CAL_CABLE; :ROUT:VSA1:LOSS:TABL 6105e6,10.0; :ROUT:VSG1:LOSS:TABL 6105e6,10.0")
print("VSA cal:", host.query("CAL:VSA:MEAS? 0.0"))    # External SG at 0 dBm -> Host captures raw IQ & computes offset
host.write("VSG:FREQ 6105e6; :VSG:POW -10.0; :CAL:VSG:CW ON")
print("VSG cal:", host.query("CAL:VSG:MEAS? -21.5"))  # External SA reads -21.5 dBm -> Host adds 10 dB loss & computes offset
host.write("CAL:VSG:CW OFF; :CAL:COMM")
print("Calibration:", host.query("CAL:STAT?"))
```

| SCPI subtree | Representative commands |
|---|---|
| **System &amp; logging** | `*IDN?`, `*RST`, `*OPC?`, `SYSTem:ERRor?`, `SYSTem:INSTance?`, `SYSTem:STD:LIST?`, `SYSTem:LOG:STATe ON\|OFF`, `SYSTem:LOG:LEVel`, `SYSTem:LOG:DIRectory`, `SYSTem:LOG:ROTate` |
| **Hardware &amp; Multi-DUT** | `HW:LIST?`, `HW:CAPabilities?`, `ROUTe:INSTance?`, `ROUTe:FIXTure <id>`, `ROUTe:FIXTure:LIST?`, `ROUTe:<PORT\|VSA<n>\|VSG<n>>:LOSS:TABLe <f1>,<l1>[,...]`, `ROUTe:<PORT>:LOSS:ADD`, `ROUTe:<PORT>:LOSS? [<freq>]`, `ROUTe:INST<n>:BIND`, `ROUTe:INST<n>:CONF`, `ROUTe:INST:PAR:RUN?` |
| **Atomic calibration** | `CALibration:VSA:LOSS`, `CALibration:VSA:MEASure? <sg_dbm>[,<loss_db>[,<gain_db>]]` (returns `,SATURATED,<max_gain>` at knee without halting), `CALibration:VSG:LOSS`, `CALibration:VSG:CW`, `CALibration:VSG:MEASure?`, `CALibration:FREQuency:MEASure?`, `CALibration:IQDC`, `CALibration:TXIQdc`, `CALibration:COMMit`, `CALibration:ACTivate`, `CALibration:STATus?` |
| **VSA / VSG &amp; SigMF** | `VSA:FREQuency`, `VSA:SRATe`, `VSA:BANDwidth`, `VSA:REFLevel`, `VSA:GAIN [<db>\|AUTO]`, `VSA:GAIN:EFFective?`, `VSA:TRIGger:SOURce`, `VSA:TRIGger:LEVel`, `VSA:LOSS <db\|AUTO>`, `VSA:LOSS:EFFective?`, `VSA:CAPTure:TIME`, `VSA:MASK:STITch`, `VSA:MASK:AGAIn`, `VSG:FREQuency`, `VSG:POWer`, `VSG:GAIN [<db>\|AUTO]`, `VSG:GAIN:EFFective?`, `VSG:CHANnels`, `VSG:LOSS <db\|AUTO>`, `VSG:LOSS:EFFective?`, `VSG:WAVEform:LOAD`, `VSG:PLAY:STATe` |
| **Standards (dynamic)** | `GPRF:*`, `BT:*`, `WIFI:*` (`WIFI:MASK:STIT?`), `LTE:*` (`LTE:CC<n>:*`, `LTE:MASK:STIT?`), `NR5G:*` (`NR5G:CC<n>:*`, `NR5G:MASK:STIT?`), `ZIGB:*` (external C-ABI plugin) |

## 💻 Platforms and packaging

| Platform | Compiler &amp; acceleration | CPack deliverables |
|---|---|---|
| **macOS** (Apple Silicon / Intel) | Apple Clang 17+ · ARM64 NEON + FFTW3 SIMD (`vDSP` fallback) | Native `.pkg` (`productbuild`) · `.tar.gz` |
| **Linux** (x86_64 / ARM64) | GCC 13+ / Clang 17+ · AVX2 / NEON + FFTW3 SIMD | Debian `.deb` · RPM `.rpm` · `.tar.gz` |
| **Windows** (x64) | MSVC 2022 (19.36+) · AVX2 + FFTW3 SIMD | NSIS `.exe` installer (auto `PATH`) · `.zip` |

Build native installers for the current platform with CPack:

```bash
cmake --preset default && cmake --build --preset default
cpack --config build/default/CPackConfig.cmake -B build/packages
```

- **Hardware envelope.** USRP **B200** covers 70 MHz–6.0 GHz SISO (56 MHz coherent BW; LTE 1.4–20 MHz / 2CC 40 MHz, NR FR1 up to 40 MHz, and wideband masks stitched automatically in 2+ segments). USRP **X410 + ZBX** covers 1 MHz–7.2 GHz up to 4×4 MIMO / 4-DUT parallel testing (400 MHz/ch coherent BW; single-shot 5G NR FR1 100 MHz &amp; 2CC 200 MHz CA, plus 3-segment 960 MHz Wi-Fi 7 mask stitching).
- **Calibration lifecycle.** Calibrate each hardware serial once before production deployment; `astrolabe_cal.db` persists records across restarts and supports zero-downtime live recalibration via `CAL:COMMIT`.
- **Portability.** SigMF v1.2 waveforms, `astrolabe_cal.db`, daily log formats, SCPI/HiSLIP wire schemas, and `plugin_abi.h` v1 are identical across all three operating systems.

## 📚 Documentation

| | Guide | Contents |
|---|---|---|
| **Understand** | [Architecture map &amp; runtime paths](docs/architecture/README.md) | CMake target map, runtime data paths, ABI and license boundaries |
| | [Architecture diagram viewer](docs/architecture/astrolabe-architecture.html) | Light/dark interactive Precision-theme system topology |
| | [Detailed design specification (English)](docs/architecture/architecture_en.md) | Full architectural design, 2D calibration, stitcher, Web Console &amp; SCPI reference |
| | [Detailed design specification (中文)](docs/architecture/architecture_zh.md) | Chinese edition of the full architectural design specification |
| | [Wireless PHY demodulation theory (English)](docs/theory/demodulation_theory_en.html) | First-principles &amp; ELI5 visual guide to Wi-Fi, Bluetooth, LTE &amp; 5G NR with interactive labs &amp; C++23 code walkthrough |
| | [无线通信物理层第一性原理与源码精读 (中文)](docs/theory/demodulation_theory_zh.html) | Chinese edition of the illustrated Wi-Fi, Bluetooth, LTE &amp; 5G NR demodulation theory &amp; C++23 code guide |
| **Use** | [SCPI &amp; HiSLIP command manual (English)](docs/user-guide/scpi_manual_en.html) | Complete SCPI-1999 / HiSLIP 1.1 interactive reference, standard parameters, recipes &amp; error codes |
| | [SCPI 与 HiSLIP 指令使用手册 (中文)](docs/user-guide/scpi_manual_zh.html) | Chinese edition of the interactive SCPI-1999 / HiSLIP 1.1 command reference &amp; user manual |
| **Extend** | [Pure-C plugin ABI header](include/astrolabe/plugin/plugin_abi.h) | Versioned C-ABI contract for external standard shared libraries |
| | [Sample Zigbee C11 plugin](plugins/sample_zigbee/zigbee_plugin.c) | Zero-C++ IEEE 802.15.4 O-QPSK dynamic plugin example |
| **Verify &amp; ship** | [Live TCP / HiSLIP E2E harness](tests/e2e/test_scpi_tcp.py) | End-to-end verification of TCP, HiSLIP 1.1, wavegen, hot-cal, guardrails, logger &amp; plugins |
| | [Live Web Console E2E harness](tests/e2e/test_web_console.py) | End-to-end verification of HTTP APIs, auth lock, binary ASPC/ATDM/ACNS traces &amp; fixtures |
| | [CPack packaging config](cmake/AstrolabePackaging.cmake) | macOS `.pkg`, Linux `.deb`/`.rpm`, and Windows NSIS `.exe` installer configuration |

## 📄 License

Astrolabe is distributed under the [GNU General Public License v3.0 or later (GPL-3.0-or-later)](LICENSE), enabling direct integration with high-performance **FFTW3** (`libfftw3f`) SIMD transforms and Ettus **UHD** (`libuhd`).

<div align="center">
<br />
<img src="assets/brand/astrolabe-mark.svg" width="28" alt="" />
</div>
