<div align="center">

<img src="assets/brand/astrolabe-icon.svg" width="96" alt="Astrolabe" />

# Astrolabe

**Turn an Ettus USRP into a factory-grade RF tester.**

An open-source, non-signaling VSA/VSG host written in native C++23. It covers Wi-Fi 7, 5G NR, LTE, Bluetooth, and GPRF,<br />
and you drive it over SCPI-1999 and HiSLIP 1.1 the same way you would drive a benchtop instrument.

<p>
  <a href="#-quick-start"><img alt="C++23" src="assets/brand/badges/cpp23.svg" /></a>
  <a href="#-quick-start"><img alt="CMake 3.25+" src="assets/brand/badges/cmake.svg" /></a>
  <a href="#-scpi-and-visa-control"><img alt="VISA: SCPI · HiSLIP 1.1" src="assets/brand/badges/visa.svg" /></a>
  <a href="#-platforms-and-hardware"><img alt="Windows" src="assets/brand/badges/windows.svg" /></a>
  <a href="#-platforms-and-hardware"><img alt="Linux" src="assets/brand/badges/linux.svg" /></a>
  <a href="#-platforms-and-hardware"><img alt="macOS" src="assets/brand/badges/macos.svg" /></a>
  <a href="LICENSE"><img alt="GPL-3.0 License" src="assets/brand/badges/license.svg" /></a>
</p>

<a href="#-quick-start"><b>Quick start</b></a> &nbsp;·&nbsp;
<a href="#-standards-and-performance"><b>Standards</b></a> &nbsp;·&nbsp;
<a href="#-architecture"><b>Architecture</b></a> &nbsp;·&nbsp;
<a href="#-scpi-and-visa-control"><b>SCPI &amp; VISA</b></a> &nbsp;·&nbsp;
<a href="#-platforms-and-hardware"><b>Hardware</b></a> &nbsp;·&nbsp;
<a href="#-documentation"><b>Docs</b></a>

<br />

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/readme/web-console-dark.gif" />
  <img src="assets/readme/web-console-light.gif" width="100%" alt="Astrolabe embedded Web Console streaming live results: Wi-Fi 7 320 MHz 4096-QAM 2x2 MIMO, then 5G NR FR1 100 MHz PUSCH, then Bluetooth EDR3, each showing PASS verdict, power, EVM, spectrum with mask, constellation, and time-domain burst envelope." />
</picture>

<sub>Unedited capture of the built-in Web Console (<code>:8080</code>) on a virtual X410 with RF loopback: Wi-Fi 7 320 MHz 4096-QAM 2×2 → 5G NR 100 MHz PUSCH → Bluetooth EDR3.</sub>

</div>

## 🤔 Why Astrolabe

Production lines need RF testers that are fast, scriptable, and calibrated. Today you usually have two options. Proprietary benchtop testers are expensive and lock you into one vendor. GNU Radio prototypes are flexible, but they lack factory control protocols and deterministic latency. Astrolabe fills the gap between them.

| | Proprietary benchtop tester | GNU Radio prototype | **Astrolabe** |
|---|---|---|---|
| Hardware | Vendor chassis | Any SDR | Ettus USRP B200 / X410, plus a pluggable HAL for other SDRs |
| Factory control | SCPI / VISA | DIY | **SCPI-1999, HiSLIP 1.1, up to 4 DUTs in parallel** |
| Standards | Licensed per option | Build your own flowgraph | **Wi-Fi 4–7, Bluetooth, LTE, 5G NR FR1, and GPRF built in** |
| Calibration | Vendor service | DIY | **SQLite-backed hot calibration that applies without a restart** |
| Runtime | Closed | Python + GNU Radio | **Native C++23 with SIMD, without GNU Radio** |
| Source | Closed | Open | **GPL-3.0-or-later** |

## ✨ Highlights

<table>
  <tr>
    <td width="33%" valign="top">
      <h4>📡 Native C++23 DSP</h4>
      Zero-copy slab pools, lock-free SPSC queues, and NEON / AVX2 SIMD. FFTs run on FFTW3 and fall back to <code>vDSP</code> or a native FFT. No GNU Radio anywhere.
    </td>
    <td width="33%" valign="top">
      <h4>⚡ Zero-restart calibration</h4>
      <code>CAL:COMMIT</code> compiles an immutable snapshot and swaps it in live through lock-free Epoch-RCU. Records persist per serial in SQLite WAL.
    </td>
    <td width="33%" valign="top">
      <h4>🧩 Pluggable standards</h4>
      External <code>.so</code> / <code>.dylib</code> / <code>.dll</code> standards load through a stable pure-C ABI (<code>plugin_abi.h</code> v1), so adding one doesn't require rebuilding the host.
    </td>
  </tr>
  <tr>
    <td valign="top">
      <h4>📐 Wideband mask stitching</h4>
      Masks wider than the radio are split into overlapping segments and stitched back together, up to 960 MHz Wi-Fi 7 masks on X410 or 80 MHz on B200.
    </td>
    <td valign="top">
      <h4>🛡️ Dynamic-range guard</h4>
      Checks hardware limits against signal PAPR, bandwidth, and EVM targets, and raises IEEE 488.2 <code>-222</code> errors before a reading can be distorted.
    </td>
    <td valign="top">
      <h4>🔌 Multi-DUT &amp; Web Console</h4>
      Up to 4 stations share one radio with automatic LO arbitration. The embedded offline Web Console streams live binary traces over SSE.
    </td>
  </tr>
</table>

## 🚀 Quick start

> [!TIP]
> No radio is needed. The default build runs against the built-in **Virtual USRP** (`virtual:b200` / `virtual:x410`), and `--loopback` routes the virtual TX straight into RX.

**1. Install the prerequisites:** a C++23 compiler (Apple Clang 17+, GCC 13+, Clang 17+, or MSVC 2022 19.36+), CMake 3.25+, Ninja, SQLite3, and optionally FFTW3.

<details>
<summary>Per-platform install commands</summary>

```bash
# macOS (Homebrew)
brew install cmake ninja sqlite fftw

# Debian / Ubuntu
sudo apt install build-essential cmake ninja-build libsqlite3-dev libfftw3-dev

# Windows (vcpkg + Visual Studio 2022), then configure with --preset windows-msvc
vcpkg install sqlite3 fftw3
```

If FFTW3 is missing, the build falls back automatically to Apple `vDSP` or a native Radix-2 + Bluestein FFT.

</details>

**2. Build and run the test suite:**

```bash
cmake --preset default
cmake --build --preset default
ctest --preset default --output-on-failure
```

**3. Start the host and open the Web Console** at <http://127.0.0.1:8080>:

```bash
./build/default/astrolabe-host --device virtual:x410 --loopback --plugins-dir ./build/default/plugins
```

**4. Talk to it like any other instrument:**

```python
import pyvisa

host = pyvisa.ResourceManager("@py").open_resource("TCPIP::127.0.0.1::hislip0::INSTR")
print(host.query("*IDN?"))           # Astrolabe,Virtual USRP X410 (ZBX),SIM-X410-0001,1.0.0
print(host.query("SYST:STD:LIST?"))  # ZIGB,NR5G,LTE,WIFI,BT,GPRF
```

<details>
<summary><b>Full example:</b> Wi-Fi 7 2×2 measurement and live VSA / VSG calibration</summary>

```python
import pyvisa

rm = pyvisa.ResourceManager("@py")
# Connect via IVI-6.1 HiSLIP 1.1 (or use TCPIP::127.0.0.1::5025::SOCKET)
host = rm.open_resource("TCPIP::127.0.0.1::hislip0::INSTR")

# Enable 24-hour rotating async logging on demand (off by default)
host.write("SYST:LOG:STAT ON")

# Configure 2-channel MIMO VSA, trigger Wi-Fi 7 320 MHz 4096-QAM 2x2 measurement, and check guardrails
host.write("VSA:FREQ 6105e6; :VSA:SRAT 320e6; :VSA:BW 320e6; :VSA:REFL -10; :VSA:CHAN 0,1")
host.write("WIFI:CONF 11BE,320,13,2; :WIFI:INIT")
print("EVM (dB, %, Peak dB):", host.query("FETC:WIFI:EVM?"))
print("Errors:", host.query("SYST:ERR?"))

# Host-driven VSA / VSG auto-calibration with external cable loss (takes effect immediately, zero restart)
host.write("ROUT:FIXT CAL_CABLE; :ROUT:VSA1:LOSS:TABL 6105e6,10.0; :ROUT:VSG1:LOSS:TABL 6105e6,10.0")
print("VSA cal:", host.query("CAL:VSA:MEAS? 0.0"))    # External SG at 0 dBm -> Host captures raw IQ & computes offset
host.write("VSG:FREQ 6105e6; :VSG:POW -10.0; :CAL:VSG:CW ON")
print("VSG cal:", host.query("CAL:VSG:MEAS? -21.5"))  # External SA reads -21.5 dBm -> Host adds 10 dB loss & computes offset
host.write("CAL:VSG:CW OFF; :CAL:COMM")
print("Calibration:", host.query("CAL:STAT?"))
```

</details>

<details>
<summary><b>Offline waveforms:</b> synthesize and inspect SigMF v1.2 files with <code>astrolabe-wavegen</code></summary>

```bash
# Wi-Fi 7 320 MHz MCS13
./build/default/astrolabe-wavegen --standard wifi \
  --params "std=11be;bw=320;mcs=13;nss=1;srate=320e6" \
  --out ./waveforms/wifi7_320m_mcs13

# 5G NR FR1 100 MHz 256-QAM uplink
./build/default/astrolabe-wavegen --standard nr5g \
  --params "preset=UL_CP_256QAM;bw=100;scs=30" \
  --out ./waveforms/nr5g_100m_256qam

./build/default/astrolabe-wavegen --inspect ./waveforms/nr5g_100m_256qam
```

</details>

<details>
<summary><b>All host options:</b> ports, per-instance stations, calibration DB</summary>

```bash
./build/default/astrolabe-host \
  --port 5025 \
  --inst-base-port 5101 \
  --hislip-port 4880 \
  --web-port 8080 \
  --device virtual:x410 \
  --cal-db ./astrolabe_cal.db \
  --plugins-dir ./build/default/plugins
```

| Flag | Meaning |
|---|---|
| `--port` / `--hislip-port` / `--web-port` | Raw SCPI socket, IVI-6.1 HiSLIP 1.1, and Web Console ports (`0` disables) |
| `--inst-base-port` | Gives each station `INST1..INST<N>` its own SCPI port, starting here |
| `--device` | `virtual:x410` · `virtual:b200` · `uhd:<args>` |
| `--loopback` | Feeds virtual TX straight into RX (virtual devices only) |
| `--web-token` | Requires a secret before the Web Console can unlock write control |

Run `astrolabe-host --help` to see every flag.

</details>

<details>
<summary><b>Real hardware:</b> enable the Ettus UHD backend</summary>

UHD support is off by default (`ASTROLABE_ENABLE_UHD=OFF`). With `libuhd` 4.0+ installed:

```bash
cmake --preset uhd-release && cmake --build --preset uhd-release
```

Then start the host with `--device uhd:<args>`. Calibrate each radio **once** before service. Records persist per hardware serial in `astrolabe_cal.db` and reload automatically on restart.

</details>

## 📡 Standards and performance

Every standard ships with **both** a TX waveform generator and an RX analyzer, and all of them operate on calibrated baseband IQ.

| Standard | Coverage | Headline measurements |
|---|---|---|
| **GPRF** | CW, dual-tone, multi-tone | Channel / RMS / peak power, PAPR, sub-Hz frequency error |
| **Bluetooth** | BR, EDR 2M / 3M, BLE 1M / 2M / Coded | Power, 20 dB BW, ACP, Δf1 / Δf2, ICFT, drift, DEVM |
| **Wi-Fi 4 / 5** | 11b / a / g / n / ac, 20–160 MHz, up to 256-QAM, 4×4 MIMO | EVM, FCS check, flatness, LO leakage, spectral mask |
| **Wi-Fi 6 / 7** | 11ax / 11be, 20–320 MHz, up to **4096-QAM**, OFDMA RUs, 4×4 MIMO | EVM, auto BW / MCS / RU detection, 960 MHz stitched mask |
| **LTE** | FDD / TDD, 1.4–20 MHz + 2CC CA, UL and DL (incl. E-TM) | Dual-window EVM, BLER, ACLR, OBW, SEM, TDD ON/OFF |
| **5G NR FR1** | FDD / TDD, 5–100 MHz, SCS 15 / 30 / 60 kHz + 2CC 200 MHz CA | Dual-window EVM, LDPC / Polar BLER, ACLR, OBW, SEM |
| **Zigbee** | IEEE 802.15.4 O-QPSK as a sample **pure-C11 plugin** | Power, frequency error, EVM |

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/readme/demod-latency-dark.svg" />
    <img src="assets/readme/demod-latency-light.svg" width="760" alt="Measured demodulation latency on Apple Silicon: GPRF under 0.1 ms, Zigbee under 0.2 ms, Wi-Fi 6 20 MHz 0.25 ms, Bluetooth under 0.5 ms, 5G NR 20 MHz 1.96 ms, Wi-Fi 7 320 MHz 2.71 ms, LTE 20 MHz 3.80 ms, 5G NR 100 MHz 10.79 ms." />
  </picture>
</p>

<details>
<summary><b>Full mode and measurement matrix</b></summary>

<br />

Latencies were measured on **Apple Silicon** (`ARM64-NEON` + FFTW3 / Apple Accelerate `vDSP`) with a single-capture loopback.

| Standard | Modes &amp; modulation | Key measurements | Measured demod latency |
|---|---|---|---|
| **GPRF** | CW, dual-tone, multi-tone | Gated / channel / RMS / Peak power, PAPR, sub-Hz CW frequency error | &lt; 0.1 ms |
| **Bluetooth** | BR (1M GFSK), EDR 2M (π/4-DQPSK), EDR 3M (8DPSK), BLE 1M, BLE 2M, BLE Coded (S=2 &amp; S=8) | Power, power density, 20 dB BW, ACP, Δf1 / Δf2, ICFT, drift, EDR relative power, ω_i / ω_0, RMS / Peak / 99% DEVM | &lt; 0.5 ms |
| **Wi-Fi 11b/a/g/n/ac** | DSSS/CCK (1–11 Mbps), OFDM 20–160 MHz, BPSK–256-QAM, IEEE BCC interleaver &amp; Annex F 648/1296/1944 QC-LDPC, 2×2 / 4×4 MIMO | Power, overall &amp; per-stream EVM, SIG &amp; PSDU FCS-32 check, frequency/clock/phase error, flatness, LO leakage, stitched Spectral Mask | 0.4–2.9 ms |
| **Wi-Fi 6 / 7 (11ax / 11be)** | HE &amp; EHT 4× long symbols (12.8 μs), 20–320 MHz (4096-pt FFT), up to **4096-QAM (MCS13)**, IEEE Partial-RU OFDMA &amp; HE TB (26–996 tones), `D_TM` LDPC tone mapper, 2×2 / 4×4 MIMO | Full EVM, auto BW/MCS/RU detection (`HE-SIG-A/B`, `U-SIG` + `EHT-SIG`), 3-segment 960 MHz stitched Wi-Fi 7 Spectral Mask (`WIFI:MASK:STIT?`) | 0.25 ms (11ax 20M) · 2.71 ms (11be 320M) |
| **3GPP LTE** | FDD &amp; TDD, 1.4–20 MHz (15 kHz SCS) + **2CC 40 MHz CA** (1×1 SISO), UL `PUSCH` (DFT-s-OFDM up to 256-QAM + MUX UCI), `PUCCH` (1..5), `PRACH` (0..4), `SRS`, DL RMC &amp; `E-TM 1.1..3.3`, TBCC + Max-Log-MAP Turbo | 3GPP Annex F High/Low Dual-Window EVM, UL-SCH CRC-24A &amp; UCI BLER, PRACH TA, IQ offset, partial-RB in-band emissions, 99% OBW, ACLR, TDD ON/OFF mask, stitched SEM (`LTE:MASK:STIT?`) | 0.16 ms (1.4M) · 3.80 ms (20M 256-QAM) |
| **5G NR (FR1)** | FDD &amp; TDD, 5–100 MHz (SCS 15/30/60 kHz, incl. RedCap) + **2CC 200 MHz CA** (1×1 SISO), UL `PUSCH` (CP-OFDM &amp; DFT-s-OFDM π/2-BPSK–256-QAM + MUX UCI), `PUCCH` (0..4), `PRACH` (`0..3`, `A1..C2`), `SRS`, DL RMC &amp; `NR-FR1-TM`, CA-SCL Polar + BG1/BG2 QC-LDPC | 3GPP TS 38.521-1 Annex F High/Low Dual-Window EVM, UL-SCH LDPC &amp; Polar UCI BLER, PRACH TA, IQ offset, in-band emissions, 99% OBW, UTRA/NR ACLR, TDD ON/OFF mask, stitched SEM (`NR5G:MASK:STIT?`) | 1.96 ms (20M) · 10.79 ms (100M 256-QAM) |
| **Zigbee (sample C-ABI)** | IEEE 802.15.4 O-QPSK (`plugins/sample_zigbee/`, pure C11) | RMS / Peak power, frequency error, O-QPSK RMS EVM via `ZIGB:*` | &lt; 0.2 ms |

</details>

## 🧭 Architecture

One low-latency process (`astrolabe-host`) hosts the SCPI / HiSLIP transports, the Web Console, the DSP engine, the built-in standards, and any runtime-loaded plugins. `astrolabe-wavegen` reuses the same DSP and waveform libraries for offline synthesis.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/architecture/astrolabe-architecture-dark.svg" />
    <img src="docs/architecture/astrolabe-architecture.svg" width="100%" alt="Astrolabe system architecture: ATE/VISA clients and a browser connect over SCPI-1999, HiSLIP 1.1 and HTTP/SSE to astrolabe-host, which stacks Control and Web, Host Engine, and Pure Standards (GPRF, Bluetooth, Wi-Fi 4-7, LTE, 5G NR FR1, C-ABI plugins) above a gold baseband gate carrying calibrated sqrt(mW) RX bursts and unit-RMS TX waveforms to the Hardware HAL (Virtual USRP, Ettus UHD, hot calibration). Station storage holds SigMF waveforms, logs, plugins and the SQLite calibration database; astrolabe-wavegen synthesizes waveforms offline." />
  </picture>
</p>
<p align="center"><sub><a href="docs/architecture/README.md">Module map and runtime paths</a> · <a href="docs/architecture/astrolabe-architecture.html">Full-size viewer</a> · <a href="docs/architecture/architecture_en.md">Detailed design (English)</a> · <a href="docs/architecture/architecture_zh.md">Detailed design (中文)</a></sub></p>

> [!IMPORTANT]
> **The baseband gate is the one rule that holds everything together.** Hardware drivers and calibration math always deliver calibrated $\sqrt{\text{mW}}$ IQ bursts (`CalibratedIqBurst`), and standards only ever see that contract. You can add a new SDR or new calibration math without changing any demodulator or waveform generator.

<details>
<summary><b>Repository layout</b></summary>

```text
Astrolabe/
├── CMakeLists.txt                 Acyclic CMake DAG, FFTW3 SIMD, TSan/ASan & opt-in UHD switches
├── CMakePresets.json              Release, Debug, TSan, ASan+UBSan, coverage, fallback-fft, UHD & MSVC presets
├── assets/                        Brand emblem, local SVG badges & README media
├── cmake/                         Compiler options, CTest suites, CPack installers, GoogleTest & EmbedWebAssets.cmake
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
│   ├── core/ cal/ dsp/ waveform/  Pure C++23 foundation libraries
│   ├── plugin/ engine/            Isolated C-ABI plugin loader, declarative SCPI rules & modular HostEngine
│   ├── hal/common/                Shared 2D linear calibration & VSA/VSG HAL guardrails
│   ├── hal/virtual/               Virtual USRP B200/X410 simulator + VirtualHardwareCalibrator
│   ├── hal/uhd/                   Optional Ettus UHD backend (ASTROLABE_ENABLE_UHD=ON)
│   ├── scpi/                      Modular SCPI router, managed TCP (:5025) & IVI-6.1 HiSLIP 1.1 (:4880)
│   ├── web/                       HTTP/1.1, JSON, SSE, binary trace encoders & read-only/token guard
│   ├── standards/                 GPRF, Bluetooth, Wi-Fi 11b–11be, 3GPP LTE & 5G NR (FR1) engines
│   └── app/                       astrolabe-host daemon & astrolabe-wavegen offline CLI
├── web/                           Offline embedded Web UI (index.html, partials/, CSS, modular JS plots & controls)
├── plugins/sample_zigbee/         Standalone pure-C11 dynamic plugin (libastrolabe_plugin_zigbee)
├── tests/
│   ├── unit/                      Core/DSP/Cal, 3GPP/std unit, GMock, fuzz, truth-tables, soak, mock_uhd/, TSan & Web
│   ├── loopback/                  GPRF + hot-cal, BT + SigMF, Wi-Fi MIMO/Mask, LTE, NR5G & Multi-DUT
│   └── e2e/                       Live TCP/HiSLIP/Web E2E, golden vectors, protocol fuzzer & modular static arch gate
└── docs/
    ├── architecture/              Module map, generated light/dark SVG diagram, viewer & design specs (EN / ZH)
    ├── theory/                    First-principles PHY demodulation theory + C++23 walkthrough (EN / ZH)
    └── user-guide/                Interactive SCPI-1999 & HiSLIP 1.1 command reference (EN / ZH)
```

</details>

## 🔌 SCPI and VISA control

Any VISA stack (PyVISA, NI-VISA, Keysight IO Libraries) or a plain TCP client can connect:

| Transport | Default port | VISA resource string |
|---|---|---|
| **HiSLIP 1.1** (IVI-6.1) | `4880` | `TCPIP::<host>::hislip0::INSTR` |
| **Raw socket** | `5025` | `TCPIP::<host>::5025::SOCKET` |
| **Per-station socket** | `--inst-base-port` | `TCPIP::<host>::<port>::SOCKET` (one per `INST<n>`) |
| **Web Console** | `8080` | <http://127.0.0.1:8080> (starts read-only; unlocking write control can require `--web-token`) |

| Subtree | Most-used commands |
|---|---|
| **System** | `*IDN?` · `*RST` · `*OPC?` · `SYST:ERR?` · `SYST:STD:LIST?` · `SYST:LOG:STAT ON\|OFF` |
| **Analyzer / generator** | `VSA:FREQ` · `VSA:SRAT` · `VSA:REFL` · `VSA:CHAN` · `VSG:POW` · `VSG:WAVE:LOAD` · `VSG:PLAY:STAT` |
| **Calibration** | `CAL:VSA:MEAS?` · `CAL:VSG:MEAS?` · `CAL:COMM` · `CAL:STAT?` |
| **Routing &amp; multi-DUT** | `ROUT:FIXT` · `ROUT:<port>:LOSS:TABL` · `ROUT:INST<n>:BIND` · `ROUT:INST:PAR:RUN?` |
| **Standards** | `GPRF:*` · `BT:*` · `WIFI:*` · `LTE:*` · `NR5G:*` · `ZIGB:*` (plugin) |

<details>
<summary><b>Extended command reference</b></summary>

<br />

| SCPI subtree | Representative commands |
|---|---|
| **System &amp; logging** | `*IDN?`, `*RST`, `*OPC?`, `SYSTem:ERRor?`, `SYSTem:INSTance?`, `SYSTem:STD:LIST?`, `SYSTem:LOG:STATe ON\|OFF`, `SYSTem:LOG:LEVel`, `SYSTem:LOG:DIRectory`, `SYSTem:LOG:ROTate` |
| **Hardware &amp; Multi-DUT** | `HW:LIST?`, `HW:CAPabilities?`, `ROUTe:INSTance?`, `ROUTe:FIXTure <id>`, `ROUTe:FIXTure:LIST?`, `ROUTe:<PORT\|VSA<n>\|VSG<n>>:LOSS:TABLe <f1>,<l1>[,...]`, `ROUTe:<PORT>:LOSS:ADD`, `ROUTe:<PORT>:LOSS? [<freq>]`, `ROUTe:INST<n>:BIND`, `ROUTe:INST<n>:CONF`, `ROUTe:INST:PAR:RUN?` |
| **Atomic calibration** | `CALibration:VSA:LOSS`, `CALibration:VSA:MEASure? <sg_dbm>[,<loss_db>[,<gain_db>]]` (returns `,SATURATED,<max_gain>` at knee without halting), `CALibration:VSG:LOSS`, `CALibration:VSG:CW`, `CALibration:VSG:MEASure?`, `CALibration:FREQuency:MEASure?`, `CALibration:IQDC`, `CALibration:TXIQdc`, `CALibration:COMMit`, `CALibration:ACTivate`, `CALibration:STATus?` |
| **VSA / VSG &amp; SigMF** | `VSA:FREQuency`, `VSA:SRATe`, `VSA:BANDwidth`, `VSA:REFLevel`, `VSA:GAIN [<db>\|AUTO]`, `VSA:GAIN:EFFective?`, `VSA:TRIGger:SOURce`, `VSA:TRIGger:LEVel`, `VSA:LOSS <db\|AUTO>`, `VSA:LOSS:EFFective?`, `VSA:CAPTure:TIME`, `VSA:CAPTure:COUNt`, `VSA:MASK:STITch`, `VSA:MASK:AGAIn`, `VSG:FREQuency`, `VSG:POWer`, `VSG:GAIN [<db>\|AUTO]`, `VSG:GAIN:EFFective?`, `VSG:CHANnels`, `VSG:LOSS <db\|AUTO>`, `VSG:LOSS:EFFective?`, `VSG:WAVEform:LOAD`, `VSG:WAVEform:GENerate`, `VSG:PLAY:COUNt`, `VSG:PLAY:STATe` |
| **Standards (dynamic)** | `GPRF:*`, `BT:*`, `WIFI:*` (`WIFI:MASK:STIT?`), `LTE:*` (`LTE:CC<n>:*`, `LTE:MASK:STIT?`), `NR5G:*` (`NR5G:CC<n>:*`, `NR5G:MASK:STIT?`), `ZIGB:*` (external C-ABI plugin) |

The full reference, with every parameter, recipe, and error code, lives in the **[SCPI manual](docs/user-guide/scpi_manual_en.html)** ([中文](docs/user-guide/scpi_manual_zh.html)).

</details>

## 💻 Platforms and hardware

| Platform | Compiler &amp; acceleration | Installers (CPack) |
|---|---|---|
| **macOS** (Apple Silicon / Intel) | Apple Clang 17+ · NEON + FFTW3 (`vDSP` fallback) | `.pkg` · `.tar.gz` |
| **Linux** (x86_64 / ARM64) | GCC 13+ / Clang 17+ · AVX2 / NEON + FFTW3 | `.deb` · `.rpm` · `.tar.gz` |
| **Windows** (x64) | MSVC 2022 19.36+ · AVX2 + FFTW3 | NSIS `.exe` (adds to `PATH`) · `.zip` |

| | USRP B200 | USRP X410 + ZBX |
|---|---|---|
| Frequency range | 70 MHz – 6.0 GHz | 1 MHz – 7.2 GHz |
| Coherent bandwidth | 56 MHz | 400 MHz per channel |
| Channels | 1×1 SISO | Up to 4×4 MIMO or 4 DUTs in parallel |
| Single-shot cellular | LTE 1.4–20 MHz, 2CC 40 MHz · NR up to 40 MHz | NR 100 MHz · 2CC 200 MHz CA |
| Wideband masks | Auto-stitched in 2+ segments | 3-segment 960 MHz Wi-Fi 7 mask |

Build native installers for the current platform:

```bash
cpack --config build/default/CPackConfig.cmake -B build/packages
```

SigMF waveforms, `astrolabe_cal.db`, log formats, SCPI / HiSLIP wire formats, and `plugin_abi.h` v1 are identical on all three operating systems.

## 🧪 Testing

`ctest` runs **28 suites**: 23 GoogleTest/GMock unit, loopback, fuzz, spec truth-table, soak, and offline mock-UHD suites, plus 5 Python suites covering live TCP/HiSLIP/Web E2E, external golden vectors, concurrent protocol fuzzing, and the exhaustive static architecture gate.

| Preset | What it checks |
|---|---|
| `default` / `debug` | Release / Debug build with the full CTest suite on the Virtual USRP |
| `tsan` | ThreadSanitizer: sockets, VSG stop, logger, and hot-calibration races |
| `asan-ubsan` | AddressSanitizer + UndefinedBehaviorSanitizer |
| `coverage` | LLVM source coverage |
| `fallback-fft` | The non-FFTW3 `vDSP` / native FFT path |
| `uhd-release` | Physical Ettus UHD backend (requires `libuhd` 4.0+) |

```bash
cmake --preset tsan && cmake --build --preset tsan && ctest --preset tsan --output-on-failure
```

## 📚 Documentation

| | Guide | What's inside |
|---|---|---|
| **Understand** | [Architecture map](docs/architecture/README.md) | CMake target map, runtime data paths, ABI and license boundaries |
| | [Architecture diagram viewer](docs/architecture/astrolabe-architecture.html) | Full-size light / dark system diagram (generated by `gen_architecture_svg.py`) |
| | Detailed design ([English](docs/architecture/architecture_en.md) · [中文](docs/architecture/architecture_zh.md)) | 2D calibration, spectrum stitcher, Web Console, SCPI internals |
| | PHY demodulation theory ([English](docs/theory/demodulation_theory_en.html) · [中文](docs/theory/demodulation_theory_zh.html)) | Illustrated Wi-Fi, Bluetooth, LTE and 5G NR theory with interactive labs and C++23 walkthroughs |
| **Use** | SCPI &amp; HiSLIP manual ([English](docs/user-guide/scpi_manual_en.html) · [中文](docs/user-guide/scpi_manual_zh.html)) | Full command reference, standard parameters, recipes, error codes |
| **Extend** | [Plugin ABI header](include/astrolabe/plugin/plugin_abi.h) | Versioned pure-C contract for external standard libraries |
| | [Sample Zigbee plugin](plugins/sample_zigbee/zigbee_plugin.c) | A complete IEEE 802.15.4 O-QPSK plugin in pure C11, without any C++ |
| **Verify** | [SCPI / HiSLIP E2E](tests/e2e/test_scpi_tcp.py) · [Web Console E2E](tests/e2e/test_web_console.py) | Live end-to-end harnesses used by CTest |
| | [Packaging config](cmake/AstrolabePackaging.cmake) | macOS `.pkg`, Linux `.deb` / `.rpm`, Windows NSIS `.exe` |

## 🤝 Contributing

Issues and pull requests are welcome. Before you open a PR:

1. Read [`AGENTS.md`](AGENTS.md) for the dependency rules, code style, and size guardrails.
2. Make sure `ctest --preset default` passes, and also run the `tsan` preset if you touched threading, sockets, VSG, the logger, or calibration.
3. Keep each change focused, and ship deterministic tests with every behavior change.

## 📄 License

Astrolabe is released under the [GNU General Public License v3.0 or later](LICENSE). GPL lets it link directly against **FFTW3** (`libfftw3f`) and Ettus **UHD** (`libuhd`).

<div align="center">
<br />
<img src="assets/brand/astrolabe-mark.svg" width="28" alt="" />
</div>
