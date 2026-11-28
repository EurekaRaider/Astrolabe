# Astrolabe — SDR 射频产测主机（Manufacturing RF Test Host）架构设计方案

> **核心架构铁律**：
> 1. **零 GNU Radio 依赖**：所有同步、滤波、均衡、跟踪、EVM/DEVM/Mask 解调及波形生成均以**纯 C++23 + SIMD 原生自研**。
> 2. **低耦合、高内聚的双重物理隔离**：
>    - **硬件 + 硬件专属校准** 与 **纯软件算法（DSP / 解调 / 波形生成）** 通过标准化基带契约（`CalibratedIqBurst` / `IdealBasebandWaveform`）彻底解耦——替换或新增任何 SDR 硬件及其专属校准数学模型，**解调算法与协议代码零修改**；
>    - **`libuhd`（GPLv3）独立编译/插件隔离**，保证主仓库核心引擎、DSP、校准、SCPI 与仿真后端 100% 保持 **MIT License** 纯净。

---

## 1. 一句话看懂系统设计（高内聚、低耦合的分工）

把 **Astrolabe** 想象成一座模块化设计的**高速精密射频检测工厂**：

1. **接单前台（`astrolabe_scpi`）**：负责 SCPI-1999 文本解析、路由与 TCP Raw Socket / HiSLIP 通信，不关心底层是哪台硬件、也不知道有哪些通信制式（全部靠注册表动态挂接）。
2. **相机机身 + 专属镜头矫正（`hal/*` = `IRfDevice` + `IHardwareCalibrator`）**：每一种硬件后端（Virtual USRP、B200、X410 或未来的自定义板卡）把**硬件控制**与**该硬件专属的校准算法/模型**内聚在自己的后端模块里，对外永远只吐出**已经扣除增益、直流偏置、IQ 失真、频偏和线损的“标准物理单位纯净基带 IQ（$\sqrt{\text{mW}}$）”**。
3. **无锁热切换记忆库（`astrolabe_cal`）**：用本地 SQLite3 WAL 以“信封 + 可扩展模型载荷（Envelope + Payload）”持久化任意硬件的校准参数，并通过跨平台无锁 Epoch-RCU 快照（`AtomicSnapshot`）在 `CAL:COMMIT` 时**原子热切换、零重启生效**。
4. **纯数学高速算力引擎（`astrolabe_dsp`）**：跨平台 SIMD（ARM64 NEON / x86 AVX2 / AVX-512 / Highway）、可插拔 FFT（Apple vDSP / PocketFFT / 可选 MKL/IPP）、突发包络触发器与**自适应分段频谱拼接引擎（`SegmentedSpectrumStitcher`）**。
5. **可插拔制式算法卡槽（`standards/*` + C-ABI 动态插件桥）**：`GPRF`、`Bluetooth`、`Wi-Fi` 以及未来的 `4G/5G`、`Zigbee` 只面对纯净的标准基带 IQ 工作，**完全感知不到硬件型号与校准实现细节**。

---

## 2. 强制边界：硬件/校准与纯软件算法的彻底解耦

为了让架构在代码与构建层面上“**强制低耦合**”（而不是停留在口头规范），CMake 将系统拆分为独立的单向依赖库：

```mermaid
flowchart TB
    APP["可执行程序: astrolabe-host / astrolabe-wavegen"]

    SCPI["astrolabe_scpi (SCPI-1999 解析 / 路由器 / TCP Raw Socket & HiSLIP 1.1)"]
    CORE["astrolabe_core (零拷贝内存池 / 无锁队列 / 线程池 / VSA&VSG 调度 / 注册表)"]
    CAL["astrolabe_cal (SQLite3 WAL 通用仓储 + 跨平台 Epoch-RCU 快照)"]
    DSP["astrolabe_dsp (SIMD / 可插拔 FFT / 触发 / 分段频谱拼接)"]

    subgraph PureStandards["纯软件算法层 — 仅依赖标准基带契约 CalibratedIqBurst (永不感知硬件与校准实现)"]
        STD_GPRF["astrolabe_std_gprf (CW 功率 / 频偏 / 信道功率)"]
        STD_BT["astrolabe_std_bt (BR / EDR / BLE 1M & 2M)"]
        STD_WIFI["astrolabe_std_wifi (11b / a / g / n / ac / ax / be)"]
        ABI["C-ABI 动态插件桥 (.so / .dylib / .dll -> 蜂窝 / Zigbee)"]
    end

    subgraph HardwareFrontends["硬件 + 硬件专属校准边界层 — 新增板卡只需新增此层插件"]
        HAL_SIM["astrolabe_hal_virtual (VirtualRfDevice + VirtualCalibrator + 信道损伤仿真)"]
        HAL_UHD["astrolabe_hal_uhd (可选独立隔离编译: B200 / X410 + UhdCalibrator)"]
        HAL_NEW["未来新硬件 (如 ADRV9009 / 自研板卡 + 专属多级校准算法)"]
    end

    APP --> SCPI
    APP --> CORE
    APP --> PureStandards
    APP --> HardwareFrontends

    SCPI --> CORE
    CORE --> CAL
    CORE --> DSP

    STD_GPRF --> DSP
    STD_GPRF --> CORE
    STD_BT --> DSP
    STD_BT --> CORE
    STD_WIFI --> DSP
    STD_WIFI --> CORE
    ABI --> CORE

    HAL_SIM --> CORE
    HAL_SIM --> CAL
    HAL_UHD -.->|"可选独立编译隔离 GPLv3"| CORE
    HAL_UHD -.-> CAL
    HAL_NEW -.-> CORE
    HAL_NEW -.-> CAL
```

### 2.1 “纯净基带契约”（`CalibratedIqBurst` 与 `IdealBasebandWaveform`）
这是隔开“硬件世界”与“算法世界”的唯一契约：

- **RX 方向（`CalibratedIqBurst`）**：
  - 硬件后端在把样本交给 `VSA` 管线之前，由其自带的 `IHardwareCalibrator` 通过当前活跃的 RCU 快照完成硬件专属修正（DC 扣除、IQ 不平衡矩阵、通带平坦度 FIR、增益绝对标定、外部治具线损补偿与频偏 PPM 标注）。
  - 样本单位统一为 **DUT 参考面上的 $\sqrt{\text{mW}}$（Root-Milliwatt）**：任意解调算法计算绝对功率（dBm）永远只是纯粹的数学公式：
    $$P_{\text{dBm}} = 10 \log_{10}\!\left(\frac{1}{N}\sum_{n=0}^{N-1} |x[n]|^2\right)$$
  - 算法层**完全不需要知道** USRP 的增益表、ADC 满量程电压、B200/X410 差异、还是未来某块板卡用 3 级数控衰减器加温度多项式补偿。
- **TX 方向（`IdealBasebandWaveform`）**：
  - 波形生成器只输出归一化 RMS = 1.0 的理想基带复数采样、采样率与 PAPR 元数据。
  - 硬件后端与它的 `IHardwareCalibrator` 自行决定如何配置模拟增益、数字缩放、TX IQ/DC 预补偿以及是否卸载到 X410 RFNoC Replay。

### 2.2 可扩展硬件校准持久化（Envelope + Payload）
为了兼容未来任意新硬件的全新校准模型，`astrolabe_cal.db` 不写死 B200/X410 的字段，而是采用**通用信封 + 硬件自解释模型载荷**：
- `cal_records(record_id, backend_type, device_serial, model_type, version, created_utc, is_active, payload_format, payload_blob)`：数据库只负责事务落盘、版本号与激活状态；`payload_blob` 的编码/解码与物理补偿计算完全内聚在各硬件对应的 `IHardwareCalibrator` 内。
- `fixture_path_loss(port_id, fixture_id, freq_hz, loss_db)`：外部治具/射频线损属于硬件之外的测试夹具属性，跨所有硬件复用。
- **零重启原子热生效**：`CAL:COMMIT` 事务落盘后，由对应 `IHardwareCalibrator` 编译出不可变内存快照 `ICalibrationSnapshot`，通过跨平台无锁 Epoch-RCU 容器（`AtomicSnapshot`）瞬间替换指针；当前正在解调的脉冲无感完成，下一包立即按新校准生效，零重启、零热路径互斥锁。

### 2.3 动态范围双端守护（Hardware × Signal Dynamic Range Guard）
在不破坏“硬件与算法解耦”的前提下，防止信号过载削波或被底噪淹没而输出错误数据：
- **硬件 HAL 侧**只声明自身物理动态包络（`rx_max_peak_input_dbm` 峰值上限、`rx_noise_figure_db` 噪声系数、`rx_instantaneous_dr_db` 瞬时 ADC 动态范围、`typical_evm_floor_db` 底噪极限以及实时 `is_saturated` 削波标志）；
- **标准算法侧**只声明信号自身特性（`SignalCharacteristics`：峰均比 `papr_db`、占用带宽 `occupied_bw_hz`、最低信噪比 `min_required_snr_db`、目标 EVM 底噪要求）；
- **`HostEngine` 两级校验**：采集前预检（配置参考电平 + PAPR 是否超过硬件上限、硬件 EVM 底噪能否支撑该高阶调制）+ 采集后实测校验（是否 ADC 饱和削波、实测电平是否跌破热噪声或 ADC 量化动态底噪）。一旦越界，立即向 SCPI 错误队列压入标准 IEEE 488.2 **`-222`** 精确报错及调参建议，供调用方通过 `SYSTem:ERRor?` 读取。

---

## 3. 硬件能力边界与自适应分段频谱拼接（B200 vs. X410）

| 维度 | USRP B200 | USRP X410 + ZBX | Virtual USRP（仿真替身） |
| :--- | :--- | :--- | :--- |
| **射频通道数** | 1 TX / 1 RX（SISO） | 最多 4 TX / 4 RX（MIMO / Multi-DUT） | 可配置 1x1 ~ 4x4 |
| **频率范围** | 70 MHz – 6.0 GHz | 1 MHz – 7.2 GHz | 任意配置 |
| **单次瞬时带宽（相参 EVM）** | 56 MHz（覆盖 20/40 MHz） | 400 MHz / 通道（覆盖 320 MHz 11be） | 任意配置 |
| **Spectral Mask 测量跨度** | **自动拆段重叠拼接**（如拆左/右两半或多段测 80 MHz+ Mask） | 20/40/80 MHz 单次直出；160/320 MHz（480~960 MHz 跨度）自动多段拼接 | 完整支持多段 LO 切换仿真 |
| **ARB 波形播放加速** | 主机 RAM 零拷贝 DMA 流式发送 | 优先 UHD 原生 RFNoC Replay 零主机 CPU 发包 | 内存直接回环至虚拟 RX |

### 自适应分段频谱拼接引擎（`SegmentedSpectrumStitcher`）
- **自动规划**：根据 `目标频谱跨度` 与硬件声明的 `usable_flat_bw_hz`（通常取最大带宽中间 75%~80% 平坦区），自动决定单次捕获、拆左右两半（如 56 MHz 硬件测 80 MHz 信号拆左 40 MHz + 右 40 MHz），或拆 $N$ 段重叠子带（覆盖 3 倍带宽的完整 IEEE 802.11 SEM 模板）。
- **5 项无缝拼接保护**：① 边缘滚降裁切与重叠拼接；② UHD 数字 LO 偏置避开中心直流毛刺；③ 每段独立查询 RCU 校准快照防止拼接缝台阶，并支持带外裙边自动提增益（Segment Auto-Gain）压低底噪；④ 带内段 RF 包络触发 + 远端带外段支持外触发/周期定时门控/Max-Hold；⑤ 全段严格对齐同一 100 kHz RBW 频率网格。

---

## 4. 高并发零拷贝数据面与 C++23 性能设计

1. **64B 缓存行对齐预分配内存池（`AlignedSlabPool`）**：采集与解调热路径零 `malloc`/`new`，全程 `std::span<std::complex<float>>` 零拷贝传递。
2. **无锁 SPSC 队列 + 工作窃取线程池**：UHD 采集线程抓取第 $k+1$ 包的同时，DSP 线程池并行解调第 $k$ 包，最大化压低多包平均测试的产线 Takt Time。
3. **跨平台原生 SIMD（`dsp/simd_ops.hpp`）**：编译期自适应 ARM64 NEON（macOS Apple Silicon / ARM Linux）、x86 AVX2/AVX-512 及标量回退，单遍循环融合完成复数转换、DC/IQ/幅度校准与能量统计。
4. **可插拔 FFT 接口（`IFftBackend`）**：macOS 自动启用系统原生 Accelerate `vDSP`，Linux/Windows 默认使用内置宽松协议混合基数 FFT，并预留挂载 PocketFFT / Intel IPP / oneMKL 接口。

---

## 5. 各通信制式规划（纯 C++23 原生自研）

- **Phase 1 — GPRF（通用射频）**：门控 RMS/Peak 功率、PAPR、亚赫兹级 CW 频偏（加窗 FFT 谱峰插值 + 去卷绕相位线性回归）、信道功率、CW/多音生成。
- **Phase 2 — SigMF 波形引擎与 Bluetooth（BR / EDR / BLE 1M & 2M）**：合规白化/CRC/高斯/RRC 成形波形生成与精准 N 包播放（测 PER），以及功率、ACP、20 dB 带宽、$\Delta f_1/\Delta f_2$、ICFT、频漂、RMS/Peak/99% DEVM 全套解调（预留 BLE Coded）。
- **Phase 3 — Wi-Fi 11b / a / g / n / ac + MIMO + 分段频谱拼接**：11b DSSS/CCK + 统一可配置 OFDM 引擎 + 2x2/4x4 MIMO 信道估计与 ZF/MMSE 均衡 + 导频 CPE/SCO 跟踪 + BCC/LDPC 波形编码 + 分段 Spectral Mask。
- **Phase 4 — Wi-Fi 6/7 (11ax / 11be 320 MHz 4096-QAM) + Multi-DUT + HiSLIP + C-ABI 动态插件示范（如 Zigbee）**。

---

## 6. SCPI-1999 协议接口规范（摘要）

默认同时监听 **TCP Raw Socket（端口 `5025`）** 与 **IVI-6.1 HiSLIP 1.1（端口 `4880`）**（直接兼容 `TCPIP::<host>::5025::SOCKET` 与 `TCPIP::<host>::hislip0::INSTR` 的 PyVISA / NI-VISA / 原生 Socket）：

- 通用：`*IDN?`、`*RST`、`*OPC?`、`SYSTem:ERRor?`、`SYSTem:STD:LIST?`
- 高性能日志（默认关闭，24 小时自动切分）：`SYSTem:LOG:STATe ON|OFF`、`SYSTem:LOG:LEVel DEBUG|INFO|WARN|ERROR`、`SYSTem:LOG:DIRectory "<path>"`、`SYSTem:LOG:STATus?`、`SYSTem:LOG:ROTate`
- 硬件、线损与 Multi-DUT 路由：`HW:LIST?`、`HW:CAPabilities?`、`ROUTe:PORT1:LOSS:ADD <freq>,<loss_db>`、`ROUTe:PORT1:LOSS:CLEar`、`ROUTe:INST<n>:BIND <ch>`、`ROUTe:INST<n>:CONF <std>,<freq>,<bw>,<ref>`、`ROUTe:INST:LIST?`、`ROUTe:INST:PAR:RUN?`
- 校准热生效：`CALibration:RX:POINt <freq_hz>,<gain_db>,<golden_dbm>`、`CALibration:TX:POINt <freq_hz>,<gain_db>,<measured_dbm>`、`CALibration:FREQ:PPM <ppm>`、`CALibration:COMMit`、`CALibration:STATus?`
- VSA/VSG：`VSA:FREQuency`、`VSA:SRATe`、`VSA:BANDwidth`、`VSA:REFLevel`、`VSA:CAPTure:TIME`、`VSA:MASK:STITch`、`VSG:FREQuency`、`VSG:POWer`、`VSG:PLAY:STATe`、`VSG:WAVEform:LOAD`
- 制式子树（内置 + C-ABI 动态加载）：`GPRF:*`、`BT:*`、`WIFI:*`（支持 11b/a/g/n/ac/ax/be 320 MHz 4096-QAM 4x4 MIMO）、`ZIGB:*`（示例 C-ABI `.dylib`/`.so`/`.dll` 插件，后续可热扩展 `NR5G:` 等）
