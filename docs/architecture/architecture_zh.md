# Astrolabe — SDR 射频产测主机（Manufacturing RF Test Host）架构设计文档

> **核心架构铁律**：
> 1. **零 GNU Radio 依赖**：所有同步、滤波、均衡、跟踪、EVM/DEVM/Mask 解调及波形生成均以**纯 C++23 + SIMD 原生自研**；FFT 默认集成多线程安全的 **FFTW3 (`libfftw3f`)** 单精度 SIMD 后端（无库时自动回退至 Apple Accelerate `vDSP` 或内置 Radix-2 + Bluestein FFT）。
> 2. **低耦合、高内聚的物理隔离（GNU GPLv3）**：
>    - **硬件 + 硬件专属校准** 与 **纯软件算法（内置制式 + 外部 C-ABI 动态插件）** 通过标准化基带契约（`CalibratedIqBurst` / `IdealBasebandWaveform`）彻底解耦——替换或新增任何 SDR 硬件及其专属校准数学模型，**解调算法与协议代码零修改**；
>    - 项目采用 **GNU GPLv3 (`GPL-3.0-or-later`)** 开源协议，直接兼容 **FFTW3 (`libfftw3f`)** 与可选编译挂载的 **Ettus `libuhd`**。

---

## 1. 系统全貌（高内聚、低耦合的八大角色）

把 **Astrolabe** 想象成一座模块化设计的**高速精密射频检测工厂**：

1. **仪表协议前台（`astrolabe_scpi`）**：负责 SCPI-1999 文本解析、模块化命令路由、IEEE 488.2 错误队列、受管 Raw TCP Socket（`:5025` 及可选独立工站端口 `INST1..INST4`）与原生 **IVI-6.1 HiSLIP 1.1**（`:4880`，支持子地址路由如 `hislip1` / `INST<n>` 与 `AsyncDeviceClear` 纪元保护），并通过线程安全的只读快照与状态变更事件流为 Web 控制台供数。
2. **嵌入式离线 Web 控制台（`astrolabe_web` + `web/`）**：默认监听 `:8080`，提供零外部构建依赖的嵌入式离线中英双语 SPA、REST 控制 API、SSE 实时推送以及紧凑二进制迹线流（`ASPC` / `ATDM` / `ACNS`），默认只读锁防误操并内置 CSRF / DNS-Rebinding 防护。
3. **调度中枢（`astrolabe_engine`）**：模块化 `HostEngine` 统一编排 VSA 采集（`RF_BURST` 触发、有界信号量背压的多包并发平均流水线）、序列化 VSG 播放与瞬时急停、双向动态范围守护、分段频谱拼接、多工站 RX 通道/本振仲裁以及共享本振多相 DDC 并行测试；对具体硬件型号和具体通信制式零硬编码依赖。
4. **硬件机身 + 专属校准（`hal/*` = `IRfDevice` + `IHardwareCalibrator`）**：每种硬件后端（Virtual USRP B200/X410、Ettus UHD B200/X410 或未来自定义板卡）把**射频驱动**与**该硬件专属校准数学模型**内聚在同一后端模块中，对外永远只吐出已完成校准的 **DUT 参考面 $\sqrt{\text{mW}}$ 纯净基带 IQ**。
5. **无锁热切换校准仓储（`astrolabe_cal`）**：使用本地 SQLite3 WAL（`astrolabe_cal.db`）以“通用信封 + 自解释模型载荷（Envelope + Payload）”持久化任意硬件的 2D 校准表、治具多端口线损及当前激活治具设置；`CAL:COMMIT` 时编译不可变快照并通过无锁 Epoch-RCU 容器（`AtomicSnapshot<T>`）**原子热切换、零重启生效**。
6. **纯数学高速算力底座（`astrolabe_dsp`）**：跨平台 SIMD（`ARM64-NEON` / `x86-AVX2` / `Scalar-C++23`）、锚定复数 NCO 频移、SIMD 实系数 FIR（RRC / Blackman 低通）、**FFTW3 / vDSP / Native** 多后端 FFT、亚赫兹 CW 频偏估计器及**自适应分段频谱拼接引擎（`SegmentedSpectrumStitcher`）**。
7. **离线波形编解码（`astrolabe_waveform`）**：原生 **SigMF v1.2**（`.sigmf-meta` + `.sigmf-data`，支持 `cf32_le` 与 `ci16_le`）及原始交错 IQ 二进制编解码，供 `astrolabe-wavegen` 与 `astrolabe-host` 共享。
8. **可插拔纯基带制式层（`standards/*` + `astrolabe_plugin`）**：内置 `GPRF`、`Bluetooth`、`Wi-Fi (11b–11be)`、`3GPP LTE`、`5G NR (FR1)` 及通过纯 C11 `plugin_abi.h` v1 动态挂载的外部插件（示范：`plugins/sample_zigbee`），全部只面对标准基带契约工作，永不感知硬件与校准细节。

---

## 2. 强制边界：无环依赖图（DAG）与核心契约

CMake（`CMakeLists.txt`）将系统拆分为 18 个静态/动态库与 2 个可执行程序，以构建级单向依赖强制保证模块边界不被破坏：

```mermaid
flowchart TB
    HOST["astrolabe-host (守护进程: SCPI / HiSLIP / Web / VSA / VSG)"]
    WGEN["astrolabe-wavegen (离线波形生成与 SigMF 检视 CLI)"]

    WEB["astrolabe_web (嵌入式 HTTP/1.1 + SSE + ASPC/ATDM/ACNS 二进制迹线 :8080)"]
    SCPI["astrolabe_scpi (SCPI-1999 解析 / 模块化路由 / 受管 TCP & HiSLIP 1.1)"]
    ENG["astrolabe_engine (HostEngine: VSA/VSG 调度 / 双向守护 / Multi-DUT DDC)"]
    PLUGIN["astrolabe_plugin (StandardRegistry + ScpiParamRule + C-ABI 插件加载器)"]
    CAL["astrolabe_cal (SQLite3 WAL: cal_records + fixture_path_loss + host_settings)"]
    WAVE["astrolabe_waveform (SigMF v1.2 cf32_le / ci16_le 编解码)"]
    DSP["astrolabe_dsp (NEON/AVX2 SIMD / FIR / 多相重采样 / FFTW3+vDSP+Native FFT / 频谱拼接)"]
    CORE["astrolabe_core (64B 对齐内存池 / SPSC / 线程池 / Epoch-RCU / 24h 异步日志)"]

    subgraph PureStandards["纯基带算法层 — 仅依赖 core + plugin + dsp (+ 3gpp_common) (零 HAL / Cal 耦合)"]
        STD_GPRF["astrolabe_std_gprf (CW / 双音 / 多音 / 门控与信道功率 / 亚赫兹频偏)"]
        STD_BT["astrolabe_std_bt (BR / EDR2 / EDR3 / BLE 1M & 2M & Coded S2/S8)"]
        STD_WIFI["astrolabe_std_wifi (11b / a / g / n / ac / ax / be 320M 4096-QAM 4x4 MIMO)"]
        STD_3GPP["astrolabe_std_3gpp_common (Gold/ZC / CRC / PAM LLR / Annex F EVM / SEM / 2CC CA)"]
        STD_LTE["astrolabe_std_lte (1.4-20M + 2CC 40M / PUSCH/PUCCH/PRACH/SRS / TBCC + Turbo)"]
        STD_NR["astrolabe_std_nr (FR1 5-100M + 2CC 200M / SCS 15/30/60k / Polar + QC-LDPC)"]
        ABI["外部纯 C11 插件 (.dylib / .so / .dll -> sample_zigbee)"]
    end

    subgraph HardwareFrontends["硬件 + 专属校准层 — 仅依赖 core + dsp (零制式 / SCPI 耦合)"]
        HAL_COM["astrolabe_hal_common (共享 2D/按频段线性校准与 VSA/VSG 动态范围守护)"]
        HAL_SIM["astrolabe_hal_virtual (Virtual B200/X410 + VirtualCalibrator + 零拷贝回环)"]
        HAL_UHD["astrolabe_hal_uhd (可选 ASTROLABE_ENABLE_UHD=ON: libuhd B200/X410)"]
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

### 2.1 “神圣基带契约”（`CalibratedIqBurst` 与 `IdealBasebandWaveform`）

这是隔开“硬件世界”与“算法世界”的唯一接口契约：

- **RX 方向（`CalibratedIqBurst`）**：
  - 硬件后端在把样本交给 `VSA` 管线之前，由其自带的 `IHardwareCalibrator` 读取当前无锁 RCU 校准快照，依次完成：
    1. 直流偏置扣除（DC Offset）与按通道 2×2 IQ 不平衡逆矩阵修正（`compute_iq_compensation_matrix`）；
    2. 按通道 2D `(freq_hz, gain_db)` RX 功率偏置与外部治具线损的幅度标定（以上 1–2 步融合在 SIMD 函数 `dsp::apply_rx_linear_cal_inplace()` 中单遍完成）；
    3. 基于参考晶振标定值 `freq_ppm` 的复数 NCO 频偏补偿（`dsp::frequency_shift_inplace()`）。
  - 样本采用通道主序（Channel-Major）连续排布，单位统一为 **DUT 参考面上的 $\sqrt{\text{mW}}$（Root-Milliwatt）**，任意解调算法计算绝对功率（dBm）永远是纯数学公式：
    $$P_{\text{dBm}} = 10 \log_{10}\!\left(\frac{1}{N}\sum_{n=0}^{N-1} |x[n]|^2\right)$$
  - 算法层**完全不需要知道** USRP 增益表、ADC 满量程电压、B200/X410 硬件差异或未来任意板卡的非线性校准结构。
- **TX 方向（`IdealBasebandWaveform`）**：
  - 波形生成器只输出归一化 RMS = 1.0 的理想基带复数采样、采样率、占用带宽与 PAPR 元数据。
  - 硬件后端及其 `IHardwareCalibrator` 自行根据目标功率与治具线损求解 2D TX 模拟增益，计算高 PAPR 数字回退（UHD 端使用 `0.85 / max(1.0, peak_mag)` 防止 DAC 削波）与残余数字缩放，施加按通道 TX IQ/DC 预失真与 TX PPM 预补偿，并以 4,096 样点分块流式发送（支持按通道 `ch_stop_epoch` 毫秒级急停与显式 EOB 静音包）。

### 2.2 可扩展 2D 校准仓储、自动饱和膝点检测与热生效

`astrolabe_cal`（`src/cal/sqlite_calibration_store.cpp`、`sqlite_fixture_store.cpp`）基于 SQLite3 WAL 模式维护 3 张核心表（`astrolabe_cal.db`）：

- `cal_records(record_id, backend_type, device_serial, model_type, version, created_utc, is_active, payload_format, payload_blob)`（配 `idx_cal_active` 索引）：数据库只管事务落盘、版本号与激活状态；当前 Virtual/UHD 后端共用轻量级键值载荷 `payload_format = "kv_v1"`（`include/astrolabe/hal/linear_cal_codec.hpp`），内含按通道 2D `(freq_hz, gain_db)` RX/TX 功率校准表、RX/TX 线性增益上限表（`rx_ceil` / `tx_ceil`）、按通道 RX/TX IQ/DC 矩阵参数及 `freq_ppm`。
- `fixture_path_loss(port_id, fixture_id, freq_hz, loss_db)`：外部治具与射频线缆损耗跨所有硬件复用，支持分段线性频率插值。运行时线损解析遵循严格优先级链：**按通道覆盖 → 统一单次测试覆盖 → 方向专属端口（`VSA<n>`/`VSG<n>`）→ 双向共享端口（`PORT<n>`）→ 主方向端口（`VSA1`/`VSG1`）→ `PORT1` → `0.0 dB`**。
- `host_settings(key, value)`：持久化主机级配置（如跨重启保持上次选中的 `active_fixture`）。

**核心校准算法亮点（`include/astrolabe/hal/linear_cal_table.hpp`）**：
- **零热路径分配查表**：提交时将 2D 离散校准点预索引为 `IndexedCalTable2D` 与 `IndexedGainCeilingTable`，热路径查表零堆分配、零排序；TX 增益求解采用 24 步单调二分查找 `resolve_tx_gain_offset()`，收敛精度 `< 1e-5 dB`。
- **自动饱和膝点检测（Saturation Knee Detection）**：在 `CAL:VSA:MEAS?` / `CAL:VSG:MEAS?` 逐档扫描增益时，`check_and_upsert_cal_gain_point()` 自动对比同频点（±5 MHz 内）相邻低增益档位（步进 ≥ 0.5 dB）；一旦检测到偏移跳变 ≥ 1.0 dB 且实测斜率压缩 ≥ 45%（或实时 ADC 削波触发 `mark_gain_saturated()`），立即丢弃失真点、锁定该频段最大线性增益上限（`rx_ceil` / `tx_ceil`），并返回 `,SATURATED,<max_linear_gain_db>` 提示外部脚本平滑转入下一频点而无需中断整条校准流水线。
- **零重启原子热生效**：`CAL:COMMIT` 落盘后由活跃 `IHardwareCalibrator` 编译出不可变 `ICalibrationSnapshot`，经无锁 Epoch-RCU 容器 `AtomicSnapshot<T>` 瞬间切换指针——在途解调无感完成，下一包立即按新校准生效。

### 2.3 双向动态范围守护（Hardware × Signal Guardrails）

为了在不破坏“硬件与算法解耦”的前提下杜绝过载削波或底噪淹没导致的无效测值，系统在 **RX（VSA）与 TX（VSG）双向**均设有动态范围守护：

- **硬件 HAL 侧**：在 `HardwareCapabilities` 中声明自身物理边界（`rx_max_peak_input_dbm`、`rx_min/max_ref_level_dbm`、`rx_noise_figure_db`、`rx_instantaneous_dr_db`、`typical_evm_floor_db`、`rx_min/max_gain_db`、`tx_min/max_gain_db`），并在采集时输出实时 `is_saturated` 标志。
- **标准算法侧**：通过 `IStandardModule::signal_characteristics()` 声明信号特征（`papr_db`、`occupied_bw_hz`、`min_required_snr_db`、`required_evm_floor_db`）。
- **RX 两级校验 + 线性增益上限守护**：
  1. **采集前预检**（`host_engine_guardrail.cpp`）：自动增益模式下校验 `REFL` 范围、`REFL + PAPR` 是否超过峰值上限以及硬件 `typical_evm_floor_db` 能否满足目标调制的 `required_evm_floor_db`（手动指定 `VSA:GAIN` 时跳过 `REFL` 预检，转由增益上限与采集后削波校验兜底）；
  2. **采集时上限守护**：检查目标 RX 增益是否突破校准锁定的 `rx_ceil`（UHD 侧留有 `+0.55 dB` DSA 步进量化裕量）；
  3. **采集后实测校验**：检查 `is_saturated` 削波以及实测电平是否跌破热噪声/ADC 量化动态底噪。
- **TX 双向守护**（`virtual_rf_tx.cpp`、`uhd_rf_tx.cpp`）：播放前校验求解出的 TX 模拟增益是否超过校准锁定线性上限 `tx_ceil`（触发过载）以及低于 `tx_min_gain_db` 后所需数字 DAC 回退是否超过 `30 dB`（触发欠载）。任意越界均压入标准 IEEE 488.2 **`-222`**（`Signal overdriven` / `Signal underdriven`）并附带明确调参建议。

---

## 3. 硬件能力档案与自适应分段频谱拼接

`VirtualRfDevice` 内置与实体 USRP 精确对应的两套仿真档案（`virtual:b200` 与 `virtual:x410`），确保离线开发、CI 回归与实机行为一致：

| 维度 | USRP B200 (`uhd:type=b200`) | USRP X410 + ZBX (`uhd:type=x4xx`) | Virtual B200 (`virtual:b200`) | Virtual X410 (`virtual:x410`) |
| :--- | :--- | :--- | :--- | :--- |
| **射频通道数** | 1 TX / 1 RX（SISO） | 最多 4 TX / 4 RX（MIMO / Multi-DUT） | 1 TX / 1 RX（SISO） | 4 TX / 4 RX（相参 MIMO / Multi-DUT） |
| **频率范围** | 70 MHz – 6.0 GHz | 1 MHz – 7.2 GHz | 70 MHz – 6.0 GHz | 1 MHz – 7.2 GHz |
| **最大瞬时带宽 / 平坦可用带宽** | 56 MHz / 40 MHz | 400 MHz / 320 MHz | 56 MHz / 40 MHz | 400 MHz / 320 MHz |
| **最高采样率** | 61.44 MSps | 491.52 MSps | 61.44 MSps | 491.52 MSps |
| **典型 EVM 底噪极限** | 约 −38 dB | 约 −50 dB | −38 dB | −50 dB |
| **Spectral Mask 测量跨度** | 自动多段重叠拼接（如拆左/右两半测 80 MHz） | 20/40/80 MHz 单次直出；160/320 MHz（480–960 MHz 跨度）自动 3+ 段拼接 | 完整支持多段 LO 切换仿真 | 完整支持 3 段 960 MHz Wi-Fi 7 拼接仿真 |
| **ARB 波形循环播放** | 主机 RAM 4,096 样点分块 DMA 流式发送（`supports_hw_replay = false`） | 主机 RAM 4,096 样点分块 DMA 流式发送（`supports_hw_replay = false`，RFNoC Replay 待后续接线） | 零拷贝 `shared_ptr` 内存回环（`supports_hw_replay = false`） | 零拷贝 `shared_ptr` 内存回环（`supports_hw_replay = false`） |

### 自适应分段频谱拼接引擎（`SegmentedSpectrumStitcher`）

- **自动网格规划（`plan_segments`）**：依据总跨度、目标 RBW（默认 100 kHz）与硬件 `usable_flat_bw_hz`，自动选择 2 的幂次 FFT 长度（`256..32768`，使 Hann 窗等效噪声带宽 `rbw_hz = 1.5 * df` 逼近目标 RBW，最多 256 段 / 1,048,576 频点），并将每段中心本振严格对齐至 `df` 的整数倍，确保段间频点 1:1 严丝合缝。
- **无缝拼接保护机制**：
  1. **边缘裁切**：每段仅保留中心平坦通带区间 `[keep_start_freq_hz, keep_end_freq_hz]`，彻底舍弃硬件抗混叠滤波边缘滚降；
  2. **UHD 数字 LO 偏置**：实体 UHD 接收/发射自动应用 `rx_lo_off_hz` / `tx_lo_off_hz` 将本振直流毛刺移出关心通带；
  3. **每段独立 RCU 校准 + 远端自动提增益（`VSA:MASK:AGAIn`）**：各段独立查 2D 校准表避免拼接缝出现功率台阶；对远端带外裙边（`is_outer_shoulder`）自动提升最多 `+20 dB` 增益（或降低 `-20 dB` 参考电平）压低仪器底噪，同时受 `calibrated_max_rx_gain_db` 线性上限钳位防饱和；
  4. **确定性采集与 Welch 平均**：`HostEngine::capture_stitched_spectrum_with_config()` 在每一段上统一使用 `TriggerSource::Immediate` 采集，并在 `compute_segment_psd_dbm()` 内以 50% 重叠周期 Hann 窗做 Welch 平均（短于单帧时自动按有效样点数做精确 Hann 相干增益归一化后再补零）。

---

## 4. 高并发零拷贝数据面、SIMD 算力与 Multi-DUT 调度

### 4.1 核心无锁与并发原语（`astrolabe_core`）

1. **64B 缓存行对齐预分配内存池（`AlignedSlabPool<T>`）**：提供编译期 `std::is_trivially_copyable_v<T>` 校验与 RAII `Lease` 租约，用于 `HostEngine::ddc_slab_pool_`（预分配 8 块 × 262,144 `ComplexF`，杜绝 Multi-DUT DDC 热路径 `malloc`/`new`）。
2. **无锁单生产者单消费者环形队列（`SpscRingBuffer<T>`）与有界多包并行流水线**：`astrolabe_core` 提供 2 的幂次容量、64B 缓存行隔离 `head_`/`tail_` 的无锁队列原语；而在 `HostEngine::run_multi_burst_measurement()` 的 `VSA:COUNt`（2..1024 包）多包平均测量中，采集主循环通过有界 `std::counting_semaphore<1024>` 背压门限（许可数 `clamp(worker_count * 2, 2, 1024)`）向线程池并行分发解调任务，并按物理量纲（`LinearDbm`、`LinearRatioDb`、`RmsPct`、`MaxPeak`、`MinMargin`、`Discrete`、`ArithMean`）做严格物理聚合。
3. **确定性工作线程池（`ThreadPool`）**：基于 `std::mutex` + `std::condition_variable` + 共享任务队列（默认 `max(2, hardware_concurrency())` 线程），支持确定性 `shutdown_and_join()`，且在 `HostEngine` 中声明为**最后一个成员变量**，保证所有后台任务在 `ddc_slab_pool_`、`standards_`、`cal_store_` 与 `device_` 析构之前全部安全汇合。
4. **跨平台无锁 Epoch-RCU（`AtomicSnapshot<T>`）**：内置 128 个 64B 对齐固定读槽（`ReaderSlot`）+ 超过 128 并发/嵌套读者时的无锁追加链表（`OverflowSlot`），写端切换快照并在锁外按纪元安全回收旧对象。
5. **高吞吐异步日志（`AsyncLogger`）**：默认关闭（关闭态热路径仅 ~0.3 ns relaxed 原子读），可通过 SCPI 或 Web Console 在线开启；内置 8,192 条有界队列、严格按 UTC 24 小时切分（`astrolabe_YYYY-MM-DD.log`）并自动保留最近 14 个日志文件。

### 4.2 原生 SIMD 与多后端 FFT（`astrolabe_dsp`）

- **跨平台 SIMD（`src/dsp/simd_ops.cpp`、`fir_filter.cpp`）**：编译期自适应 **ARM64-NEON**、**x86-AVX2** 及 **Scalar-C++23** 三套实现。提供：
  - `apply_rx_linear_cal_inplace()`：单遍融合 DC 扣除 + 2×2 IQ/增益标定矩阵；
  - `compute_power_stats_mw()`：按 `1024` 样点分块向量化统计均值与峰值功率（兼顾精度与速度）；
  - `apply_real_window()` 与 `convolve_same_real_fir()`：SIMD 实窗加权与线性 FIR 卷积；
  - `frequency_shift_inplace()`：256 样点周期重锚定复数 NCO 频移（长包相位漂移 `< 1e-14 rad`）。
- **多后端 FFT 与频偏估计（`src/dsp/fft.cpp`、`fft_freq_estimator.cpp`）**：
  - 默认链接 **`FFTW3-Single-SIMD`**（`GlobalFftwPlanRegistry` 预热 64..8192 计划 + `thread_local` 计划镜像与 SIMD 对齐临时缓冲 `fftwf_execute_dft`，多线程并发零锁争用）；
  - 无 FFTW3 时，macOS 自动回退至 Accelerate **`vDSP`**（预热 `log2n` 6..13），Linux/Windows 回退至 **`Native-Radix2-Bluestein`**（支持任意非 2 的幂次长度）；
  - `estimate_cw_frequency_hz()` 融合加窗 FFT 谱峰插值与去卷绕相位线性回归实现亚赫兹级 CW 频偏估计。

### 4.3 Multi-DUT 并发与硬件仲裁（`astrolabe_engine`）

- **RX 通道/本振仲裁器（`capture_burst_arbitrated`）**：允许不同物理通道及不同子板/本振组并发采集；当多个工站请求同一通道或共享同一 2 通道本振/时钟组（`req_ch / 2 == act_ch / 2`）且频率/采样率/带宽冲突时，自动安全串行化。
- **`RF_BURST` 触发与可视化摘要**：开启包络触发时自动拉长采集窗（最高 2× 请求时长，短突发上限 50 ms / 64M 样点），用 16 样点滑窗包络锁定上升沿并保留 16 样点前置保护；每次测量均通过 `attach_capture_visuals()` 附带 1,024 桶保峰时域包络（Min/Avg/Max，约 12 KB）与轻量化 Welch 频谱供 Web 实时绘图。
- **共享本振多相 DDC 并行测试（`host_engine_multidut.cpp`）**：`build_schedule_plan()` 检查所有绑定工站是否通道互斥、采样率与增益模式一致、总宽带样本 ≤ 64M、抽取率 ≤ 256 且中心频点跨度落入 `usable_flat_bw_hz` 内；满足条件时单次宽带多通道采集后由线程池并行做 NCO 变频 + Blackman-sinc 低通抽取并分别解调，超出跨度时自动退化为安全串行执行。
- **严格锁序与按通道 TX 所有权追踪**：`HostEngine` 严格遵守 `{tx_op_mu_, cal_op_mu_} → state_mu_` 的固定加锁顺序，且波形合成在 `tx_op_mu_` 之外完成，确保紧急 `VSG:PLAY:STAT OFF` / `stop_tx_channels()` 永不被长耗时 DSP 阻塞；同时按通道维护 TX 所有权与启动序号快照（`GlobalTxOwnershipSnapshot`、`TxStopEpochs`）并提供原子停播接口（`stop_tx_channels_if_owned()`），配合 `ScpiRouter` 的原子 TX/CW 通道所有权与停泊通道恢复机制，防止并发 `VSG:PLAY`、`CAL:VSG:CW` 与 `INST<n>` 之间互相踩踏或遗留脏发射状态。

---

## 5. 已实现的通信制式与 C-ABI 插件体系

所有内置制式与示范插件均已完整实现并通过闭环回归测试（从第一性原理出发的 Wi-Fi、蓝牙、3GPP LTE 与 5G NR 解调图解、离线交互实验及逐函数 C++23 源码精读请参阅 [`docs/theory/demodulation_theory_zh.html`](../theory/demodulation_theory_zh.html)）：

- **GPRF（`astrolabe_std_gprf`）**：支持 RMS / Peak 功率、PAPR、门控/突发功率（`mode=GATED|BURST`、`gate_dbm`）、FFT 积分信道功率（`chan_bw_hz`）、亚赫兹级 CW 频偏测量，以及单位 RMS 单音 CW、双音与 3–64 音（Newman 低峰均比相位）波形合成。
- **Bluetooth（`astrolabe_std_bt`，7 个模块化源文件）**：支持 BR（1M GFSK）、EDR 2M（$\pi/4$-DQPSK）、EDR 3M（8DPSK）、BLE 1M、BLE 2M 与 BLE Coded（S=2 & S=8）；包含 Catmull-Rom 三次样条分数采样率重采样（适配 15.36/30.72/61.44 MSps 蜂窝时钟）、12 μs EDR 保护间隔容差突发检测、Welch 功率密度 / 20 dB 带宽 / ENBW 修正 ACP、$\Delta f_1/\Delta f_2$、平衡前导 ICFT、高斯 ISI 抵消频漂与漂移率、BLE Coded 8 状态 Viterbi CI 解码，以及 EDR 相对功率、$\omega_i/\omega_0$ 与 RMS/Peak/99% DEVM。
- **Wi-Fi 11b/a/g/n/ac/ax/be（`astrolabe_std_wifi`，27 个模块化源文件）**：
  - **802.11b**：1/2 Mbps Barker-11 DSSS 与 5.5/11 Mbps CCK 波形合成与解调（RRC $\alpha=0.35$、块截断 Viterbi-Viterbi 四次方 CFO 与相锁、码片 EVM/相位误差与 11b SEM）；
  - **802.11a/g/n/ac/ax/be 统一 OFDM 引擎**：20–320 MHz（最高 4096-pt FFT）、最高 4×4 相参 MIMO、BPSK 至 **4096-QAM（MCS 13）**、Partial-RU OFDMA（26–996 音）与 HE TB、盲格式识别（`L-SIG` / `HT-SIG` / `VHT-SIG-A & B` / `HE-SIG-A & B` / `U-SIG` + `EHT-SIG`）、1×/2×/4× LTF P 矩阵解耦与极坐标插值、正则化 ZF/MMSE 均衡、导频 CPE/SCO 与时钟 ppm 跟踪、BCC 打孔 Viterbi + 全部 12 组 IEEE Annex F 648/1296/1944 QC-LDPC 分层归一化最小和 BP 译码 + HE/EHT LDPC 音调映射、A-MPDU FCS-32 校验、LO 泄漏、平坦度与单段/多段拼接 SEM。
- **3GPP LTE（`astrolabe_std_lte` + `astrolabe_std_3gpp_common`，12 + 13 个模块化源文件）**：支持 FDD 与 TDD、1.4 / 3 / 5 / 10 / 15 / 20 MHz（15 kHz SCS）及带内连续 2CC 载波聚合（最高约 40 MHz，1×1 SISO）；完整实现上行 `PUSCH`（DFT-s-OFDM 最高 256-QAM + 复用 UCI）、`PUCCH`（Format 1..5）、`PRACH`（Format 0..4）与 `SRS` 解调及波形合成，同时支持下行 RMC（`R.4..R.9`、`DL_RMC_10M/20M`）与 `E-TM 1.1..3.3` 参考波形生成；内置双向咬尾卷积码（TBCC Viterbi）+ 8 状态 Max-Log-MAP QPP Turbo CRC-24A 误块率（BLER）校验、3GPP TS 36.101 Annex F 高低双窗 EVM、IQ 原点偏置、部分 RB 带内杂散、99% OBW、ACLR、TDD ON/OFF 时间模板与分段拼接 SEM（`LTE:MASK:STIT?`）。
- **5G NR FR1（`astrolabe_std_nr` + `astrolabe_std_3gpp_common`，12 + 13 个模块化源文件）**：支持 FDD 与 TDD、5–100 MHz（`SCS = 15 / 30 / 60 kHz`，含 RedCap）及带内连续 2CC 载波聚合（最高 200 MHz，1×1 SISO）；完整实现上行 `PUSCH`（CP-OFDM 与 DFT-s-OFDM $\pi/2$-BPSK..256-QAM + 复用 UCI）、`PUCCH`（Format 0..4）、`PRACH`（`0..3`、`A1..C2`）与 `SRS`（Comb-2/4）解调及波形合成，同时支持下行 RMC 与 `NR-FR1-TM1.1..3.3` 参考波形生成；内置双向 CA-SCL Polar + BG1/BG2 分层归一化最小和 QC-LDPC BLER 校验、3GPP TS 38.521-1 Annex F 高低双窗 EVM、UTRA/NR ACLR、TDD ON/OFF 时间模板与分段拼接 SEM（`NR5G:MASK:STIT?`），非 30.72M 族采样率自动经多相 Kaiser `RationalResampler` 无损重采样。
- **外部 C-ABI 动态插件（`astrolabe_plugin` + `plugins/sample_zigbee`）**：通过 `include/astrolabe/plugin/plugin_abi.h`（`ASTROLABE_PLUGIN_ABI_VERSION == 1u`）在运行时经 `--plugins-dir` 动态加载 `.dylib`/`.so`/`.dll`；示范插件 `libastrolabe_plugin_zigbee` 以**纯 C11、零 C++ 运行时依赖**实现 IEEE 802.15.4 O-QPSK DSSS 功率、lag-1 CW / SHR 解扩频偏与 1000-chip O-QPSK EVM 测量（前缀 `ZIGB:*`）。

---

## 6. 嵌入式离线 Web 控制台（`astrolabe_web` + `web/`）

`astrolabe-host` 内置独立的轻量级 HTTP/1.1 + SSE Web 控制台（默认 `:8080`，`--web-port 0` 可关闭），面向产线调试、校准与实时信号观测设计，**运行与构建全程零外网、零 Node.js/Python 依赖**：

- **纯 CMake 静态资源嵌入**：`cmake/EmbedWebAssets.cmake` 在构建期拼接 `index.html` 与 5 个 HTML 视图片段（`web/partials/*.html`），并将全部 12 份静态资源（`index.html`、`base.css`、`app.css`、`i18n.js`、`std_tables.js`、`std_builder.js`、`api.js`、`views.js`、`plots.js`、`cellular_plots.js`、`controls.js`、`app.js`，共 17 个源码文件）编译为 C++ 字节数组嵌入可执行文件；开发期亦可通过 `--web-root <dir>` 覆盖（经路径规范化校验并阻止 `..`/符号链接逃逸，单文件上限 16 MiB）。
- **5 大功能视图**：总览（Overview）、测量结果与信号分析（Results，含频谱/时域/星座图交互画布与 CSV 导出）、仪表控制（Control）、校准与治具管理（Calibration & Fixtures）及日志与 SCPI 终端（Diagnostics），支持中英双语切换、明暗主题与 `GLOBAL` / `INST<n>` 工站切换。
- **零热路径阻塞与紧凑二进制迹线协议（`trace_encoder.cpp`）**：
  - Web 线程运行在独立受管 TCP 监听池（默认最多 32 并发连接、32 KiB 请求头上限、2 MiB 请求体上限、15 s 超时），仅读取不可变 `InstStateSnapshot` 与 `shared_ptr<const MeasurementResult>`；
  - 实时事件通过 `GET /api/v1/events`（SSE，上限 `max(4, max_clients/2)` 流、10 s 心跳、`stop()` 瞬间唤醒退出）推送；
  - 高密度绘图数据采用小端二进制帧直传浏览器 Canvas：
    - **`ASPC` v1**（40B 头 + `float32 min/max`）：保峰 Min/Max 抽稀频谱（32–4096 桶，支持服务端 `start_hz`/`stop_hz` 缩放切片）；
    - **`ATDM` v1**（48B 头 + `float32 min/avg/max`）：保峰时域包络（16–2048 桶，含触发/ADC 满量程/饱和元数据）；
    - **`ACNS` v1**（32B 头 + 载荷）：模式 `0` 分层抽样 `(I, Q)` 散点（64–8192 点），模式 `1` 稀疏 2D 余辉密度直方图（64²–256² 网格）。
- **默认只读锁与纵深安全防护**：
  - 所有变更类 REST API 默认返回 `403 CONTROL_LOCKED`，必须显式携带 `X-Astrolabe-Control: unlock`；配置 `--web-token <secret>` 后同时强制常数时间校验 `X-Astrolabe-Token`；
  - 只读锁定态下的 Web SCPI 终端（`POST /api/v1/scpi`）通过 `ScpiRouter::execute_read_only_line()` 严格限行只读查询，且绝不消耗或污染线上 ATE 的 `SYST:ERR?` 错误队列；
  - 环回绑定（`127.0.0.1` / `localhost` / `::1`）强制校验 `Host` 防 DNS-Rebinding；写请求拒绝 `Sec-Fetch-Site: cross-site`、`Origin: null` 或跨域 `Origin`；提供独立急停接口 `POST /api/v1/rf/emergency-stop` 立即静音全部射频发射。

---

## 7. 可执行程序、CLI 参数与 SCPI-1999 / HiSLIP 1.1 接口

### 7.1 命令行工具

- **`astrolabe-host`**（主测试主机）：支持 `--bind <ip>`（默认 `127.0.0.1`）、`--port <port>`（Raw TCP 默认 `5025`）、`--inst-ports <list>`（如 `5101,5102` 或 MIMO `5101:0+1,5102:2+3`）、`--inst-base-port <p>`（按通道自动分配 `INST1..INST<N>`）、`--hislip-port <port>`（默认 `4880`）、`--web-port <port>`（默认 `8080`）、`--web-token <secret>`、`--web-root <dir>`、`--device <virtual:x410|virtual:b200|uhd:...>`、`--cal-db <path>`（默认 `./astrolabe_cal.db`）、`--plugins-dir <dir>`、`--loopback`。
- **`astrolabe-wavegen`**（离线波形生成与检视 CLI）：支持 `--standard <gprf|bt|wifi|lte|nr5g|plugin>`、`--params "<k=v;...>"`、`--out <stem>`、`--encoding <cf32|fc32|ci16|sc16>`、`--export-raw <path>`、`--import-raw <path>`、`--srate <hz>`（`--sample-rate`）、`--plugins-dir <dir>` 与 `--inspect <path>`。

### 7.2 传输层加固与 SCPI-1999 命令摘要

底层 `ManagedTcpListener` 对 Raw TCP、HiSLIP 与 Web 统一提供有界会话池、Slowloris 超时防护、`SIGPIPE` 免疫与确定性关停汇合，`scpi_numeric.hpp` 统一兜底所有命令的严格有限数值与单位解析。**HiSLIP 1.1（`:4880`）** 完整支持子地址工站路由（`hislip0` 全局，`hislip1` / `INST1` / `hislip0/INST2` 定向至对应 `InstContext`）、独占/共享 `AsyncLock` 仲裁、`RMT-Delivered` / SRQ 通知以及基于清除纪元的 `AsyncDeviceClear` 竞态防护。

- **系统、制式与日志**：`*IDN?`、`*CLS`、`*RST`（在 `INST<n>` 端口/子地址仅重置本工站）、`*OPC?`、`SYSTem:ERRor?`、`SYSTem:INSTance?`、`SYSTem:STD:LIST?`、`HW:STANdards?`（`HW:LIST?` 为其兼容别名，返回已注册制式前缀列表）、`HW:CAPabilities?`、`SYSTem:LOG:STATe ON|OFF`、`SYSTem:LOG:LEVel DEBUG|INFO|WARN|ERROR`、`SYSTem:LOG:DIRectory "<path>"`、`SYSTem:LOG:STATus?`、`SYSTem:LOG:ROTate`
- **治具线损与 Multi-DUT 路由**：`ROUTe:INSTance?`、`ROUTe:FIXTure [SELect] <id>`、`ROUTe:FIXTure:LIST?`、`ROUTe:FIXTure:CLEar [<id>]`、`ROUTe:<PORTn|VSAn|VSGn>:LOSS:TABLe[?] ...`、`ROUTe:<PORT>:LOSS:ADD`、`ROUTe:<PORT>:LOSS? [<freq_hz>]`、`ROUTe:<PORT>:LOSS:CLEar [ALL]`（显式以 `-113` 拒收含糊的 `ROUT:RX/TX:LOSS` 与 `CAL:RX/TX` 防止收发方向误配）、`ROUTe:INST<n>:BIND <ch>`、`ROUTe:INST<n>:CONF <std>,<freq_hz>[,"<k=v;...>"]`、`ROUTe:INST:LIST?`、`ROUTe:INST:PAR:RUN?`
- **Host 自动校准与热生效**：`CALibration:VSA:LOSS[?] <db|AUTO>`、`CALibration:VSA:LOSS:EFFective?`、`CALibration:VSA:MEASure? <sg_dbm>[,<loss_db>[,<gain_db>]]`、`CALibration:VSA:POINt` / `OFFSet`（均支持可选 `[,<ch>]`）、`CALibration:VSG:LOSS[?] <db|AUTO>`、`CALibration:VSG:LOSS:EFFective?`、`CALibration:VSG:CW[?] ON|OFF[,<offset_hz>[,<gain_db>]]`、`CALibration:VSG:MEASure? <sa_dbm>[,<loss_db>[,<gain_db>]]`、`CALibration:VSG:POINt` / `OFFSet`、`CALibration:FREQuency:MEASure? [<expected_offset_hz>]`、`CALibration:FREQuency:PPM <ppm>`、`CALibration:IQDC` / `TXIQdc`（支持 `[,<ch>]`）、`CALibration:CLEar`、`CALibration:COMMit[?]`、`CALibration:ACTivate <ver>`、`CALibration:STATus?`
- **VSA / VSG 与 SigMF**：`VSA:FREQuency`、`VSA:SRATe`、`VSA:BANDwidth`（别名 `VSA:BW`）、`VSA:REFLevel`、`VSA:GAIN [<db>|AUTO]`、`VSA:GAIN:EFFective?`、`VSA:TRIGger:SOURce`、`VSA:TRIGger:LEVel`、`VSA:LOSS`（支持 MIMO 按通道列表与 `AUTO`）、`VSA:LOSS:EFFective?`、`VSA:CHANnels`、`VSA:CAPTure:TIME`（别名 `VSA:TIME`）、`VSA:CAPTure:COUNt`（别名 `VSA:COUNt`，1..1024）、`VSA:MASK:STITch`、`VSA:MASK:AGAIn`、`VSA:SPECtrum:STITch [<span_hz>[,<rbw_hz>][,loss_db=...]]`、`VSG:FREQuency`、`VSG:POWer`、`VSG:GAIN [<db>|AUTO]`、`VSG:GAIN:EFFective?`、`VSG:CHANnels`、`VSG:LOSS`、`VSG:LOSS:EFFective?`、`VSG:WAVEform:LOAD`、`VSG:WAVEform:GENerate "<path>",<STD>[,<params>]`、`VSG:PLAY:COUNt`（0=连续循环，N=精确 N 包）、`VSG:PLAY:STATe`
- **制式控制与 `FETCh:` 子树**：`<STD>:MODE` / `STANdard`、`<STD>:CONFig`、`<STD>:INITiate`、`<STD>:MASK:STITch` 以及基于声明式 `ScpiParamRule` 的层级子树（如 `LTE:CC0:PUSCh:RB`、`NR5G:CC0:PUSCh:MCS`、`NR5G:CA 2CC`，覆盖 `GPRF`、`BT`、`WIFI`、`LTE`、`NR5G`、`ZIGB` 等）；`FETCh:SPECtrum:BINary?`、`FETCh:<STD|INSTn>:{PASS?|SUMMary?|ALL?|POWer?|FERRor?|MODulation?|DEVM?|EVM?|PHASe?|MASK?|ACP?|TRACe:CONStellation?|<METRIC_NAME>?}`（二进制块遵循 IEEE 488.2 定长块格式 `#<d><len><bytes>`）。

---

## 8. 构建预设、自动化验证与跨平台打包

- **8 组 CMake 预设（`CMakePresets.json`）**：`default`（Release + FFTW3 + SIMD）、`debug`、`tsan`（ThreadSanitizer 并发竞态验证）、`asan-ubsan`（AddressSanitizer + UBSan 内存/未定义行为验证）、`fallback-fft`（禁用 FFTW3 强制验证 `vDSP`/Native FFT 回退）、`coverage`（源码级覆盖率统计）、`uhd-release`（启用 Ettus `libuhd`）与 `windows-msvc`。
- **28 套自动化 CTest 套件**（全套可在无物理硬件下离线通过）：
  - **单元 / 模糊 / 规范真值表 / 压力浸泡 / Mock-UHD（17 套）**：`unit_core_dsp_cal`、`unit_3gpp_common_and_dsp`、`unit_std_nr`、`unit_std_lte`、`unit_std_wifi`、`unit_std_bt_gprf`、`unit_engine_gmock`、`unit_scpi_hislip`、`unit_waveform_plugin_cal`、`unit_web_codecs`、`unit_concurrency_and_vsg_race`、`unit_web_server`、`unit_fuzz_parsers_codecs`、`unit_fuzz_rf_standards`、`unit_spec_truth_tables`、`unit_soak_memory_and_perf`、`unit_uhd_hal_mock`；
  - **闭环射频测试（6 套）**：`loopback_gprf_and_hotcal`、`loopback_bt_and_sigmf`、`loopback_wifi_mimo_and_mask`、`loopback_lte_ul_dl_ca`、`loopback_nr5g_fr1_ca`、`loopback_phase4_wifi7_multidut_plugin`；
  - **Python 端到端 / 黄金向量 / 协议 Fuzz / 静态架构门禁（5 套）**：`e2e_scpi_tcp`、`e2e_web_console`、`e2e_golden_vectors`、`e2e_protocol_fuzzer`、`e2e_static_architecture_gate`。
- **跨平台 CPack 安装包（`cmake/AstrolabePackaging.cmake`）**：拆分 `Runtime`（可执行文件、示范插件与文档）与 `Development`（`plugin_abi.h`）组件，一键产出 macOS `.pkg` / `.tar.gz`、Linux `.deb` / `.rpm` / `.tar.gz` 与 Windows NSIS `.exe` / `.zip`。
