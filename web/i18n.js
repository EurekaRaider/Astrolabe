(() => {
  'use strict';
  const A = (window.AstrolabeApp = window.AstrolabeApp || {});

  const I18N = {
    zh: {
      nav_overview: '仪表总览', nav_results: '测试与信号分析', nav_control: '仪表控制',
      nav_cal: '校准与线损', nav_diag: '日志与终端',
      side_hw: '当前硬件', side_cal: '生效校准', side_fix: '活跃治具',
      ctx_label: '实例', mode_readonly: '只读监控', mode_control: '工程控制',
      unlock_title: '切换为工程控制模式',
      unlock_desc: '解锁后可修改 VSA/VSG 参数、开启射频发射或切换校准版本。如启动时配置了 --web-token，需输入访问口令。',
      unlock_token_lbl: '访问口令 (--web-token)', btn_cancel: '取消', btn_unlock: '确认解锁',
      ov_title: '仪表在线，运行平稳', btn_refresh: '刷新状态', ov_run_par: '执行多工位并行测试',
      ov_hw_cap: '硬件射频能力边界', hw_freq: '射频频率覆盖', hw_bw: '瞬时 / 平坦带宽',
      hw_dr: '接收动态范围', hw_evm: '仪表本底 EVM',
      ov_stations: '多工位独立实例 (Multi-DUT)', ov_arb_idle: '已绑定的逻辑工位将在此实时汇总',
      ov_click_hint: '点击工位进入波形分析', th_inst: '工位 / 端口', th_ch: '通道',
      th_std: '制式', th_freq: '中心频率', th_readout: '最近测量读数', th_verdict: '判定',
      ov_runtime: '运行态快照', btn_manage: '管理', rt_cal: '热校准快照', rt_fix: '活跃治具',
      rt_endpoints: '协议服务', rt_log: '异步文件日志', rt_err: '错误队列',
      ov_hotpath_note: '网页服务运行在独立 I/O 线程，仅读取不可变结果快照与二进制降采样迹线，对 DSP 采样热路径零锁干扰。',
      res_title: '测试结果与实时信号分析', res_ctx_prefix: '当前上下文',
      res_perf_sub: '二进制流直传 (Float32 / 2D 密度网格)，大点数频谱 / 星座 / 时域低延迟渲染',
      btn_run_test: '发起测试', btn_spec_stitch: '宽带频谱', btn_mask_stitch: '分段模板', btn_export: '导出 CSV',
      plot_spec: '频谱迹线 (Spectrum)', btn_zoom_reset: '重置缩放',
      plot_const: '星座图 (I / Q)', const_density: '2D 密度', const_scatter: '散点',
      plot_time: '时域包络与突发功率 (Time-Domain IQ)', tbl_metrics: '全量测量指标',
      th_mkey: '指标', th_mval: '数值', th_munit: '单位', tbl_history: '最近测试回放',
      hist_hint: '点击切换快照',
      ctrl_title: '仪表参数与射频控制', ctrl_sub: '针对当前上下文', ctrl_sub2: '配置 VSA 接收机与 VSG 发射源参数',
      btn_rst: '重置上下文 (*RST)',
      ro_banner: '当前处于「只读监控模式」，所有参数写入与射频发射开关已保护锁定，避免干扰产线自动化测试。',
      btn_unlock_now: '解锁工程控制', vsa_hd: 'VSA 矢量信号分析仪 (接收)', lbl_cfreq: '中心频率 (MHz)',
      lbl_srate: '采样率 (MHz)', lbl_bw: '分析带宽 (MHz)', lbl_refl: '参考电平 Ref Level (dBm)',
      lbl_cap: '捕获时长 (ms) / 次数', lbl_trig: '触发模式 / 门限 (dBm)', lbl_loss: '线损覆写 dB (空=AUTO 或 1.2|2.5)',
      lbl_vsa_gain: '硬件增益 VSA:GAIN dB (留空=AUTO)',
      lbl_channels: '物理通道 (如 0 或 0,1)', lbl_rx_params: '解调制式 / 参数 (<STD>:CONF)', vsa_guard: '动态范围护栏预检',
      vsa_stitch: '超宽带自动分段拼接', vsa_again: '模板边带自动增益', btn_apply: '应用配置', btn_apply_meas: '应用并测试',
      vsg_hd: 'VSG 矢量信号发生器 (发射)', lbl_txfreq: '发射频率 (MHz)', lbl_txpow: 'DUT 参考面功率 (dBm)',
      lbl_repeat: '循环发包次数 (0=连续)', lbl_loss_tx: '发射线损 dB (空=AUTO 或 1.2|2.5)',
      lbl_vsg_gain: '硬件增益 VSG:GAIN dB (留空=AUTO)', lbl_tx_channels: '发射物理通道 (如 0 或 0,1)',
      vsg_wf_src: '基带波形来源 (Unit-RMS)', wf_gen: '实时生成', wf_file: 'SigMF 文件',
      btn_load: '加载', vsg_rf_sw: '射频发射开关 (RF Output)',
      vsg_rf_idle: '当前处于静默状态，无射频功率输出', vsg_zerocopy: '零拷贝共享波形 · 支持瞬时停发',
      btn_apply_vsg: '保存 VSG 参数',
      cal_title: '硬件校准与治具线损',
      cal_sub: 'SQLite WAL 版本库支持零重启热切换 (AtomicSnapshot)，修改治具线损表后实时插值生效',
      cal_staged: '暂存点', btn_clear_stage: '清空暂存', btn_commit: '提交热生效',
      cal_vers: '校准版本历史', cal_wizard: '自动校准引导工作台', cal_cable: '校准线缆外损 dB (留空=AUTO)',
      cal_gain: '校准硬件增益 dB (留空=当前档位)',
      btn_cal_stage: '采集并暂存', fix_hd: '治具路径损耗曲线 (Fixture Path Loss)',
      btn_activate_fix: '设为活跃治具', btn_create_fix: '新建并切换',
      th_fmhz: '频率 (MHz)', th_ldb: '损耗 (dB)', btn_add: '添加', btn_save: '保存生效',
      diag_title: '系统诊断、日志与 SCPI 终端',
      diag_sub: 'AsyncLogger 默认关闭以保持零磁盘开销；可直接查看 IEEE 488.2 错误队列并向指定实例发送指令',
      log_hd: '异步按天轮转日志 (AsyncLogger)', log_st: '状态', log_wr: '写入条数',
      log_dr: '丢弃', log_rt: '轮转', log_lvl: '级别', log_dir: '目录', btn_rot: '立即轮转',
      err_hd: '错误与护栏队列 (SYST:ERR?)', scpi_hd: '交互式 SCPI-1999 控制台', btn_send: '发送',
      scpi_ph: '输入 SCPI 命令（只读模式下仅允许 ? 查询指令）',
      cal_vsa_desc: '将标准信号源接入 VSA 端口并输入标称功率，主机自动采集原始 IQ、扣除线缆损耗并暂存硬件偏置。',
      cal_vsg_desc: '先开启未校准 CW 发射，填入外部频谱仪读数，主机加回外损并与目标功率对比后暂存 VSG 偏置。',
      cal_freq_desc: '接入高精度标准单音，主机测量基带残余频偏并计算晶振 PPM 补偿值。',
      cal_wait: '等待采集… 完成后点击「提交热生效」，运行中的产线测试无需重启即可切换至新快照。',
      empty_stations: '尚未绑定独立 Multi-DUT 工位（可使用 --inst-base-port 启动或通过 ROUT:INST:BIND 绑定）',
      empty_result: '当前制式尚无测试结果，解锁控制后点击「发起测试」或通过 SCPI 触发测量。',
      empty_history: '暂无测试记录', empty_cal: '暂无已提交的校准版本（使用默认单位校准）',
      empty_loss: '当前治具/端口暂无损耗点（默认 0 dB）',
      empty_err: '0,"No error" — 错误队列为空',
      btn_activate: '热切换', btn_delete: '删除', log_on: '开启日志', log_off: '关闭日志',
      drag_zoom: '拖拽选区可缩放 · 悬停读数', hover_time: '悬停读取时间 / 峰值 / 平均包络',
      no_const: '当前制式未产生解调星座点',
      btn_mask_line: '模板线',
      plot_rb: 'RB 频域功率与带内杂散 (Resource Blocks)',
      plot_aclr: '邻道泄漏比 (3GPP ACLR)',
      hover_rb: '悬停查看 RB 编号 / 分配状态 / 相对功率',
      no_rb_profile: '当前信道或模板测试无 OFDM RB 网格分布',
      no_aclr: '当前测量未包含邻道 ACLR 指标',
      aclr_need_span: '采样跨度不足 · 点「分段模板」测邻道',
      ca_split_hd: '双载波聚合分项对比 (2CC Carrier Aggregation)',
      ca_cc_lbl: '分量载波', ca_pwr: '载波功率', ca_ferr: '频偏', ca_obw: '99% 带宽',
      ca_contig_tag: '2CC 带内连续聚合',
      rb_alloc: '已分配', rb_unalloc: '未分配', aclr_worst: '最差邻道',
      sb_custom: '自定义 (NONE)', sb_1cc: '1CC 单载波', sb_2cc: '2CC 连续载波聚合',
      sb_ca: '载波聚合', sb_duplex: '双工模式', sb_dir: '链路方向', sb_preset: '3GPP 标准模板',
      sb_ch: '物理信道', sb_bw: '信道带宽', sb_scs: '子载波间隔', sb_wf: '波形体制',
      sb_mod: '调制阶数', sb_mcs: 'MCS 编码', sb_rb0: '起始 RB', sb_rblen: 'RB 数量',
      sb_pucch_fmt: 'PUCCH 格式', sb_uci_bits: 'UCI 比特数',
      sb_prach_fmt: 'PRACH 格式', sb_prach_idx: '前导码索引', sb_srs_comb: 'SRS 梳齿',
      sb_auto_srbw: '匹配采样率/带宽', sb_sync_rx: '同步至 VSA 解调',
      sb_dl_tx_only: '下行 (DL) 波形仅供 VSG 发射或分段模板测试，VSA 仅解调上行 (UL)',
      sb_dl_mask_synced: '已同步下行频点与带宽参数至 VSA（可前往结果页运行「分段模板」测试）',
      sb_synced_ok: '已将发射制式、频点、上行参数与推荐采样率同步至 VSA'
    },
    en: {
      nav_overview: 'Overview', nav_results: 'Results & Signals', nav_control: 'Control',
      nav_cal: 'Calibration', nav_diag: 'Logs & SCPI',
      side_hw: 'Hardware', side_cal: 'Active Cal', side_fix: 'Fixture',
      ctx_label: 'Ctx', mode_readonly: 'Read-Only', mode_control: 'Unlocked',
      unlock_title: 'Unlock Engineering Control',
      unlock_desc: 'Unlocking enables VSA/VSG writes, RF emission toggles, and calibration commits. Enter --web-token if configured.',
      unlock_token_lbl: 'Access Token (--web-token)', btn_cancel: 'Cancel', btn_unlock: 'Unlock',
      ov_title: 'Instrument Online & Ready', btn_refresh: 'Refresh', ov_run_par: 'Run Parallel Multi-DUT',
      ov_hw_cap: 'Hardware RF Capabilities Envelope', hw_freq: 'Frequency Coverage', hw_bw: 'Max / Flat Bandwidth',
      hw_dr: 'RX Dynamic Range', hw_evm: 'Residual EVM Floor',
      ov_stations: 'Multi-DUT Stations (Per-INST Isolation)', ov_arb_idle: 'Bound virtual stations appear here in real time',
      ov_click_hint: 'Click any station to inspect traces', th_inst: 'Station / Port', th_ch: 'Channels',
      th_std: 'Standard', th_freq: 'Center Freq', th_readout: 'Latest Readout', th_verdict: 'Verdict',
      ov_runtime: 'Runtime Snapshot', btn_manage: 'Manage', rt_cal: 'Hot-Cal Snapshot', rt_fix: 'Active Fixture',
      rt_endpoints: 'Protocol Services', rt_log: 'Async File Logger', rt_err: 'Error Queue',
      ov_hotpath_note: 'Web server runs on isolated I/O threads reading immutable snapshots and binary decimated traces — zero locks on DSP hot path.',
      res_title: 'Test Results & Signal Analysis', res_ctx_prefix: 'Active Context',
      res_perf_sub: 'Binary wire protocol (Float32 / 2D density grid) for low-latency rendering',
      btn_run_test: 'Run Capture', btn_spec_stitch: 'Wide Spectrum', btn_mask_stitch: 'Mask Stitch', btn_export: 'Export CSV',
      plot_spec: 'Spectrum Trace', btn_zoom_reset: 'Reset Zoom',
      plot_const: 'Constellation (I / Q)', const_density: 'Density', const_scatter: 'Scatter',
      plot_time: 'Time-Domain IQ Burst Envelope', tbl_metrics: 'All Measurement Metrics',
      th_mkey: 'Metric', th_mval: 'Value', th_munit: 'Unit', tbl_history: 'Recent Test History',
      hist_hint: 'Click to replay',
      ctrl_title: 'VSA & VSG Instrument Control', ctrl_sub: 'Configure VSA receiver and VSG transmitter for', ctrl_sub2: '',
      btn_rst: 'Reset (*RST)',
      ro_banner: 'Read-Only Monitor mode is active. All writes and RF toggles are locked to protect live ATE runs.',
      btn_unlock_now: 'Unlock Control', vsa_hd: 'VSA Vector Signal Analyzer (RX)', lbl_cfreq: 'Center Frequency (MHz)',
      lbl_srate: 'Sample Rate (MHz)', lbl_bw: 'Analysis Bandwidth (MHz)', lbl_refl: 'Reference Level (dBm)',
      lbl_cap: 'Capture Time (ms) / Count', lbl_trig: 'Trigger / Level (dBm)', lbl_loss: 'Path Loss dB (AUTO or 1.2|2.5)',
      lbl_vsa_gain: 'HW Gain VSA:GAIN dB (empty=AUTO)',
      lbl_channels: 'Physical Channels (e.g. 0 or 0,1)', lbl_rx_params: 'RX Std / Params (<STD>:CONF)', vsa_guard: 'Dynamic-Range Guardrail Preview',
      vsa_stitch: 'Auto Segmented Spectrum Stitch', vsa_again: 'Mask Sideband Auto-Gain', btn_apply: 'Apply', btn_apply_meas: 'Apply & Measure',
      vsg_hd: 'VSG Vector Signal Generator (TX)', lbl_txfreq: 'TX Frequency (MHz)', lbl_txpow: 'DUT Plane Power (dBm)',
      lbl_repeat: 'Repeat Count (0=Continuous)', lbl_loss_tx: 'TX Loss dB (AUTO or 1.2|2.5)',
      lbl_vsg_gain: 'HW Gain VSG:GAIN dB (empty=AUTO)', lbl_tx_channels: 'TX Channels (e.g. 0 or 0,1)',
      vsg_wf_src: 'Baseband Waveform (Unit-RMS)', wf_gen: 'Generate', wf_file: 'SigMF File',
      btn_load: 'Load', vsg_rf_sw: 'RF Emission Output',
      vsg_rf_idle: 'RF output is muted (idle)', vsg_zerocopy: 'Zero-copy shared waveform · Instant halt on stop',
      btn_apply_vsg: 'Save VSG Config',
      cal_title: 'Calibration & Fixture Path Loss',
      cal_sub: 'SQLite WAL version store with zero-restart AtomicSnapshot hot-swap and piecewise-linear loss tables',
      cal_staged: 'Staged', btn_clear_stage: 'Clear', btn_commit: 'Commit',
      cal_vers: 'Calibration Versions', cal_wizard: 'Guided Auto-Calibration', cal_cable: 'Cal Cable Loss dB (empty=AUTO)',
      cal_gain: 'Cal HW Gain dB (empty=current)',
      btn_cal_stage: 'Measure & Stage', fix_hd: 'Fixture Path Loss Curve',
      btn_activate_fix: 'Set Active', btn_create_fix: 'Create & Switch',
      th_fmhz: 'Freq (MHz)', th_ldb: 'Loss (dB)', btn_add: 'Add', btn_save: 'Save',
      diag_title: 'Diagnostics, Logger & SCPI Terminal',
      diag_sub: 'AsyncLogger stays OFF by default for zero disk overhead; inspect IEEE 488.2 errors or run live SCPI commands',
      log_hd: 'Daily-Rotating Async Logger', log_st: 'State', log_wr: 'Written',
      log_dr: 'Dropped', log_rt: 'Rotations', log_lvl: 'Level', log_dir: 'Directory', btn_rot: 'Rotate Now',
      err_hd: 'Error & Guardrail Queue (SYST:ERR?)', scpi_hd: 'Interactive SCPI-1999 Console', btn_send: 'Send',
      scpi_ph: 'Enter SCPI command (read-only allows ? queries only)',
      cal_vsa_desc: 'Feed golden SG tone into VSA port; host captures raw IQ, subtracts cable loss, and stages hardware offset.',
      cal_vsg_desc: 'Enable uncalibrated CW first, enter external SA power reading to compute and stage VSG offset.',
      cal_freq_desc: 'Feed reference CW tone; host measures sub-Hz baseband offset and stages crystal PPM trim.',
      cal_wait: 'Awaiting capture… Click "Commit" to publish atomically without restarting.',
      empty_stations: 'No Multi-DUT stations bound yet (start with --inst-base-port or use ROUT:INST:BIND).',
      empty_result: 'No measurement result yet for this standard. Unlock Control and click Run Capture, or trigger via SCPI.',
      empty_history: 'No test history yet', empty_cal: 'No committed calibration versions yet (default identity active)',
      empty_loss: 'No loss points for this fixture/port (0 dB default)',
      empty_err: '0,"No error" — Queue is clean',
      btn_activate: 'Activate', btn_delete: 'Remove', log_on: 'Enable', log_off: 'Disable',
      drag_zoom: 'Drag to zoom · Hover to inspect', hover_time: 'Hover to inspect Time / Peak / Avg',
      no_const: 'No demodulated constellation symbols for this standard',
      btn_mask_line: 'Mask Limit',
      plot_rb: 'Resource Block Power & In-Band Emissions',
      plot_aclr: '3GPP Adjacent Channel Leakage (ACLR)',
      hover_rb: 'Hover to inspect RB index / allocation / dBc',
      no_rb_profile: 'No OFDM RB grid profile for this channel / mask run',
      no_aclr: 'No ACLR metrics in current result',
      aclr_need_span: 'Narrow span · Run Mask Stitch for ACLR',
      ca_split_hd: '2CC Carrier Aggregation Per-Carrier Breakdown',
      ca_cc_lbl: 'Component Carrier', ca_pwr: 'Power', ca_ferr: 'Freq Err', ca_obw: '99% OBW',
      ca_contig_tag: '2CC Intra-band Contiguous',
      rb_alloc: 'Alloc', rb_unalloc: 'Unalloc', aclr_worst: 'Worst',
      sb_custom: 'Custom (NONE)', sb_1cc: '1CC Single', sb_2cc: '2CC Contig CA',
      sb_ca: 'Carrier Mode', sb_duplex: 'Duplex', sb_dir: 'Link Dir', sb_preset: '3GPP Preset',
      sb_ch: 'Channel', sb_bw: 'Bandwidth', sb_scs: 'SCS (kHz)', sb_wf: 'Waveform',
      sb_mod: 'Modulation', sb_mcs: 'MCS', sb_rb0: 'RB Start', sb_rblen: 'RB Len',
      sb_pucch_fmt: 'PUCCH Fmt', sb_uci_bits: 'UCI Bits',
      sb_prach_fmt: 'PRACH Fmt', sb_prach_idx: 'Preamble Idx', sb_srs_comb: 'SRS Comb',
      sb_auto_srbw: 'Auto VSA SR/BW', sb_sync_rx: 'Sync to VSA RX',
      sb_dl_tx_only: 'Downlink (DL) is for VSG TX or Mask Stitch; VSA demodulates Uplink (UL)',
      sb_dl_mask_synced: 'Synced DL frequency & bandwidth to VSA (ready for Mask Stitch)',
      sb_synced_ok: 'Synced TX frequency, UL parameters, and sample rate to VSA'
    }
  };

  const state = {
    lang: localStorage.getItem('astrolabe_lang') || 'zh',
    theme: localStorage.getItem('astrolabe_theme') ||
           (window.matchMedia && window.matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light'),
    view: 'overview',
    ctx: 'GLOBAL',
    unlocked: false,
    token: '',
    tokenRequired: false,
    std: 'GPRF',
    historyId: null,
    constMode: 'density',
    calTab: 'vsa',
    calCwOn: false,
    info: null,
    instState: null,
    stations: [],
    resultObj: null,
    history: [],
    calStatus: null,
    fixtureData: { active_fixture: 'DEFAULT', selected_fixture: 'DEFAULT', selected_port: 'PORT1', fixtures: ['DEFAULT'], points: [] },
    lossDraft: [],
    lossDraftDirty: false,
    lossDraftFixture: '',
    lossDraftPort: '',
    scpiLog: [],
    scpiHistory: [],
    scpiHistIdx: -1,
    // Decoded binary trace caches
    spec: null,
    specZoom: null, // { startHz, stopHz }
    specDrag: null,
    specHover: -1,
    showingStitchedSpec: false,
    showMaskOverlay: true,
    rbHover: -1,
    vsaDirty: false,
    vsgDirty: false,
    rxParamsDirty: false,
    lastDriveAlertCode: '',
    lastCalSatReport: null,
    lastArbNote: '',
    constData: null,
    timeData: null,
    timeHover: -1,
    lastBytes: { spec: 0, td: 0, cons: 0 },
    traceReqId: 0,
    stitchReqId: 0,
    instReqId: 0,
    ctxSwitchSeq: 0,
    calReqId: 0,
    refreshPending: false,
    refreshInFlight: false,
    queuedRefreshEv: null,
    es: null,
    sseRetryTimer: null,
    sseBackoffMs: 500
  };

  const $ = (id) => document.getElementById(id);
  const appEl = $('app');
  const t = (k) => (I18N[state.lang] && I18N[state.lang][k]) || k;
  const css = (name) => getComputedStyle(appEl).getPropertyValue(name).trim();
  const escHtml = (s) => String(s ?? '').replace(/[&<>"']/g, (ch) => (
    { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch]
  ));

  let toastTimer = null;
  function toast(msg, isErr = false) {
    const el = $('toast');
    el.textContent = msg;
    el.style.borderColor = isErr ? 'var(--danger)' : 'var(--hairline-strong)';
    el.style.color = isErr ? 'var(--danger)' : 'var(--ink)';
    el.classList.remove('hidden');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.add('hidden'), 3000);
  }


  function fmtFreq(hz) {
    if (hz === null || hz === undefined || !Number.isFinite(hz)) return '--';
    if (Math.abs(hz) >= 1e9) return `${(hz / 1e9).toFixed(3)} GHz`;
    if (Math.abs(hz) >= 1e6) return `${(hz / 1e6).toFixed(2)} MHz`;
    if (Math.abs(hz) >= 1e3) return `${(hz / 1e3).toFixed(1)} kHz`;
    return `${hz.toFixed(1)} Hz`;
  }


  // ==================== THEME & LANGUAGE ====================
  function applyTheme() {
    appEl.dataset.theme = state.theme;
    localStorage.setItem('astrolabe_theme', state.theme);
    $('icon-sun').classList.toggle('hidden', state.theme === 'light');
    $('icon-moon').classList.toggle('hidden', state.theme === 'dark');
    requestAnimationFrame(A.drawVisibleCanvases);
  }

  function applyLanguage() {
    localStorage.setItem('astrolabe_lang', state.lang);
    document.documentElement.lang = state.lang === 'zh' ? 'zh-CN' : 'en';
    document.querySelectorAll('[data-i18n]').forEach((el) => {
      const k = el.dataset.i18n;
      if (I18N[state.lang][k] !== undefined) el.textContent = I18N[state.lang][k];
    });
    $('scpi-in').placeholder = t('scpi_ph');
    $('lang-zh').dataset.active = String(state.lang === 'zh');
    $('lang-en').dataset.active = String(state.lang === 'en');
    if (state.lastDriveAlertCode && $('drive-alert-banner') && !$('drive-alert-banner').classList.contains('hidden')) {
      A.showDriveAlert(state.lastDriveAlertCode, $('drive-alert-msg').textContent);
    }
    if (state.lastCalSatReport && A.formatCalSatMessage && $('cal-rep')) {
      $('cal-rep').textContent = A.formatCalSatMessage(state.lastCalSatReport);
    }
    syncLockUI();
    A.renderOverview();
    A.renderResultPanel();
    A.renderControlPanel();
    if (A.renderAllStandardBuilders) A.renderAllStandardBuilders(true);
    A.renderCalPanel();
    A.renderFixtureTable();
    A.renderDiagnostics();
    if (state.lastArbNote && $('par-arb-note')) {
      $('par-arb-note').textContent = state.lastArbNote;
      $('par-arb-note').style.color = 'var(--ok)';
    }
    requestAnimationFrame(A.drawVisibleCanvases);
  }

  // ==================== NAVIGATION & LOCK ====================
  function goView(v) {
    state.view = v;
    document.querySelectorAll('main > section').forEach((s) => s.classList.toggle('hidden', s.id !== 'view-' + v));
    document.querySelectorAll('.nav-item').forEach((b) => b.dataset.active = String(b.dataset.view === v));
    if (v === 'results') {
      A.loadResultsAndTraces();
    } else if (v === 'calibration') {
      A.loadCalibrationAndFixtures();
    } else if (v === 'overview') {
      A.loadInfoAndStations();
    } else if (v === 'control' || v === 'diagnostics') {
      A.loadInstState();
    }
    requestAnimationFrame(A.drawVisibleCanvases);
  }

  function syncLockUI() {
    const btn = $('btn-lock');
    const lbl = $('lock-label');
    const shackle = $('lock-shackle');
    const banner = $('readonly-banner');
    lbl.textContent = state.unlocked ? t('mode_control') : t('mode_readonly');
    if (state.unlocked) {
      btn.className = 'btn btn-soft btn-sm';
      shackle.setAttribute('d', 'M8 11V7a4 4 0 0 1 7.6-1.6');
      banner.classList.add('hidden');
    } else {
      btn.className = 'btn btn-secondary btn-sm';
      shackle.setAttribute('d', 'M8 11V7a4 4 0 0 1 8 0v4');
      banner.classList.remove('hidden');
    }
    document.querySelectorAll('.ctrl-write').forEach((el) => { el.disabled = !state.unlocked; });
    if ($('btn-mask-stitch') && A.stdSupportsMaskStitch) {
      $('btn-mask-stitch').disabled = !state.unlocked || !A.stdSupportsMaskStitch(state.std);
    }
  }

  function openUnlockModal() {
    $('token-err').classList.add('hidden');
    $('token-field-wrap').classList.toggle('hidden', !state.tokenRequired);
    $('in-token').value = state.token;
    $('unlock-modal').classList.remove('hidden');
    if (state.tokenRequired) $('in-token').focus();
  }


  Object.assign(A, {
    I18N, state, $, appEl, t, css, escHtml, fmtFreq, toast, applyTheme, applyLanguage, goView, syncLockUI, openUnlockModal
  });
})();
