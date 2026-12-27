(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, t, escHtml, toast, fmtFreq } = A;

  function syncRfIndicator() {
    const anyTx = (state.instState && state.instState.vsg && state.instState.vsg.playing) ||
                  (state.info && state.info.any_tx_active);
    const btn = $('btn-estop'), dot = $('estop-dot'), txt = $('estop-text');
    if (anyTx) {
      btn.className = 'btn btn-danger-solid btn-sm mono';
      btn.style.color = '';
      dot.style.background = '#FFFFFF';
      dot.classList.add('pulse');
      txt.textContent = state.lang === 'zh' ? 'RF ON · 急停' : 'RF ON · STOP';
    } else {
      btn.className = 'btn btn-secondary btn-sm mono';
      btn.style.color = 'var(--ink-3)';
      dot.style.background = 'var(--ink-3)';
      dot.classList.remove('pulse');
      txt.textContent = 'RF OFF';
    }
  }

  function renderHardwareCapabilities(c) {
    $('ov-sub').textContent = `${c.model_name} (${c.backend_type}) · ${c.num_rx_channels}RX / ${c.num_tx_channels}TX · ${c.simd_backend} & ${c.fft_backend}`;
    $('hw-freq').textContent = `${fmtFreq(c.min_freq_hz)} – ${fmtFreq(c.max_freq_hz)}`;
    $('hw-ch').textContent = `${c.num_rx_channels} RX / ${c.num_tx_channels} TX · MIMO ${c.supports_mimo_coherent ? 'OK' : 'N/A'}`;
    $('hw-bw').textContent = `${(c.max_instantaneous_bw_hz / 1e6).toFixed(0)} / ${(c.usable_flat_bw_hz / 1e6).toFixed(0)} MHz`;
    $('hw-srate').textContent = `Max SR ${(c.max_sample_rate_hz / 1e6).toFixed(2)} MS/s`;
    $('hw-dr').textContent = `${c.rx_min_ref_level_dbm.toFixed(0)} ~ ${c.rx_max_ref_level_dbm >= 0 ? '+' : ''}${c.rx_max_ref_level_dbm.toFixed(0)} dBm`;
    $('hw-nf').textContent = `ADC DR ${c.rx_instantaneous_dr_db.toFixed(0)} dB · NF ${c.rx_noise_figure_db.toFixed(1)} dB`;
    if ($('hw-gains') && c.rx_max_gain_db !== undefined) {
      $('hw-gains').textContent = `Gain RX ${Number(c.rx_min_gain_db).toFixed(0)}..${Number(c.rx_max_gain_db).toFixed(1)} · TX ${Number(c.tx_min_gain_db).toFixed(0)}..${Number(c.tx_max_gain_db).toFixed(2)} dB`;
    }
    $('hw-evm').textContent = `${c.typical_evm_floor_db.toFixed(1)} dB`;
    $('hw-compute').textContent = `${c.simd_backend} · ${c.fft_backend}`;
  }

  function renderStationsTable() {
    const tb = $('stations-tbody');
    if (!state.stations.length) {
      tb.innerHTML = `<tr><td colspan="6" class="empty-state">${escHtml(t('empty_stations'))}</td></tr>`;
      return;
    }
    tb.innerHTML = state.stations.map((st) => {
      const hasVal = st.has_result && st.headline_key && st.headline_val !== null &&
        st.headline_val !== undefined && Number.isFinite(Number(st.headline_val));
      const readout = hasVal ? `${escHtml(st.headline_key)} ${Number(st.headline_val).toFixed(2)} ${escHtml(st.headline_unit || '')}` : '--';
      const txBadge = st.tx_active ? ' <span class="pill pill-danger">TX</span>' : '';
      const verdict = !st.has_result ? '<span class="pill">IDLE</span>'
        : `<span class="pill ${st.pass ? 'pill-ok' : 'pill-danger'}">${st.pass ? 'PASS' : 'FAIL'}</span>`;
      return `<tr class="row-click" data-inst="${escHtml(st.name)}" data-std="${escHtml(st.standard)}">` +
        `<td><strong>${escHtml(st.name)}</strong>${st.bound_port ? ` <span class="faint">:${Number(st.bound_port)}</span>` : ''}${txBadge}</td>` +
        `<td class="muted">CH${(st.channels || []).map(Number).join('+')}</td>` +
        `<td><span class="pill">${escHtml(st.standard)}</span></td><td>${escHtml(fmtFreq(st.center_freq_hz))}</td>` +
        `<td class="muted">${readout}</td><td class="text-right">${verdict}</td></tr>`;
    }).join('');
    tb.querySelectorAll('.row-click').forEach((row) => {
      row.addEventListener('click', async () => {
        const id = row.dataset.inst;
        const nextCtx = [...$('ctx-select').options].some((o) => o.value === id) ? id : state.ctx;
        if (await A.selectContextAndStandard(nextCtx, row.dataset.std || state.std, null)) {
          A.goView('results');
        }
      });
    });
  }

  function renderOverview() {
    if (!state.info) return;
    const { capabilities: c, endpoints: ep, calibration: cal, logger: lg } = state.info;
    $('side-ver').textContent = `v${state.info.version}`;
    $('side-hw').textContent = c.model_name;
    $('side-cal').textContent = `v${cal.active_version}`;
    $('side-fix').textContent = cal.active_fixture;
    $('side-tcp').textContent = ep.scpi_tcp_port ? `TCP :${ep.scpi_tcp_port}` : 'TCP OFF';
    $('side-hislip').textContent = ep.hislip_port ? `HiSLIP :${ep.hislip_port}` : 'HiSLIP OFF';
    $('hdr-serial').textContent = c.serial;
    $('hdr-model').textContent = c.model_name;
    $('conn-dot').style.background = 'var(--ok)';
    renderHardwareCapabilities(c);

    $('ov-std-pills').innerHTML = (state.info.standards || []).map((s) =>
      `<span class="pill ${s.external_plugin ? 'pill-brand' : ''}">${escHtml(s.prefix)}${s.external_plugin ? ' · C-ABI' : ''}</span>`
    ).join('');
    $('ov-cal-label').textContent = `v${cal.active_version} (${cal.staged_points} staged)`;
    $('ov-cal-label').title = cal.db_path || '';
    $('ov-fix-label').textContent = cal.active_fixture;
    $('ov-ep-label').textContent = `TCP:${ep.scpi_tcp_port || '-'} · Web:${ep.web_port}`;
    $('ov-log-badge').textContent = lg.enabled ? `ON (${lg.level})` : 'OFF';
    $('ov-log-badge').style.color = lg.enabled ? 'var(--ok)' : 'var(--ink-3)';
    renderStationsTable();
    syncRfIndicator();
  }

  function updatePerfBadges(renderMs) {
    const totalKb = ((state.lastBytes.spec + state.lastBytes.td + state.lastBytes.cons) / 1024).toFixed(1);
    $('badge-payload').textContent = `Binary: ${totalKb} KB`;
    $('badge-frametime').textContent = `Render: ${renderMs.toFixed(1)} ms`;
  }

  const KPI_PRIORITY_BY_STD = {
    LTE: ['POWER_RMS', 'MASK_REF_PEAK', 'EVM_RMS_PCT', 'EVM_RMS_DB', 'MASK_MARGIN', 'SEM_MARGIN_DB', 'FREQ_ERROR', 'ACP_ADJ1', 'OBW_HZ', 'IBE_MARGIN_DB'],
    NR5G: ['POWER_RMS', 'MASK_REF_PEAK', 'EVM_RMS_PCT', 'EVM_RMS_DB', 'MASK_MARGIN', 'SEM_MARGIN_DB', 'FREQ_ERROR', 'ACP_ADJ1', 'OBW_HZ', 'IBE_MARGIN_DB'],
    WIFI: ['POWER_RMS', 'MASK_REF_PEAK', 'EVM_RMS_DB', 'EVM_RMS_PCT', 'MASK_MARGIN', 'FREQ_ERROR', 'PHASE_ERROR_RMS', 'OBW_HZ'],
    BT: ['POWER_RMS', 'POWER_AVG', 'DEVM_RMS_PCT', 'DEVM_PEAK_PCT', 'DELTA_F1_AVG', 'FREQ_ERROR', 'FREQ_DRIFT', 'ICP'],
    GPRF: ['POWER_RMS', 'POWER_PEAK', 'FREQ_ERROR', 'PAPR', 'OBW_HZ']
  };
  const DEFAULT_KPI_PRIORITY = ['POWER_RMS', 'POWER_AVG', 'EVM_RMS_DB', 'EVM_RMS_PCT', 'DEVM_RMS_PCT', 'MASK_MARGIN', 'FREQ_ERROR', 'POWER_PEAK'];
  const isVerdictMetricName = (name) => /^(EVM|DEVM|MASK_MARGIN|MASK_PASS|SEM_MARGIN|IBE_MARGIN|ACP_ADJ|ACLR_|CRC_PASS|DELTA_F|MOD_F)/i.test(String(name || ''));

  function selectHeadlineKpis(res) {
    const metrics = Array.isArray(res.metrics) ? res.metrics : [];
    const byName = new Map(metrics.map((m) => [m.name, m]));
    const stdKey = String(res.standard_prefix || res.standard || state.std || '').toUpperCase();
    const pref = Object.keys(KPI_PRIORITY_BY_STD).find((k) => stdKey.startsWith(k));
    const prio = pref ? KPI_PRIORITY_BY_STD[pref] : DEFAULT_KPI_PRIORITY;
    const picked = [], used = new Set();
    const tryAdd = (m) => {
      if (picked.length < 4 && m && !used.has(m.name) && m.value !== null && Number.isFinite(Number(m.value))) {
        picked.push(m);
        used.add(m.name);
      }
    };
    prio.forEach((key) => tryAdd(byName.get(key)));
    metrics.forEach(tryAdd);
    return picked;
  }

  function renderResultSummary(r) {
    const vp = $('verdict-pill');
    vp.textContent = r.pass ? 'PASS' : 'FAIL';
    vp.className = `verdict-pill mono ${r.pass ? 'pill-ok' : 'pill-danger'}`;
    $('res-mode').textContent = r.standard || r.standard_prefix;
    const tsStr = r.timestamp_ms ? new Date(r.timestamp_ms).toLocaleTimeString() : '--';
    $('res-submeta').textContent = `${fmtFreq(r.center_freq_hz)} · Cal v${r.calibration_version} · Loss ${Number(r.applied_fixture_loss_db).toFixed(2)} dB · ${tsStr}`;

    const kpis = selectHeadlineKpis(r);
    for (let i = 0; i < 4; i++) {
      const m = kpis[i];
      const mFin = m && m.value !== null && Number.isFinite(Number(m.value));
      $(`kpi-lbl-${i + 1}`).textContent = m ? m.name : '--';
      $(`kpi-val-${i + 1}`).textContent = mFin ? `${Number(m.value).toFixed(2)} ${m.unit || ''}`.trim() : '--';
      $(`kpi-val-${i + 1}`).style.color = (mFin && isVerdictMetricName(m.name)) ? (r.pass ? 'var(--ok)' : 'var(--danger)') : 'var(--ink)';
    }
    $('metrics-tbody').innerHTML = (r.metrics || []).map((m) => {
      const vTxt = (m && m.value !== null && Number.isFinite(Number(m.value))) ? Number(m.value).toFixed(4) : '--';
      return `<tr><td><strong>${escHtml(m.name)}</strong></td><td class="text-right">${vTxt}</td><td class="faint">${escHtml(m.unit || '')}</td></tr>`;
    }).join('');

    const tr = r.traces || {};
    $('spec-seg-pill').textContent = (state.showingStitchedSpec && state.spec)
      ? `${state.spec.segments} Segments (Stitched)`
      : (tr.spectrum_segments > 1 ? `${tr.spectrum_segments} Segments` : `${tr.spectrum_bins || 0} bins`);
    $('const-perf-pill').textContent = `${(tr.constellation_points || 0).toLocaleString()} pts`;
    $('time-meta-pill').textContent = `${(tr.timedomain_total_samples || 0).toLocaleString()} IQ → ${tr.timedomain_buckets || 0} buckets${tr.is_saturated ? ' · SATURATED!' : ''}`;
    $('time-meta-pill').className = `pill mono ${tr.is_saturated ? 'pill-danger' : 'pill-ok'}`;
  }

  function renderHistoryList() {
    const hbox = $('history-list');
    if (!state.history.length) {
      hbox.innerHTML = `<div class="empty-state">${escHtml(t('empty_history'))}</div>`;
      return;
    }
    hbox.innerHTML = state.history.map((h) => {
      const ts = h.timestamp_ms ? new Date(h.timestamp_ms).toLocaleTimeString() : '';
      const hid = Number(h.id);
      return `<button type="button" class="history-btn" data-hid="${hid}" data-std="${escHtml(h.standard)}" data-active="${state.historyId === hid}">` +
        `<div class="mono" style="min-width:0;"><div class="truncate" style="font-size:12px;"><span class="faint">${escHtml(ts)}</span> · ${escHtml(h.inst_id)} · <strong>${escHtml(h.standard)}</strong></div>` +
        `<div class="truncate muted" style="font-size:11.5px;">${escHtml(h.headline || fmtFreq(h.center_freq_hz))}</div></div>` +
        `<span class="pill mono ${h.pass ? 'pill-ok' : 'pill-danger'}">${h.pass ? 'PASS' : 'FAIL'}</span></button>`;
    }).join('');
    hbox.querySelectorAll('.history-btn').forEach((b) => {
      b.addEventListener('click', async () => {
        const clickedHid = Number(b.dataset.hid);
        await A.selectContextAndStandard(state.ctx, b.dataset.std, state.historyId === clickedHid ? null : clickedHid);
        A.loadResultsAndTraces();
      });
    });
  }

  function renderResultPanel() {
    if (!state.resultObj) {
      $('verdict-pill').textContent = '--';
      $('verdict-pill').className = 'verdict-pill mono pill';
      $('res-mode').textContent = `${state.std}`;
      $('res-submeta').textContent = t('empty_result');
      for (let i = 1; i <= 4; i++) {
        $(`kpi-lbl-${i}`).textContent = '--';
        $(`kpi-val-${i}`).textContent = '--';
        $(`kpi-val-${i}`).style.color = 'var(--ink)';
      }
      $('metrics-tbody').innerHTML = `<tr><td colspan="3" class="empty-state">${escHtml(t('empty_result'))}</td></tr>`;
    } else {
      renderResultSummary(state.resultObj);
    }
    renderHistoryList();
    if (A.renderCellularSection) A.renderCellularSection();
  }

  function setValIfIdle(id, val) {
    const el = $(id);
    if (el && document.activeElement !== el) el.value = val;
  }

  function formatLossOverrideInput(cfg) {
    if (!cfg) return '';
    const chArr = cfg.channel_loss_override_db;
    if (Array.isArray(chArr) && chArr.length > 0 &&
        chArr.some((v) => v !== null && v !== undefined && Number.isFinite(Number(v)))) {
      return chArr.map((v) => (v === null || v === undefined || !Number.isFinite(Number(v))) ? 'AUTO' : String(v)).join('|');
    }
    if (cfg.path_loss_override_db !== null && cfg.path_loss_override_db !== undefined &&
        Number.isFinite(Number(cfg.path_loss_override_db))) {
      return String(cfg.path_loss_override_db);
    }
    return '';
  }

  function renderVsaControlFields(s) {
    if (!state.vsaDirty) {
      setValIfIdle('in-vsa-f', (s.vsa.center_freq_hz / 1e6).toFixed(3));
      setValIfIdle('in-vsa-srate', (s.vsa.sample_rate_hz / 1e6).toFixed(3));
      setValIfIdle('in-vsa-bw', (s.vsa.bandwidth_hz / 1e6).toFixed(3));
      setValIfIdle('in-vsa-refl', s.vsa.ref_level_dbm);
      setValIfIdle('in-vsa-time', (s.vsa.capture_time_s * 1e3).toFixed(3));
      setValIfIdle('in-vsa-count', s.vsa.capture_count);
      setValIfIdle('in-vsa-trig', s.vsa.trigger_source);
      setValIfIdle('in-vsa-trig-lvl', s.vsa.trigger_level_dbm);
      setValIfIdle('in-vsa-loss', formatLossOverrideInput(s.vsa));
      if ($('in-vsa-gain')) setValIfIdle('in-vsa-gain', s.vsa.hw_gain_override_db ?? '');
      setValIfIdle('in-vsa-ch', (s.vsa.channels || [0]).join(','));
      if (document.activeElement !== $('chk-vsa-stitch')) $('chk-vsa-stitch').checked = s.vsa.stitch_mode !== 'OFF';
      if (document.activeElement !== $('chk-vsa-again')) $('chk-vsa-again').checked = s.vsa.mask_auto_gain !== false;
    }
    $('in-vsa-loss').placeholder = `AUTO (${Number(s.vsa.effective_loss_db).toFixed(2)} dB)`;
    if ($('in-vsa-gain')) {
      const effRxG = s.vsa.effective_rx_gain_db !== undefined ? Number(s.vsa.effective_rx_gain_db).toFixed(2) : '--';
      $('in-vsa-gain').placeholder = `AUTO (${effRxG} dB)`;
    }
    const rxBuilder = $('rx-std-builder');
    if (!state.rxParamsDirty && !(rxBuilder && rxBuilder.contains(document.activeElement))) {
      const curStdParams = (s.standard_params && s.standard_params[state.std]) || {};
      setValIfIdle('in-rx-params', Object.entries(curStdParams).map(([k, v]) => `${k}=${v}`).join(';'));
    }
  }

  function renderVsgControlFields(s) {
    if (!state.vsgDirty) {
      setValIfIdle('in-vsg-f', (s.vsg.center_freq_hz / 1e6).toFixed(3));
      setValIfIdle('in-vsg-p', s.vsg.power_dbm);
      setValIfIdle('in-vsg-rep', s.vsg.repeat_count);
      setValIfIdle('in-vsg-loss', formatLossOverrideInput(s.vsg));
      if ($('in-vsg-gain')) setValIfIdle('in-vsg-gain', s.vsg.hw_gain_override_db ?? '');
      setValIfIdle('in-vsg-ch', (s.vsg.channels || [0]).join(','));
    }
    $('in-vsg-loss').placeholder = `AUTO (${Number(s.vsg.effective_loss_db).toFixed(2)} dB)`;
    if ($('in-vsg-gain')) {
      const effTxG = s.vsg.effective_tx_gain_db !== undefined ? Number(s.vsg.effective_tx_gain_db).toFixed(2) : '--';
      $('in-vsg-gain').placeholder = `AUTO (${effTxG} dB)`;
    }
    $('wf-info-line').textContent = s.loaded_waveform
      ? `${s.loaded_waveform.standard} · SR ${(s.loaded_waveform.sample_rate_hz / 1e6).toFixed(2)} MS/s · PAPR ${s.loaded_waveform.papr_db.toFixed(1)} dB · Eff Loss ${s.vsg.effective_loss_db.toFixed(2)} dB`
      : `Eff TX Loss: ${s.vsg.effective_loss_db.toFixed(2)} dB · Fixture: ${s.effective_fixture}`;

    const playing = Boolean(s.vsg.playing);
    $('btn-rf-toggle').dataset.on = String(playing);
    $('btn-rf-toggle').setAttribute('aria-checked', String(playing));
    $('rf-toggle-state').textContent = playing ? 'ON' : 'OFF';
    $('rf-toggle-state').style.color = playing ? 'var(--danger)' : 'var(--ink-3)';
    $('vsg-pill').textContent = playing ? 'TX ON' : 'TX OFF';
    $('vsg-pill').className = `pill mono ${playing ? 'pill-danger' : ''}`;
    $('vsg-rf-sub').textContent = playing ? `${(s.vsg.center_freq_hz / 1e6).toFixed(2)} MHz · ${s.vsg.power_dbm} dBm` : t('vsg_rf_idle');
    $('rf-switch-well').style.borderColor = playing ? 'color-mix(in srgb, var(--danger) 48%, transparent)' : 'var(--hairline)';
  }

  function renderControlPanel() {
    if (!state.instState) return;
    renderVsaControlFields(state.instState);
    if (A.renderAllStandardBuilders) A.renderAllStandardBuilders(false);
    updateGuardrailPreview();
    renderVsgControlFields(state.instState);
  }

  function estimateActivePaprDb() {
    const std = String(($('in-rx-std') && $('in-rx-std').value) || state.std || 'GPRF').toUpperCase();
    const rawPm = A.parseKvString ? A.parseKvString(($('in-rx-params') && $('in-rx-params').value) || '') : {};
    const pm = A.expandPresetFields ? A.expandPresetFields(std, rawPm) : rawPm;
    if (std === 'GPRF') {
      const p = Number(pm.papr_db);
      return Number.isFinite(p) && p >= 0 && p <= 40 ? p : 0.0;
    }
    if (std === 'BT') return /(EDR|2-?DH|3-?DH)/i.test(String(pm.mode || '')) ? 3.5 : 0.0;
    if (std === 'WIFI') {
      const sRaw = String(pm.std || '').trim().toUpperCase();
      const mRaw = String(pm.mode || '').trim().toUpperCase();
      const wMode = (sRaw && sRaw !== 'AUTO') ? sRaw : mRaw;
      if (/^(11B|802\.11B|B|DSSS|CCK)$/i.test(wMode)) return 4.5;
      const nssStr = String(pm.nss ?? '').trim();
      const rawNss = parseInt(nssStr, 10);
      const validNss = /^\d+$/.test(nssStr) && rawNss >= 1 && rawNss <= 4;
      let nss = validNss ? rawNss : 1;
      const mcs = parseInt(pm.mcs || '0', 10) || 0;
      if (!nssStr && /^(11N|802\.11N|HT)$/i.test(wMode) && mcs >= 8 && mcs <= 31) {
        nss = Math.min(4, Math.floor(mcs / 8) + 1);
      }
      return Math.min(12.0, 10.5 + 0.5 * (nss - 1));
    }
    const is2cc = ['2CC', 'ON', '2', '1', 'TRUE'].includes(String(pm.ca || '').toUpperCase());
    if (std === 'LTE') return is2cc ? 10.5 : 8.5;
    if (std === 'NR5G') {
      if (is2cc) return 11.5;
      if (A.isNrDftsOfdm ? A.isNrDftsOfdm(pm) : false) {
        const isExp1cc = ['1CC', 'OFF', '0', 'FALSE'].includes(String(pm.ca || '').trim().toUpperCase());
        const effMod = (pm.mod !== undefined && pm.mod !== '') ? pm.mod : (!isExp1cc ? pm['cc0.mod'] : '');
        return String(effMod || '').toUpperCase().replace(/[^A-Z0-9]/g, '') === 'PI2BPSK' ? 6.0 : 8.5;
      }
      return 10.5;
    }
    const stdInfo = state.info && Array.isArray(state.info.standards)
      ? state.info.standards.find((s) => String(s.prefix || '').toUpperCase() === std) : null;
    return (stdInfo && Number.isFinite(Number(stdInfo.default_papr_db))) ? Number(stdInfo.default_papr_db) : 0.0;
  }

  function setGuardBar(label, txtColor, barBg, widthPct) {
    $('guard-txt').textContent = label;
    $('guard-txt').style.color = txtColor;
    $('guard-bar').style.background = barBg;
    $('guard-bar').style.width = `${widthPct}%`;
  }

  function updateGuardrailPreview() {
    if (!state.info) return;
    const caps = state.info.capabilities;
    const gainRaw = ($('in-vsa-gain') && $('in-vsa-gain').value.trim()) || '';
    if (gainRaw !== '') {
      const g = Number(gainRaw), minG = Number(caps.rx_min_gain_db ?? 0), maxG = Number(caps.rx_max_gain_db ?? 60);
      if (!Number.isFinite(g) || g < minG || g > maxG) return setGuardBar(`OUT OF RANGE (${minG}..${maxG} dB)`, 'var(--danger)', 'var(--danger)', 100);
      const pct = Math.max(10, Math.min(94, ((g - minG) / Math.max(1, maxG - minG)) * 100));
      return setGuardBar(`MANUAL GAIN ${g.toFixed(1)} dB (${minG}..${maxG} dB)`, 'var(--ok)', 'var(--brand)', pct.toFixed(0));
    }
    const refl = parseFloat($('in-vsa-refl').value);
    if (!Number.isFinite(refl)) return;
    const paprDb = estimateActivePaprDb();
    const maxPeakDbm = Number(caps.rx_max_peak_input_dbm), hasPeakCap = Number.isFinite(maxPeakDbm);
    const maxRStr = `${caps.rx_max_ref_level_dbm >= 0 ? '+' : ''}${caps.rx_max_ref_level_dbm}`;
    if (refl > caps.rx_max_ref_level_dbm) return setGuardBar(`OVERLOAD (> ${maxRStr} dBm)`, 'var(--danger)', 'var(--danger)', 96);
    if (refl < caps.rx_min_ref_level_dbm) return setGuardBar(`UNDERLOAD (< ${caps.rx_min_ref_level_dbm} dBm)`, 'var(--warn)', 'var(--warn)', 18);
    if (hasPeakCap && (refl + paprDb) > maxPeakDbm) {
      const pkStr = `${maxPeakDbm >= 0 ? '+' : ''}${maxPeakDbm.toFixed(1)}`;
      return setGuardBar(`PEAK OVERLOAD (${(refl + paprDb).toFixed(1)} > ${pkStr} dBm, PAPR ${paprDb.toFixed(1)} dB)`, 'var(--danger)', 'var(--danger)', 96);
    }
    const effMax = hasPeakCap ? Math.min(caps.rx_max_ref_level_dbm, maxPeakDbm - paprDb) : caps.rx_max_ref_level_dbm;
    const pct = Math.max(12, Math.min(92, ((refl - caps.rx_min_ref_level_dbm) / Math.max(1, effMax - caps.rx_min_ref_level_dbm)) * 100));
    setGuardBar(`SAFE (${caps.rx_min_ref_level_dbm}..${effMax >= 0 ? '+' : ''}${effMax.toFixed(1)} dBm)`, 'var(--ok)', 'var(--ok)', pct.toFixed(0));
  }

  function renderCalVersionList(recs) {
    const box = $('cal-ver-list');
    if (!recs.length) {
      box.innerHTML = `<div class="empty-state">${escHtml(t('empty_cal'))}</div>`;
      return;
    }
    box.innerHTML = recs.map((r) => `<div style="padding:11px 18px;display:flex;align-items:center;justify-content:space-between;gap:10px;background:${r.is_active ? 'var(--subtle)' : 'transparent'};">` +
      `<div style="min-width:0;"><div class="mono" style="font-size:12.5px;font-weight:600;display:flex;align-items:center;gap:6px;">` +
      `<span>v${Number(r.version)}</span>${r.is_active ? '<span class="pill pill-ok">ACTIVE</span>' : ''}<span class="faint" style="font-weight:400;">${escHtml(r.model_type)}</span></div>` +
      `<div class="faint truncate" style="font-size:11.5px;margin-top:2px;">${escHtml(r.created_utc)}</div></div>` +
      `${r.is_active ? '' : `<button type="button" data-actv="${Number(r.version)}" class="ctrl-write btn btn-secondary btn-sm">${escHtml(t('btn_activate'))}</button>`}</div>`).join('');
    box.querySelectorAll('[data-actv]').forEach((b) => {
      b.disabled = !state.unlocked;
      b.addEventListener('click', async () => {
        try {
          await A.apiJson('POST', '/api/v1/cal/activate', { version: Number(b.dataset.actv) }, true);
          toast(`Cal v${b.dataset.actv} activated`);
          await Promise.all([A.loadCalibrationAndFixtures(), A.loadInfoAndStations()]);
        } catch (err) { toast(err.message, true); }
      });
    });
  }

  function renderCalPanel() {
    document.querySelectorAll('.cal-tab').forEach((b) => b.dataset.active = String(b.dataset.ctab === state.calTab));
    $('cal-desc').textContent = state.calTab === 'vsa' ? t('cal_vsa_desc') : state.calTab === 'vsg' ? t('cal_vsg_desc') : t('cal_freq_desc');
    $('cal-l1').textContent = state.calTab === 'vsa' ? (state.lang === 'zh' ? '标准源输出功率 (dBm)' : 'SG Output Power (dBm)')
      : state.calTab === 'vsg' ? (state.lang === 'zh' ? '外部频谱仪读数 (dBm)' : 'SA Measured Power (dBm)')
      : (state.lang === 'zh' ? '期望单音频偏 (Hz)' : 'Expected Tone Offset (Hz)');
    if ($('cal-loss-wrap')) $('cal-loss-wrap').classList.toggle('hidden', state.calTab === 'freq');
    if ($('cal-gain-wrap')) $('cal-gain-wrap').classList.toggle('hidden', state.calTab === 'freq');
    $('btn-cal-cw').classList.toggle('hidden', state.calTab !== 'vsg');
    $('btn-cal-cw').textContent = state.calCwOn ? 'CW OFF' : 'CW ON';

    const dbPath = state.info && state.info.calibration && state.info.calibration.db_path;
    if ($('cal-db-label')) {
      $('cal-db-label').textContent = dbPath || 'SQLite WAL';
      $('cal-db-label').title = dbPath || 'SQLite WAL';
    }
    if (!state.calStatus) return;
    $('cal-staged-n').textContent = String(state.calStatus.staged_points || 0);
    if (!$('cal-rep').dataset.hasReport) $('cal-rep').textContent = `${state.calStatus.summary || ''} — ${t('cal_wait')}`;
    renderCalVersionList(state.calStatus.records || []);
  }

  function renderFixtureTable() {
    const fd = state.fixtureData;
    const selectedFix = fd.selected_fixture || 'DEFAULT';
    const opts = [...(fd.fixtures || ['DEFAULT'])];
    if (selectedFix && !opts.includes(selectedFix)) opts.push(selectedFix);
    const fHtml = opts.map((f) => `<option value="${escHtml(f)}">${escHtml(f)}${f === fd.active_fixture ? ' ★' : ''}</option>`).join('');
    if (A.updateSelectSafely) A.updateSelectSafely($('sel-fix'), fHtml, selectedFix);

    const tb = $('loss-tbody');
    state.lossDraft.sort((a, b) => a.freq_hz - b.freq_hz);
    if (!state.lossDraft.length) {
      tb.innerHTML = `<tr><td colspan="3" class="empty-state">${escHtml(t('empty_loss'))}</td></tr>`;
      return;
    }
    tb.innerHTML = state.lossDraft.map((p, i) => `<tr><td>${(p.freq_hz / 1e6).toFixed(2)}</td><td>${Number(p.loss_db).toFixed(2)}</td>` +
      `<td class="text-right"><button type="button" data-dl="${i}" class="ctrl-write btn btn-ghost btn-sm danger" style="height:22px;padding:0 6px;">${escHtml(t('btn_delete'))}</button></td></tr>`).join('');
    tb.querySelectorAll('[data-dl]').forEach((b) => {
      b.disabled = !state.unlocked;
      b.addEventListener('click', () => {
        state.lossDraft.splice(Number(b.dataset.dl), 1);
        state.lossDraftDirty = true;
        state.lossDraftFixture = state.fixtureData.selected_fixture || ($('sel-fix') && $('sel-fix').value) || 'DEFAULT';
        state.lossDraftPort = ($('sel-port') && $('sel-port').value) || 'PORT1';
        renderFixtureTable();
        A.drawLossCurve();
      });
    });
  }

  function renderDiagnostics() {
    if (state.info && state.info.logger) {
      const lg = state.info.logger;
      $('log-st-v').textContent = lg.enabled ? 'ON' : 'OFF';
      $('log-st-v').style.color = lg.enabled ? 'var(--ok)' : 'var(--ink-3)';
      $('log-wr-v').textContent = String(lg.written_count || 0);
      $('log-dr-v').textContent = String(lg.dropped_count || 0);
      $('log-rt-v').textContent = String(lg.rotation_count || 0);
      $('btn-log-toggle').textContent = lg.enabled ? t('log_off') : t('log_on');
      setValIfIdle('sel-log-lvl', lg.level || 'INFO');
      if (lg.directory) setValIfIdle('in-log-dir', lg.directory);
    }
    const errs = (state.instState && state.instState.error_queue) || [];
    $('ov-err-link').textContent = `${errs.length}`;
    $('ov-err-link').style.color = errs.length ? 'var(--warn)' : 'var(--ok)';
    $('err-list').innerHTML = !errs.length
      ? `<div class="ok">${escHtml(t('empty_err'))}</div>`
      : errs.map((e) => `<div class="well" style="padding:8px 10px;">${escHtml(e)}</div>`).join('');
  }

  function renderScpiLog() {
    const box = $('scpi-out');
    box.innerHTML = state.scpiLog.map((l) => `<div class="scpi-line">` +
      `<span style="color:${l.dir === 'tx' ? 'var(--brand)' : 'var(--ok)'};flex-shrink:0;">${l.dir === 'tx' ? `[${escHtml(l.ctx)}] &gt;` : '&lt;'}</span>` +
      `<span style="color:${l.dir === 'tx' ? 'var(--ink)' : 'var(--ink-2)'};">${escHtml(l.txt)}</span></div>`).join('');
    box.scrollTop = box.scrollHeight;
  }

  Object.assign(A, {
    syncRfIndicator, renderOverview, updatePerfBadges, renderResultPanel, renderControlPanel,
    updateGuardrailPreview, renderCalPanel, renderFixtureTable, renderDiagnostics, renderScpiLog
  });
})();
