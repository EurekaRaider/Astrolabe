(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, t, toast, fmtFreq } = A;

  function collectRxParams() {
    const raw = ($('in-rx-params') && $('in-rx-params').value) || '';
    return A.parseKvString ? A.parseKvString(raw) : {};
  }

  function parseChannelList(raw, label) {
    const s = (raw == null ? '' : String(raw)).trim();
    if (!s) throw new Error(`Missing channel list for ${label}`);
    const parts = s.split(',').map((p) => p.trim()).filter(Boolean);
    if (!parts.length) throw new Error(`Invalid channel list for ${label}: '${s}'`);
    return parts.map((p) => {
      if (!/^\d+$/.test(p)) throw new Error(`Invalid channel index in ${label}: '${p}'`);
      return Number(p);
    });
  }

  function parseIntegerMin(raw, label, minVal) {
    const s = (raw == null ? '' : String(raw)).trim();
    if (!/^-?\d+$/.test(s)) throw new Error(`Invalid integer for ${label}: '${s}'`);
    const n = Number(s);
    if (!Number.isSafeInteger(n) || n < minVal) {
      throw new Error(`${label} must be an integer >= ${minVal}`);
    }
    return n;
  }

  function isAutoLossToken(tok) {
    return /^(AUTO|OFF|TABLE|TABL)$/i.test(tok);
  }

  function parseLossOverrideInput(raw, label) {
    const s = (raw == null ? '' : String(raw)).trim();
    if (!s || isAutoLossToken(s)) {
      return { path_loss_override_db: null, channel_loss_override_db: [] };
    }
    if (s.includes('|')) {
      const chVals = s.split('|').map((seg) => {
        const tok = seg.trim();
        if (!tok) throw new Error(`Empty channel entry in ${label}: '${s}'`);
        if (isAutoLossToken(tok)) return null;
        const v = Number(tok);
        if (!Number.isFinite(v)) throw new Error(`Invalid numeric value in ${label}: '${tok}'`);
        return v;
      });
      const anySet = chVals.some((v) => v !== null);
      return { path_loss_override_db: null, channel_loss_override_db: anySet ? chVals : [] };
    }
    const v = Number(s);
    if (!Number.isFinite(v)) throw new Error(`Invalid numeric value for ${label}: '${s}'`);
    return { path_loss_override_db: v, channel_loss_override_db: [] };
  }

  function collectVsaPayload() {
    const lossPatch = parseLossOverrideInput($('in-vsa-loss').value, 'VSA Path Loss Override');
    const gainVal = A.parseOptionalAutoNumber($('in-vsa-gain') ? $('in-vsa-gain').value : '', 'VSA Gain Lock');
    const trigLvl = A.parseOptionalNumber($('in-vsa-trig-lvl').value, 'Trigger Level');
    return {
      center_freq_hz: A.parseRequiredNumber($('in-vsa-f').value, 'VSA Frequency (MHz)') * 1e6,
      sample_rate_hz: A.parseRequiredNumber($('in-vsa-srate').value, 'VSA Sample Rate (MS/s)') * 1e6,
      bandwidth_hz: A.parseRequiredNumber($('in-vsa-bw').value, 'VSA Bandwidth (MHz)') * 1e6,
      ref_level_dbm: A.parseRequiredNumber($('in-vsa-refl').value, 'VSA Reference Level (dBm)'),
      capture_time_s: A.parseRequiredNumber($('in-vsa-time').value, 'Capture Time (ms)') * 1e-3,
      capture_count: parseIntegerMin($('in-vsa-count').value, 'Capture Count', 1),
      trigger_source: $('in-vsa-trig').value,
      trigger_level_dbm: trigLvl === undefined ? -30.0 : trigLvl,
      stitch_mode: $('chk-vsa-stitch').checked ? 'AUTO' : 'OFF',
      mask_auto_gain: $('chk-vsa-again').checked,
      channels: parseChannelList($('in-vsa-ch').value, 'VSA Channels'),
      path_loss_override_db: lossPatch.path_loss_override_db,
      channel_loss_override_db: lossPatch.channel_loss_override_db,
      hw_gain_override_db: gainVal === undefined ? null : gainVal
    };
  }

  function collectVsgPayload() {
    const lossPatch = parseLossOverrideInput($('in-vsg-loss').value, 'VSG Path Loss Override');
    const gainVal = A.parseOptionalAutoNumber($('in-vsg-gain') ? $('in-vsg-gain').value : '', 'VSG Gain Lock');
    return {
      center_freq_hz: A.parseRequiredNumber($('in-vsg-f').value, 'VSG Frequency (MHz)') * 1e6,
      power_dbm: A.parseRequiredNumber($('in-vsg-p').value, 'VSG Power (dBm)'),
      repeat_count: parseIntegerMin($('in-vsg-rep').value, 'Repeat Count', 0),
      channels: parseChannelList($('in-vsg-ch').value, 'VSG Channels'),
      path_loss_override_db: lossPatch.path_loss_override_db,
      channel_loss_override_db: lossPatch.channel_loss_override_db,
      hw_gain_override_db: gainVal === undefined ? null : gainVal
    };
  }

  async function persistVsaAndRxParams(ctxOverride = null) {
    const targetCtx = ctxOverride || state.ctx;
    const vsaPayload = collectVsaPayload();
    const targetStd = ($('in-rx-std') && $('in-rx-std').value) ? $('in-rx-std').value : state.std;
    if (state.ctx === targetCtx) state.std = targetStd;
    const params = collectRxParams();
    await A.apiJson('PATCH', `/api/v1/inst/${encodeURIComponent(targetCtx)}/vsa`, vsaPayload, true);
    await A.apiJson('PUT', `/api/v1/inst/${encodeURIComponent(targetCtx)}/standard-params`,
      { standard: targetStd, params }, true);
    if (state.ctx === targetCtx) {
      state.vsaDirty = false;
      state.rxParamsDirty = false;
      await A.loadInstState();
    }
    return { targetCtx, targetStd, params };
  }

  async function confirmUnlockModal() {
    const candidateTok = $('in-token').value.trim();
    if (state.tokenRequired || !state.info) {
      try {
        const hdrs = { 'Accept': 'application/json', 'Content-Type': 'application/json' };
        if (candidateTok) hdrs['X-Astrolabe-Token'] = candidateTok;
        const resp = await fetch('/api/v1/auth/verify', { method: 'POST', headers: hdrs, body: '{}' });
        const data = await resp.json().catch(() => ({}));
        if (!resp.ok) {
          if (resp.status === 403 || data.code === 'INVALID_TOKEN') {
            state.tokenRequired = true;
            $('token-field-wrap').classList.remove('hidden');
            $('in-token').focus();
          }
          throw new Error(data.error || `HTTP ${resp.status}`);
        }
        if (data.token_required !== undefined) state.tokenRequired = Boolean(data.token_required);
      } catch (err) {
        $('token-err').textContent = err.message;
        $('token-err').classList.remove('hidden');
        return;
      }
    }
    state.token = candidateTok;
    $('unlock-modal').classList.add('hidden');
    state.unlocked = true;
    A.syncLockUI();
    toast(state.lang === 'zh' ? '工程控制已解锁' : 'Engineering Control unlocked');
  }

  function bindLockModalEvents() {
    $('btn-lock').addEventListener('click', () => {
      if (state.unlocked) {
        state.unlocked = false;
        A.syncLockUI();
        toast(state.lang === 'zh' ? '已恢复只读监控模式' : 'Read-Only mode restored');
      } else {
        A.openUnlockModal();
      }
    });
    $('btn-unlock-banner').addEventListener('click', A.openUnlockModal);
    $('btn-unlock-cancel').addEventListener('click', () => $('unlock-modal').classList.add('hidden'));
    $('btn-unlock-confirm').addEventListener('click', confirmUnlockModal);
    $('in-token').addEventListener('keydown', (e) => {
      if (e.key === 'Enter') { e.preventDefault(); confirmUnlockModal(); }
    });
    $('unlock-modal').addEventListener('click', (e) => {
      if (e.target === $('unlock-modal')) $('unlock-modal').classList.add('hidden');
    });
    document.addEventListener('keydown', (e) => {
      if (e.key === 'Escape' && !$('unlock-modal').classList.contains('hidden')) {
        $('unlock-modal').classList.add('hidden');
      }
    });
  }

  function bindHeaderAndOverviewEvents() {
    document.querySelectorAll('.nav-item').forEach((b) => b.addEventListener('click', () => A.goView(b.dataset.view)));
    document.querySelectorAll('[data-jump]').forEach((b) => b.addEventListener('click', () => A.goView(b.dataset.jump)));
    $('lang-zh').addEventListener('click', () => { state.lang = 'zh'; A.applyLanguage(); });
    $('lang-en').addEventListener('click', () => { state.lang = 'en'; A.applyLanguage(); });
    $('btn-theme').addEventListener('click', () => {
      state.theme = state.theme === 'light' ? 'dark' : 'light';
      A.applyTheme();
    });
    $('ctx-select').addEventListener('change', async (e) => {
      const ok = await A.selectContextAndStandard(e.target.value, state.std, null);
      if (!ok) return;
      if (state.view === 'results') A.loadResultsAndTraces();
      else if (state.view === 'calibration') A.loadCalibrationAndFixtures(true);
    });
    bindLockModalEvents();

    $('btn-estop').addEventListener('click', async () => {
      try {
        await A.apiJson('POST', '/api/v1/rf/emergency-stop', {}, true);
        toast(state.lang === 'zh' ? '已执行全部射频急停 (RF OFF)' : 'ALL RF OFF executed');
        await Promise.all([A.loadInfoAndStations(), A.loadInstState()]);
      } catch (err) {
        toast(err.message, true);
        if (err.code === 'INVALID_TOKEN' || err.status === 401) A.openUnlockModal();
      }
    });
    $('btn-refresh-ov').addEventListener('click', () => { A.loadInfoAndStations(); A.loadInstState(); });
    $('btn-parallel').addEventListener('click', async () => {
      try {
        const rep = await A.apiJson('POST', '/api/v1/stations/parallel-run', {}, true);
        const note = `${rep.executed_in_parallel ? 'Parallel' : 'Serial'}: ${rep.arbitration_note}`;
        state.lastArbNote = note;
        $('par-arb-note').textContent = note;
        $('par-arb-note').style.color = 'var(--ok)';
        toast(state.lang === 'zh' ? `多工位测试完成 (${(rep.results || []).length} 工位)` : `Stations completed (${(rep.results || []).length})`);
        await A.loadInfoAndStations();
      } catch (err) { toast(err.message, true); }
    });
  }

  async function runWideSpectrumStitch() {
    const stitchId = (state.stitchReqId = (state.stitchReqId || 0) + 1);
    const targetCtx = state.ctx;
    try {
      if (state.unlocked && (state.vsaDirty || state.rxParamsDirty)) await persistVsaAndRxParams(targetCtx);
      if (stitchId !== state.stitchReqId || state.ctx !== targetCtx) return;
      const bwHz = state.instState ? state.instState.vsa.bandwidth_hz : 80e6;
      const mult = (state.std === 'LTE' || state.std === 'NR5G') ? 3.2 : 1.5;
      const spanHz = Math.min(1.2e9, Math.max(80e6, bwHz * mult));
      await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(targetCtx)}/spectrum-stitch`,
        { span_hz: spanHz, rbw_hz: 100e3 }, true);
      if (stitchId !== state.stitchReqId || state.ctx !== targetCtx) return;
      state.historyId = null;
      state.specZoom = null;
      state.showingStitchedSpec = true;
      $('btn-spec-zoom-reset').classList.add('hidden');
      A.clearDriveAlert();
      await A.loadInstState();
      if (stitchId !== state.stitchReqId || state.ctx !== targetCtx) return;
      const reqId = ++state.traceReqId;
      const sb = await A.apiBinary(`/api/v1/inst/${encodeURIComponent(targetCtx)}/trace/STITCHED/spectrum.bin?max_bins=2048`);
      if (reqId !== state.traceReqId || stitchId !== state.stitchReqId || state.ctx !== targetCtx) return;
      const t0 = performance.now();
      state.spec = A.decodeSpectrumBin(sb);
      state.lastBytes.spec = sb.byteLength;
      if (state.spec) $('spec-seg-pill').textContent = `${state.spec.segments} Segments (Stitched)`;
      if ($('btn-mask-overlay')) $('btn-mask-overlay').classList.add('hidden');
      A.drawSpectrum();
      A.updatePerfBadges(performance.now() - t0);
      toast(`Wide Spectrum Stitch (${(spanHz / 1e6).toFixed(0)} MHz) OK`);
    } catch (err) {
      if (stitchId === state.stitchReqId && state.ctx === targetCtx) toast(err.message, true);
    }
  }

  function exportMetricsCsv() {
    if (!state.resultObj) return toast(t('empty_result'), true);
    const rows = [['Metric', 'Value', 'Unit'],
      ...(state.resultObj.metrics || []).map((m) => [m.name, m.value, m.unit || ''])];
    const csv = rows.map((r) => r.map((x) => `"${String(x ?? '').replace(/"/g, '""')}"`).join(',')).join('\n');
    const blob = new Blob([csv], { type: 'text/csv;charset=utf-8' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `astrolabe_${state.ctx}_${state.std}_${Date.now()}.csv`;
    a.click();
    URL.revokeObjectURL(a.href);
  }

  function bindResultsActionEvents() {
    const setConstMode = (mode) => {
      state.constMode = mode;
      $('const-mode-density').dataset.active = String(mode === 'density');
      $('const-mode-scatter').dataset.active = String(mode === 'scatter');
      A.loadResultsAndTraces();
    };
    $('const-mode-density').addEventListener('click', () => setConstMode('density'));
    $('const-mode-scatter').addEventListener('click', () => setConstMode('scatter'));
    if ($('btn-drive-alert-close')) $('btn-drive-alert-close').addEventListener('click', A.clearDriveAlert);
    $('btn-init-meas').addEventListener('click', async () => {
      ++state.stitchReqId; const targetCtx = state.ctx, targetStd = state.std, params = collectRxParams();
      try {
        if (state.unlocked && (state.vsaDirty || state.rxParamsDirty)) await persistVsaAndRxParams(targetCtx);
        if (state.ctx === targetCtx) { state.historyId = null; state.showingStitchedSpec = false; }
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(targetCtx)}/measure`,
          { standard: targetStd, params }, true);
        if (state.ctx === targetCtx) { A.clearDriveAlert(); await A.loadResultsAndTraces(); }
        toast(`${targetCtx} · ${targetStd} OK`);
      } catch (err) { toast(err.message, true); }
    });
    if ($('btn-spec-stitch')) $('btn-spec-stitch').addEventListener('click', runWideSpectrumStitch);
    $('btn-mask-stitch').addEventListener('click', async () => {
      ++state.stitchReqId; const targetCtx = state.ctx, targetStd = state.std, snapParams = collectRxParams(), snapState = state.instState;
      try {
        if (state.unlocked && (state.vsaDirty || state.rxParamsDirty)) await persistVsaAndRxParams(targetCtx);
        if (state.ctx !== targetCtx) return;
        state.historyId = null; state.showingStitchedSpec = false;
        const plan = A.resolveMaskStitchPlan
          ? A.resolveMaskStitchPlan(targetStd, snapParams, state.instState || snapState)
          : { params: snapParams, spanHz: 80e6, rbwHz: 100e3 };
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(targetCtx)}/mask-stitch`,
          { standard: targetStd, span_hz: plan.spanHz, rbw_hz: plan.rbwHz, params: plan.params }, true);
        if (state.ctx === targetCtx) { A.clearDriveAlert(); await A.loadResultsAndTraces(); }
        toast(`${targetStd} Mask Stitch (${(plan.spanHz / 1e6).toFixed(0)} MHz) OK`);
      } catch (err) { toast(err.message, true); }
    });
    $('btn-export-csv').addEventListener('click', exportMetricsCsv);
  }

  function bindSpectrumCanvasEvents() {
    const cvSpec = $('cv-spectrum');
    cvSpec.addEventListener('mousedown', (e) => {
      if (!state.spec || !state.spec.bins) return;
      const r = cvSpec.getBoundingClientRect();
      state.specDrag = { x0: e.clientX - r.left, x1: e.clientX - r.left };
    });
    cvSpec.addEventListener('mousemove', (e) => {
      if (!state.spec || !state.spec.bins) return;
      const r = cvSpec.getBoundingClientRect(), padL = 48, padR = 14, pw = r.width - padL - padR;
      if (pw <= 0) return;
      const x = e.clientX - r.left;
      if (state.specDrag) state.specDrag.x1 = x;
      const u = Math.max(0, Math.min(1, (x - padL) / pw));
      const nextHover = Math.round(u * (state.spec.bins - 1));
      if (!state.specDrag && nextHover === state.specHover) return;
      state.specHover = nextHover;
      const f = state.spec.startHz + u * state.spec.spacingHz * Math.max(1, state.spec.bins - 1);
      const pk = state.spec.max[state.specHover];
      $('spec-readout').textContent = `${fmtFreq(f)} · Peak ${Number.isFinite(pk) ? `${pk.toFixed(2)} dBm` : '--'}`;
      A.drawSpectrum();
    });
    window.addEventListener('mouseup', () => {
      if (!state.specDrag || !state.spec || !state.spec.bins) return;
      const r = cvSpec.getBoundingClientRect(), padL = 48, padR = 14, pw = r.width - padL - padR;
      const x1 = Math.min(state.specDrag.x0, state.specDrag.x1);
      const x2 = Math.max(state.specDrag.x0, state.specDrag.x1);
      state.specDrag = null;
      if (x2 - x1 > 18 && pw > 0) {
        const u1 = Math.max(0, Math.min(1, (x1 - padL) / pw));
        const u2 = Math.max(0, Math.min(1, (x2 - padL) / pw));
        const span = state.spec.spacingHz * Math.max(1, state.spec.bins - 1);
        if (Number.isFinite(span) && span > 0 && u2 > u1) {
          state.specZoom = { startHz: state.spec.startHz + u1 * span, stopHz: state.spec.startHz + u2 * span };
          $('btn-spec-zoom-reset').classList.remove('hidden');
          A.loadResultsAndTraces();
          return;
        }
      }
      A.drawSpectrum();
    });
    cvSpec.addEventListener('mouseleave', () => { state.specHover = -1; A.drawSpectrum(); });
    $('btn-spec-zoom-reset').addEventListener('click', () => {
      state.specZoom = null;
      $('btn-spec-zoom-reset').classList.add('hidden');
      A.loadResultsAndTraces();
    });
  }

  function bindTimeCanvasEvents() {
    const cvTime = $('cv-time');
    cvTime.addEventListener('mousemove', (e) => {
      if (!state.timeData || !state.timeData.buckets) return;
      const r = cvTime.getBoundingClientRect(), padL = 48, padR = 14, pw = r.width - padL - padR;
      if (pw <= 0) return;
      const u = Math.max(0, Math.min(1, (e.clientX - r.left - padL) / pw));
      const nextHover = Math.round(u * (state.timeData.buckets - 1));
      if (nextHover === state.timeHover) return;
      state.timeHover = nextHover;
      const durS = Number.isFinite(state.timeData.durationS) ? state.timeData.durationS : 0;
      const pk = state.timeData.max[state.timeHover], av = state.timeData.avg[state.timeHover];
      $('time-readout').textContent = `${(u * durS * 1e6).toFixed(1)} µs · Peak ${Number.isFinite(pk) ? `${pk.toFixed(2)} dBm` : '--'} · Avg ${Number.isFinite(av) ? `${av.toFixed(2)} dBm` : '--'}`;
      A.drawTimeDomain();
    });
    cvTime.addEventListener('mouseleave', () => { state.timeHover = -1; A.drawTimeDomain(); });
  }

  function bindNavigationAndResultsEvents() {
    bindHeaderAndOverviewEvents();
    bindResultsActionEvents();
    bindSpectrumCanvasEvents();
    bindTimeCanvasEvents();
  }

  function bindVsaControlEvents() {
    const vsaIds = [
      'in-vsa-f', 'in-vsa-srate', 'in-vsa-bw', 'in-vsa-refl', 'in-vsa-time', 'in-vsa-count',
      'in-vsa-trig', 'in-vsa-trig-lvl', 'in-vsa-loss', 'in-vsa-gain', 'in-vsa-ch',
      'chk-vsa-stitch', 'chk-vsa-again'
    ];
    vsaIds.forEach((id) => {
      const el = $(id);
      if (!el) return;
      el.addEventListener('input', () => { state.vsaDirty = true; });
      el.addEventListener('change', () => { state.vsaDirty = true; });
    });
    document.querySelectorAll('.qfreq').forEach((b) => b.addEventListener('click', () => {
      const isVsa = b.dataset.t === 'vsa';
      $(isVsa ? 'in-vsa-f' : 'in-vsg-f').value = b.dataset.v;
      if (isVsa) state.vsaDirty = true;
      else state.vsgDirty = true;
    }));
    $('in-vsa-refl').addEventListener('input', A.updateGuardrailPreview);
    if ($('in-vsa-gain')) $('in-vsa-gain').addEventListener('input', A.updateGuardrailPreview);

    if ($('in-rx-std')) {
      $('in-rx-std').addEventListener('change', async () => {
        await A.selectContextAndStandard(state.ctx, $('in-rx-std').value || state.std, null);
        A.updateGuardrailPreview();
        if (state.view === 'results') A.loadResultsAndTraces();
      });
    }
    if ($('in-rx-params')) {
      $('in-rx-params').addEventListener('input', () => { state.rxParamsDirty = true; A.updateGuardrailPreview(); });
      $('in-rx-params').addEventListener('change', () => {
        state.rxParamsDirty = true;
        A.updateGuardrailPreview();
        if (A.renderStandardBuilder) A.renderStandardBuilder('rx');
      });
    }
    $('btn-save-vsa').addEventListener('click', async () => {
      try { await persistVsaAndRxParams(); toast('VSA updated'); } catch (err) { toast(err.message, true); }
    });
    $('btn-apply-vsa').addEventListener('click', async () => {
      ++state.stitchReqId; const targetCtx = state.ctx;
      try {
        const saved = await persistVsaAndRxParams(targetCtx);
        if (state.ctx === targetCtx) { state.historyId = null; state.showingStitchedSpec = false; }
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(targetCtx)}/measure`,
          { standard: saved.targetStd, params: saved.params }, true);
        if (state.ctx === targetCtx) { A.clearDriveAlert(); A.goView('results'); }
      } catch (err) { toast(err.message, true); }
    });
  }

  async function toggleRfOutput() {
    const targetCtx = state.ctx;
    const wasOn = $('btn-rf-toggle').dataset.on === 'true';
    try {
      if (wasOn) {
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(targetCtx)}/vsg/stop`, {}, true);
      } else {
        const params = A.parseKvString ? A.parseKvString($('in-wf-params').value) : {};
        const body = $('wf-gen-btn').dataset.active === 'true' ? { standard: $('in-wf-std').value, params } : {};
        await A.apiJson('PATCH', `/api/v1/inst/${encodeURIComponent(targetCtx)}/vsg`, collectVsgPayload(), true);
        if (state.ctx === targetCtx) state.vsgDirty = false;
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(targetCtx)}/vsg/play`, body, true);
      }
      await Promise.all([A.loadInstState(), A.loadInfoAndStations()]);
    } catch (err) { toast(err.message, true); }
  }

  function bindVsgControlEvents() {
    ['in-vsg-f', 'in-vsg-p', 'in-vsg-rep', 'in-vsg-loss', 'in-vsg-gain', 'in-vsg-ch'].forEach((id) => {
      const el = $(id);
      if (!el) return;
      el.addEventListener('input', () => { state.vsgDirty = true; });
      el.addEventListener('change', () => { state.vsgDirty = true; });
    });
    if ($('in-wf-std')) $('in-wf-std').addEventListener('change', () => { if (A.renderStandardBuilder) A.renderStandardBuilder('tx'); });
    if ($('in-wf-params')) $('in-wf-params').addEventListener('change', () => { if (A.renderStandardBuilder) A.renderStandardBuilder('tx'); });
    $('btn-save-vsg').addEventListener('click', async () => {
      const targetCtx = state.ctx;
      try {
        await A.apiJson('PATCH', `/api/v1/inst/${encodeURIComponent(targetCtx)}/vsg`, collectVsgPayload(), true);
        if (state.ctx === targetCtx) { state.vsgDirty = false; await A.loadInstState(); }
        toast('VSG updated');
      } catch (err) {
        if (state.ctx === targetCtx) await Promise.all([A.loadInstState(), A.loadInfoAndStations()]).catch(() => {});
        toast(err.message, true);
      }
    });
    const setWfSource = (isGen) => {
      $('wf-gen-box').classList.toggle('hidden', !isGen);
      $('wf-file-box').classList.toggle('hidden', isGen);
      $('wf-gen-btn').dataset.active = String(isGen);
      $('wf-file-btn').dataset.active = String(!isGen);
      if (isGen && A.renderStandardBuilder) A.renderStandardBuilder('tx');
      else if (!isGen && $('wf-std-builder')) $('wf-std-builder').classList.add('hidden');
    };
    $('wf-gen-btn').addEventListener('click', () => setWfSource(true));
    $('wf-file-btn').addEventListener('click', () => setWfSource(false));
    $('btn-wf-load').addEventListener('click', async () => {
      try {
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/vsg/load`, { path: $('in-wf-path').value.trim() }, true);
        await A.loadInstState(); toast('SigMF waveform loaded');
      } catch (err) { toast(err.message, true); }
    });
    $('btn-rf-toggle').addEventListener('click', toggleRfOutput);
    $('btn-rst').addEventListener('click', async () => {
      const targetCtx = state.ctx;
      try {
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(targetCtx)}/reset`, {}, true);
        if (state.ctx === targetCtx) {
          ++state.stitchReqId; ++state.traceReqId; state.showingStitchedSpec = false;
          state.historyId = null; state.specZoom = null; state.vsaDirty = state.vsgDirty = state.rxParamsDirty = false;
          if ($('btn-spec-zoom-reset')) $('btn-spec-zoom-reset').classList.add('hidden');
          if (A.clearDriveAlert) A.clearDriveAlert();
          await Promise.all([A.loadInstState(), A.loadInfoAndStations()]);
        } else await A.loadInfoAndStations();
        toast(`${targetCtx} *RST OK`);
      } catch (err) { toast(err.message, true); }
    });
  }

  function bindControlPanelEvents() { bindVsaControlEvents(); bindVsgControlEvents(); }

  Object.assign(A, { collectRxParams, persistVsaAndRxParams, bindNavigationAndResultsEvents, bindControlPanelEvents });
})();
