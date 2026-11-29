(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, t, toast, fmtFreq } = A;

  function collectRxParams() {
    const out = {};
    const raw = ($('in-rx-params') && $('in-rx-params').value.trim()) || '';
    if (!raw) return out;
    raw.split(';').forEach((kv) => {
      const eq = kv.indexOf('=');
      if (eq > 0) out[kv.slice(0, eq).trim()] = kv.slice(eq + 1).trim();
    });
    return out;
  }

  function bindNavigationAndResultsEvents() {
    document.querySelectorAll('.nav-item').forEach((b) => b.addEventListener('click', () => A.goView(b.dataset.view)));
    document.querySelectorAll('[data-jump]').forEach((b) => b.addEventListener('click', () => A.goView(b.dataset.jump)));
    $('lang-zh').addEventListener('click', () => { state.lang = 'zh'; A.applyLanguage(); });
    $('lang-en').addEventListener('click', () => { state.lang = 'en'; A.applyLanguage(); });
    $('btn-theme').addEventListener('click', () => { state.theme = state.theme === 'light' ? 'dark' : 'light'; A.applyTheme(); });

    $('ctx-select').addEventListener('change', (e) => {
      state.ctx = e.target.value;
      state.historyId = null;
      state.specZoom = null;
      state.showingStitchedSpec = false;
      $('res-ctx').textContent = state.ctx;
      $('ctrl-ctx').textContent = state.ctx;
      $('scpi-ctx').textContent = `[${state.ctx}] >`;
      A.loadInstState();
      if (state.view === 'results') A.loadResultsAndTraces();
    });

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
    $('btn-unlock-confirm').addEventListener('click', async () => {
      const tok = $('in-token').value.trim();
      state.token = tok;
      if (state.tokenRequired) {
        try {
          await A.apiJson('POST', '/api/v1/auth/verify', {}, true);
        } catch (err) {
          $('token-err').textContent = err.message;
          $('token-err').classList.remove('hidden');
          return;
        }
      }
      $('unlock-modal').classList.add('hidden');
      state.unlocked = true;
      A.syncLockUI();
      toast(state.lang === 'zh' ? '工程控制已解锁' : 'Engineering Control unlocked');
    });

    $('btn-estop').addEventListener('click', async () => {
      try {
        await A.apiJson('POST', '/api/v1/rf/emergency-stop', {}, true);
        toast(state.lang === 'zh' ? '已执行全部射频急停 (RF OFF)' : 'ALL RF OFF executed');
        await Promise.all([A.loadInfoAndStations(), A.loadInstState()]);
      } catch (err) { toast(err.message, true); }
    });

    // Overview actions
    $('btn-refresh-ov').addEventListener('click', () => { A.loadInfoAndStations(); A.loadInstState(); });
    $('btn-parallel').addEventListener('click', async () => {
      try {
        const rep = await A.apiJson('POST', '/api/v1/stations/parallel-run', {}, true);
        $('par-arb-note').textContent = `${rep.executed_in_parallel ? 'Parallel' : 'Serial'}: ${rep.arbitration_note}`;
        $('par-arb-note').style.color = 'var(--ok)';
        toast(state.lang === 'zh' ? `多工位测试完成 (${(rep.results || []).length} 工位)` : `Stations completed (${(rep.results || []).length})`);
        await A.loadInfoAndStations();
      } catch (err) { toast(err.message, true); }
    });

    // Results actions
    $('const-mode-density').addEventListener('click', () => {
      state.constMode = 'density';
      $('const-mode-density').dataset.active = 'true';
      $('const-mode-scatter').dataset.active = 'false';
      A.loadResultsAndTraces();
    });
    $('const-mode-scatter').addEventListener('click', () => {
      state.constMode = 'scatter';
      $('const-mode-scatter').dataset.active = 'true';
      $('const-mode-density').dataset.active = 'false';
      A.loadResultsAndTraces();
    });

    if ($('btn-drive-alert-close')) {
      $('btn-drive-alert-close').addEventListener('click', A.clearDriveAlert);
    }
    $('btn-init-meas').addEventListener('click', async () => {
      try {
        state.historyId = null;
        state.showingStitchedSpec = false;
        const params = collectRxParams();
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/measure`, { standard: state.std, params }, true);
        A.clearDriveAlert();
        await A.loadResultsAndTraces();
        toast(`${state.ctx} · ${state.std} OK`);
      } catch (err) { toast(err.message, true); }
    });

    if ($('btn-spec-stitch')) {
      $('btn-spec-stitch').addEventListener('click', async () => {
        try {
          state.historyId = null;
          state.specZoom = null;
          state.showingStitchedSpec = true;
          $('btn-spec-zoom-reset').classList.add('hidden');
          const bwHz = state.instState ? state.instState.vsa.bandwidth_hz : 80e6;
          const spanHz = Math.max(80e6, bwHz * 1.5);
          await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/spectrum-stitch`,
            { span_hz: spanHz, rbw_hz: 100e3 }, true);
          await A.loadInstState();
          let stUrl = `/api/v1/inst/${encodeURIComponent(state.ctx)}/trace/STITCHED/spectrum.bin?max_bins=2048`;
          const sb = await A.apiBinary(stUrl);
          const t0 = performance.now();
          state.spec = A.decodeSpectrumBin(sb);
          state.lastBytes.spec = sb.byteLength;
          if (state.spec) {
            $('spec-seg-pill').textContent = `${state.spec.segments} Segments (Stitched)`;
          }
          A.drawSpectrum();
          A.updatePerfBadges(performance.now() - t0);
          toast(`Wide Spectrum Stitch (${(spanHz / 1e6).toFixed(0)} MHz) OK`);
        } catch (err) { toast(err.message, true); }
      });
    }

    $('btn-mask-stitch').addEventListener('click', async () => {
      try {
        state.historyId = null;
        state.showingStitchedSpec = false;
        const bwHz = state.instState ? state.instState.vsa.bandwidth_hz : 80e6;
        const params = Object.assign({ bw: String(Math.max(20, Math.round(bwHz / 1e6))) }, collectRxParams());
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/mask-stitch`,
          { standard: state.std, span_hz: Math.max(80e6, bwHz * 1.5), rbw_hz: 100e3, params }, true);
        await A.loadResultsAndTraces();
        toast(`${state.std} Mask Stitch OK`);
      } catch (err) { toast(err.message, true); }
    });

    $('btn-export-csv').addEventListener('click', () => {
      if (!state.resultObj) return toast(t('empty_result'), true);
      const rows = [['Metric', 'Value', 'Unit'], ...(state.resultObj.metrics || []).map((m) => [m.name, m.value, m.unit || ''])];
      const csv = rows.map((r) => r.map((x) => `"${String(x).replace(/"/g, '""')}"`).join(',')).join('\n');
      const blob = new Blob([csv], { type: 'text/csv;charset=utf-8' });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = `astrolabe_${state.ctx}_${state.std}_${Date.now()}.csv`;
      a.click();
      URL.revokeObjectURL(a.href);
    });

    // Spectrum hover & drag-to-zoom (server-side re-slicing!)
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
      state.specHover = Math.round(u * (state.spec.bins - 1));
      const f = state.spec.startHz + u * state.spec.spacingHz * Math.max(1, state.spec.bins - 1);
      $('spec-readout').textContent = `${fmtFreq(f)} · Peak ${state.spec.max[state.specHover].toFixed(2)} dBm`;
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
        state.specZoom = { startHz: state.spec.startHz + u1 * span, stopHz: state.spec.startHz + u2 * span };
        $('btn-spec-zoom-reset').classList.remove('hidden');
        A.loadResultsAndTraces();
      } else {
        A.drawSpectrum();
      }
    });
    cvSpec.addEventListener('mouseleave', () => { state.specHover = -1; A.drawSpectrum(); });
    $('btn-spec-zoom-reset').addEventListener('click', () => {
      state.specZoom = null;
      $('btn-spec-zoom-reset').classList.add('hidden');
      A.loadResultsAndTraces();
    });

    // Time-domain hover
    const cvTime = $('cv-time');
    cvTime.addEventListener('mousemove', (e) => {
      if (!state.timeData || !state.timeData.buckets) return;
      const r = cvTime.getBoundingClientRect(), padL = 48, padR = 14, pw = r.width - padL - padR;
      if (pw <= 0) return;
      const u = Math.max(0, Math.min(1, (e.clientX - r.left - padL) / pw));
      state.timeHover = Math.round(u * (state.timeData.buckets - 1));
      const durS = Number.isFinite(state.timeData.durationS) ? state.timeData.durationS : 0;
      const us = u * durS * 1e6;
      $('time-readout').textContent = `${us.toFixed(1)} µs · Peak ${state.timeData.max[state.timeHover].toFixed(2)} dBm · Avg ${state.timeData.avg[state.timeHover].toFixed(2)} dBm`;
      A.drawTimeDomain();
    });
    cvTime.addEventListener('mouseleave', () => { state.timeHover = -1; A.drawTimeDomain(); });

  }

  function bindControlPanelEvents() {
    // Control panel handlers
    document.querySelectorAll('.qfreq').forEach((b) => b.addEventListener('click', () => {
      $(b.dataset.t === 'vsa' ? 'in-vsa-f' : 'in-vsg-f').value = b.dataset.v;
    }));
    $('in-vsa-refl').addEventListener('input', A.updateGuardrailPreview);
    if ($('in-vsa-gain')) $('in-vsa-gain').addEventListener('input', A.updateGuardrailPreview);

    function collectVsaPayload() {
      const chs = $('in-vsa-ch').value.split(',').map((s) => parseInt(s.trim(), 10)).filter((n) => !isNaN(n) && n >= 0);
      const lossVal = A.parseOptionalNumber($('in-vsa-loss').value, 'VSA Path Loss Override');
      const gainVal = A.parseOptionalNumber($('in-vsa-gain') ? $('in-vsa-gain').value : '', 'VSA Gain Lock');
      const trigLvl = A.parseOptionalNumber($('in-vsa-trig-lvl').value, 'Trigger Level');
      return {
        center_freq_hz: A.parseRequiredNumber($('in-vsa-f').value, 'VSA Frequency (MHz)') * 1e6,
        sample_rate_hz: A.parseRequiredNumber($('in-vsa-srate').value, 'VSA Sample Rate (MS/s)') * 1e6,
        bandwidth_hz: A.parseRequiredNumber($('in-vsa-bw').value, 'VSA Bandwidth (MHz)') * 1e6,
        ref_level_dbm: A.parseRequiredNumber($('in-vsa-refl').value, 'VSA Reference Level (dBm)'),
        capture_time_s: A.parseRequiredNumber($('in-vsa-time').value, 'Capture Time (ms)') * 1e-3,
        capture_count: parseInt($('in-vsa-count').value, 10) || 1,
        trigger_source: $('in-vsa-trig').value,
        trigger_level_dbm: trigLvl === undefined ? -30.0 : trigLvl,
        stitch_mode: $('chk-vsa-stitch').checked ? 'AUTO' : 'OFF',
        mask_auto_gain: $('chk-vsa-again').checked,
        channels: chs.length ? chs : [0],
        path_loss_override_db: lossVal === undefined ? null : lossVal,
        hw_gain_override_db: gainVal === undefined ? null : gainVal
      };
    }

    if ($('in-rx-std')) {
      $('in-rx-std').addEventListener('change', () => {
        state.std = $('in-rx-std').value || state.std;
        A.syncStandardTabs();
        A.renderControlPanel();
      });
    }

    async function syncRxStandardParams() {
      const targetStd = ($('in-rx-std') && $('in-rx-std').value) ? $('in-rx-std').value : state.std;
      state.std = targetStd;
      const params = collectRxParams();
      await A.apiJson('PUT', `/api/v1/inst/${encodeURIComponent(state.ctx)}/standard-params`,
        { standard: targetStd, params }, true);
    }

    $('btn-save-vsa').addEventListener('click', async () => {
      try {
        await A.apiJson('PATCH', `/api/v1/inst/${encodeURIComponent(state.ctx)}/vsa`, collectVsaPayload(), true);
        await syncRxStandardParams();
        await A.loadInstState();
        toast('VSA updated');
      } catch (err) { toast(err.message, true); }
    });

    $('btn-apply-vsa').addEventListener('click', async () => {
      try {
        await A.apiJson('PATCH', `/api/v1/inst/${encodeURIComponent(state.ctx)}/vsa`, collectVsaPayload(), true);
        await syncRxStandardParams();
        state.historyId = null;
        state.showingStitchedSpec = false;
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/measure`,
          { standard: state.std, params: collectRxParams() }, true);
        A.clearDriveAlert();
        A.goView('results');
      } catch (err) { toast(err.message, true); }
    });

    function collectVsgPayload() {
      const chs = $('in-vsg-ch').value.split(',').map((s) => parseInt(s.trim(), 10)).filter((n) => !isNaN(n) && n >= 0);
      const lossVal = A.parseOptionalNumber($('in-vsg-loss').value, 'VSG Path Loss Override');
      const gainVal = A.parseOptionalNumber($('in-vsg-gain') ? $('in-vsg-gain').value : '', 'VSG Gain Lock');
      return {
        center_freq_hz: A.parseRequiredNumber($('in-vsg-f').value, 'VSG Frequency (MHz)') * 1e6,
        power_dbm: A.parseRequiredNumber($('in-vsg-p').value, 'VSG Power (dBm)'),
        repeat_count: parseInt($('in-vsg-rep').value, 10) || 0,
        channels: chs.length ? chs : [0],
        path_loss_override_db: lossVal === undefined ? null : lossVal,
        hw_gain_override_db: gainVal === undefined ? null : gainVal
      };
    }

    $('btn-save-vsg').addEventListener('click', async () => {
      try {
        await A.apiJson('PATCH', `/api/v1/inst/${encodeURIComponent(state.ctx)}/vsg`, collectVsgPayload(), true);
        await A.loadInstState();
        toast('VSG updated');
      } catch (err) { toast(err.message, true); }
    });

    $('wf-gen-btn').addEventListener('click', () => {
      $('wf-gen-box').classList.remove('hidden'); $('wf-file-box').classList.add('hidden');
      $('wf-gen-btn').dataset.active = 'true'; $('wf-file-btn').dataset.active = 'false';
    });
    $('wf-file-btn').addEventListener('click', () => {
      $('wf-gen-box').classList.add('hidden'); $('wf-file-box').classList.remove('hidden');
      $('wf-file-btn').dataset.active = 'true'; $('wf-gen-btn').dataset.active = 'false';
    });

    $('btn-wf-load').addEventListener('click', async () => {
      try {
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/vsg/load`, { path: $('in-wf-path').value.trim() }, true);
        await A.loadInstState();
        toast('SigMF waveform loaded');
      } catch (err) { toast(err.message, true); }
    });

    $('btn-rf-toggle').addEventListener('click', async () => {
      const wasOn = $('btn-rf-toggle').dataset.on === 'true';
      try {
        if (wasOn) {
          await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/vsg/stop`, {}, true);
        } else {
          await A.apiJson('PATCH', `/api/v1/inst/${encodeURIComponent(state.ctx)}/vsg`, collectVsgPayload(), true);
          const params = {};
          const rawP = $('in-wf-params').value.trim();
          if (rawP) {
            rawP.split(';').forEach((kv) => {
              const eq = kv.indexOf('=');
              if (eq > 0) params[kv.slice(0, eq).trim()] = kv.slice(eq + 1).trim();
            });
          }
          const body = $('wf-gen-btn').dataset.active === 'true'
            ? { standard: $('in-wf-std').value, params }
            : {};
          await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/vsg/play`, body, true);
        }
        await Promise.all([A.loadInstState(), A.loadInfoAndStations()]);
      } catch (err) { toast(err.message, true); }
    });

    $('btn-rst').addEventListener('click', async () => {
      try {
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/reset`, {}, true);
        await Promise.all([A.loadInstState(), A.loadInfoAndStations()]);
        toast(`${state.ctx} *RST OK`);
      } catch (err) { toast(err.message, true); }
    });

  }


  Object.assign(A, {
    collectRxParams, bindNavigationAndResultsEvents, bindControlPanelEvents
  });
})();
