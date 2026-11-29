(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, t, toast } = A;

  function parseOptionalNumber(raw, label) {
    const s = (raw == null ? '' : String(raw)).trim();
    if (s === '') return undefined;
    const v = Number(s);
    if (!Number.isFinite(v)) {
      throw new Error(`Invalid numeric value for ${label}: '${s}'`);
    }
    return v;
  }

  function parseRequiredNumber(raw, label) {
    const v = parseOptionalNumber(raw, label);
    if (v === undefined) {
      throw new Error(`Missing required numeric value for ${label}`);
    }
    return v;
  }

  function bindCalAndFixtureEvents() {
    // Calibration & Fixtures
    document.querySelectorAll('.cal-tab').forEach((b) => b.addEventListener('click', () => {
      const prevTab = state.calTab;
      state.calTab = b.dataset.ctab;
      if (state.calTab === 'freq' && prevTab !== 'freq' && $('in-cal-v1').value === '-10.0') {
        $('in-cal-v1').value = '0.0';
      } else if (state.calTab !== 'freq' && prevTab === 'freq' && $('in-cal-v1').value === '0.0') {
        $('in-cal-v1').value = '-10.0';
      }
      A.renderCalPanel();
    }));

    $('btn-cal-cw').addEventListener('click', async () => {
      try {
        const next = !state.calCwOn;
        const gval = parseOptionalNumber($('in-cal-gain') ? $('in-cal-gain').value : '', 'TX Gain (dB)');
        const cwPayload = { enable: next, inst_id: state.ctx };
        if (next && gval !== undefined) cwPayload.gain_db = gval;
        await A.apiJson('POST', '/api/v1/cal/vsg/cw', cwPayload, true);
        state.calCwOn = next;
        A.renderCalPanel();
        await A.loadInstState();
      } catch (err) { toast(err.message, true); }
    });

    $('btn-cal-meas').addEventListener('click', async () => {
      try {
        const v1 = parseRequiredNumber($('in-cal-v1').value, 'Reference Value');
        const ext = parseOptionalNumber($('in-cal-loss').value, 'External Loss (dB)');
        const gval = parseOptionalNumber($('in-cal-gain') ? $('in-cal-gain').value : '', 'Gain Lock (dB)');
        const repBox = $('cal-rep');
        let rep;
        if (state.calTab === 'vsa') {
          const payload = { sg_power_dbm: v1, inst_id: state.ctx };
          if (ext !== undefined) payload.ext_loss_db = ext;
          if (gval !== undefined) payload.gain_db = gval;
          rep = await A.apiJson('POST', '/api/v1/cal/vsa/measure', payload, true);
          const vsaGainDb = Number(rep.gain_db ?? rep.hw_gain_db ?? 0);
          if (rep.gain_saturated) {
            const ceilStr = rep.max_linear_gain_db != null ? Number(rep.max_linear_gain_db).toFixed(2) : '--';
            repBox.style.borderColor = 'var(--warn)';
            repBox.style.color = 'var(--warn)';
            repBox.textContent = state.lang === 'zh'
              ? `SATURATED — 增益 ${vsaGainDb.toFixed(2)} dB 已进入压缩饱和区（未写入校准表），线性上限锁定为 ${ceilStr} dB；本频段有效增益已校完，请继续下一校准项。`
              : `SATURATED — Gain ${vsaGainDb.toFixed(2)} dB entered compression (skipped); max linear gain locked at ${ceilStr} dB. Band sweep complete — proceed to next item.`;
          } else {
            repBox.style.borderColor = 'var(--hairline)';
            repBox.style.color = 'var(--ink)';
            repBox.textContent = `LINEAR · VSA Gain ${vsaGainDb.toFixed(2)} dB → Offset ${rep.offset_db.toFixed(3)} dB (Raw ${rep.raw_measured_dbm.toFixed(2)} dBm, PortRef ${rep.port_ref_dbm.toFixed(2)} dBm)`;
          }
        } else if (state.calTab === 'vsg') {
          const payload = { sa_measured_dbm: v1, inst_id: state.ctx };
          if (ext !== undefined) payload.ext_loss_db = ext;
          if (gval !== undefined) payload.gain_db = gval;
          rep = await A.apiJson('POST', '/api/v1/cal/vsg/measure', payload, true);
          const vsgGainDb = Number(rep.gain_db ?? rep.hw_gain_db ?? 0);
          if (rep.gain_saturated) {
            const ceilStr = rep.max_linear_gain_db != null ? Number(rep.max_linear_gain_db).toFixed(2) : '--';
            repBox.style.borderColor = 'var(--warn)';
            repBox.style.color = 'var(--warn)';
            repBox.textContent = state.lang === 'zh'
              ? `SATURATED — 增益 ${vsgGainDb.toFixed(2)} dB 已进入 PA 压缩饱和区（未写入校准表），线性上限锁定为 ${ceilStr} dB；本频段有效增益已校完，请继续下一校准项。`
              : `SATURATED — Gain ${vsgGainDb.toFixed(2)} dB entered PA compression (skipped); max linear gain locked at ${ceilStr} dB. Band sweep complete — proceed to next item.`;
          } else {
            repBox.style.borderColor = 'var(--hairline)';
            repBox.style.color = 'var(--ink)';
            repBox.textContent = `LINEAR · VSG Gain ${vsgGainDb.toFixed(2)} dB → Offset ${rep.offset_db.toFixed(3)} dB (Actual ${rep.port_actual_dbm.toFixed(2)} dBm, Target ${rep.target_power_dbm.toFixed(2)} dBm)`;
          }
        } else {
          rep = await A.apiJson('POST', '/api/v1/cal/freq/measure', { expected_offset_hz: v1, inst_id: state.ctx }, true);
          repBox.style.borderColor = 'var(--hairline)';
          repBox.style.color = 'var(--ink)';
          repBox.textContent = `Freq PPM: ${rep.freq_ppm.toFixed(4)} ppm (Measured BB ${rep.measured_bb_hz.toFixed(2)} Hz)`;
        }
        A.clearDriveAlert();
        repBox.dataset.hasReport = '1';
        await A.loadCalibrationAndFixtures();
      } catch (err) { toast(err.message, true); }
    });

    $('btn-cal-clear').addEventListener('click', async () => {
      try {
        await A.apiJson('POST', '/api/v1/cal/clear', {}, true);
        delete $('cal-rep').dataset.hasReport;
        $('cal-rep').style.borderColor = 'var(--hairline)';
        $('cal-rep').style.color = '';
        await A.loadCalibrationAndFixtures();
        toast('Staged calibration cleared');
      } catch (err) { toast(err.message, true); }
    });

    $('btn-cal-commit').addEventListener('click', async () => {
      try {
        const res = await A.apiJson('POST', '/api/v1/cal/commit', {}, true);
        toast(`CAL:COMMIT -> v${res.version} active`);
        await Promise.all([A.loadCalibrationAndFixtures(), A.loadInfoAndStations()]);
      } catch (err) { toast(err.message, true); }
    });

    $('sel-fix').addEventListener('change', () => A.loadCalibrationAndFixtures());
    $('sel-port').addEventListener('change', () => A.loadCalibrationAndFixtures());
    $('btn-set-active-fix').addEventListener('click', async () => {
      try {
        const fid = $('sel-fix').value;
        if (state.ctx !== 'GLOBAL') {
          await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/fixture`, { fixture_id: fid }, true);
          toast(`${state.ctx} fixture -> ${fid}`);
        } else {
          await A.apiJson('POST', '/api/v1/fixtures/active', { fixture_id: fid }, true);
          toast(`Active fixture -> ${fid}`);
        }
        await Promise.all([A.loadCalibrationAndFixtures(), A.loadInfoAndStations(), A.loadInstState()]);
      } catch (err) { toast(err.message, true); }
    });
    $('btn-new-fix').addEventListener('click', async () => {
      const id = $('in-new-fix').value.trim().toUpperCase();
      if (!id) return;
      try {
        await A.apiJson('POST', '/api/v1/fixtures/active', { fixture_id: id }, true);
        $('in-new-fix').value = '';
        state.fixtureData.selected_fixture = id;
        await Promise.all([A.loadCalibrationAndFixtures(false, id), A.loadInfoAndStations()]);
        toast(`Fixture ${id} active`);
      } catch (err) { toast(err.message, true); }
    });
    $('btn-add-loss').addEventListener('click', () => {
      const f = parseFloat($('in-lf').value) * 1e6;
      const l = parseFloat($('in-ld').value);
      if (isNaN(f) || isNaN(l) || f < 0) return;
      state.lossDraft.push({ freq_hz: f, loss_db: l });
      state.lossDraftDirty = true;
      A.renderFixtureTable();
      A.drawLossCurve();
    });
    $('btn-save-loss').addEventListener('click', async () => {
      try {
        await A.apiJson('PUT', '/api/v1/fixtures/losses', {
          fixture_id: $('sel-fix').value,
          port_id: $('sel-port').value,
          points: state.lossDraft
        }, true);
        state.lossDraftDirty = false;
        toast('Fixture path loss saved & snapshot recompiled');
        await Promise.all([A.loadCalibrationAndFixtures(false), A.loadInstState()]);
      } catch (err) { toast(err.message, true); }
    });

  }

  function bindDiagnosticsAndScpiEvents() {
    // Diagnostics & SCPI
    $('btn-log-toggle').addEventListener('click', async () => {
      try {
        const cur = state.info && state.info.logger && state.info.logger.enabled;
        const st = await A.apiJson('PATCH', '/api/v1/diagnostics/logger', { enabled: !cur }, true);
        if (state.info) state.info.logger = st;
        A.renderOverview(); A.renderDiagnostics();
      } catch (err) { toast(err.message, true); }
    });
    $('btn-log-apply').addEventListener('click', async () => {
      try {
        const st = await A.apiJson('PATCH', '/api/v1/diagnostics/logger', {
          level: $('sel-log-lvl').value,
          directory: $('in-log-dir').value.trim()
        }, true);
        if (state.info) state.info.logger = st;
        A.renderDiagnostics();
        toast('Logger config updated');
      } catch (err) { toast(err.message, true); }
    });
    $('btn-log-rot').addEventListener('click', async () => {
      try {
        const st = await A.apiJson('POST', '/api/v1/diagnostics/logger/rotate', {}, true);
        if (state.info) state.info.logger = st;
        A.renderDiagnostics();
        toast('Log rotated');
      } catch (err) { toast(err.message, true); }
    });
    $('btn-cls').addEventListener('click', async () => {
      try {
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/errors/clear`, {}, true);
        await A.loadInstState();
      } catch (err) { toast(err.message, true); }
    });

    function pushScpiLog(entry) {
      state.scpiLog.push(entry);
      if (state.scpiLog.length > 500) {
        state.scpiLog.splice(0, state.scpiLog.length - 500);
      }
    }

    async function sendScpi(cmdText) {
      const cmd = cmdText.trim();
      if (!cmd) return;
      state.scpiHistory.unshift(cmd);
      if (state.scpiHistory.length > 500) state.scpiHistory.length = 500;
      state.scpiHistIdx = -1;
      pushScpiLog({ dir: 'tx', ctx: state.ctx, txt: cmd });
      A.renderScpiLog();
      try {
        const res = await A.apiJson('POST', '/api/v1/scpi', { inst_id: state.ctx, command: cmd }, true);
        pushScpiLog({ dir: 'rx', ctx: state.ctx, txt: res.response !== null ? res.response : '(ok)' });
      } catch (err) {
        pushScpiLog({ dir: 'rx', ctx: state.ctx, txt: `ERROR: ${err.message}` });
      }
      A.renderScpiLog();
    }

    $('scpi-form').addEventListener('submit', (e) => {
      e.preventDefault();
      const inp = $('scpi-in');
      const v = inp.value;
      inp.value = '';
      sendScpi(v);
    });
    $('scpi-in').addEventListener('keydown', (e) => {
      if (e.key === 'ArrowUp' && state.scpiHistory.length) {
        e.preventDefault();
        state.scpiHistIdx = Math.min(state.scpiHistory.length - 1, state.scpiHistIdx + 1);
        $('scpi-in').value = state.scpiHistory[state.scpiHistIdx];
      } else if (e.key === 'ArrowDown') {
        e.preventDefault();
        state.scpiHistIdx = Math.max(-1, state.scpiHistIdx - 1);
        $('scpi-in').value = state.scpiHistIdx >= 0 ? state.scpiHistory[state.scpiHistIdx] : '';
      }
    });
    document.querySelectorAll('.scpi-chip').forEach((b) => b.addEventListener('click', () => sendScpi(b.textContent)));

    window.addEventListener('resize', () => requestAnimationFrame(A.drawVisibleCanvases));
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) return;
      A.loadInfoAndStations();
      A.loadInstState();
      if (state.view === 'results') A.loadResultsAndTraces();
      else if (state.view === 'calibration') A.loadCalibrationAndFixtures(true);
    });
  }

  function bindEvents() {
    A.bindNavigationAndResultsEvents();
    A.bindControlPanelEvents();
    bindCalAndFixtureEvents();
    bindDiagnosticsAndScpiEvents();
  }

  // ==================== SSE LIVE PUSH (COALESCED, ZERO-SPAM) ====================
  function mergeRefreshEvent(prev, next) {
    if (next && next.kind === 'measurement' && next.standard) return next;
    if (prev && prev.kind === 'measurement' && prev.standard) return prev;
    return next || prev || {};
  }

  function scheduleRefresh(ev) {
    if (state.refreshInFlight) {
      state.queuedRefreshEv = mergeRefreshEvent(state.queuedRefreshEv, ev);
      return;
    }
    if (state.refreshPending) {
      state.queuedRefreshEv = mergeRefreshEvent(state.queuedRefreshEv, ev);
      return;
    }
    state.refreshPending = true;
    state.queuedRefreshEv = ev || null;
    requestAnimationFrame(async () => {
      state.refreshPending = false;
      if (document.hidden) return;
      state.refreshInFlight = true;
      const curEv = state.queuedRefreshEv;
      state.queuedRefreshEv = null;
      try {
        await A.loadInfoAndStations();
        await A.loadInstState();
        if (state.view === 'results' && !state.historyId) {
          if (curEv && curEv.standard && curEv.kind === 'measurement' && curEv.inst_id === state.ctx) {
            state.std = curEv.standard;
            A.syncStandardTabs();
          }
          await A.loadResultsAndTraces();
        } else if (state.view === 'calibration') {
          await A.loadCalibrationAndFixtures(true);
        }
      } finally {
        state.refreshInFlight = false;
        if (state.queuedRefreshEv) {
          const nextEv = state.queuedRefreshEv;
          state.queuedRefreshEv = null;
          scheduleRefresh(nextEv);
        }
      }
    });
  }

  function connectSse() {
    const es = new EventSource('/api/v1/events');
    es.addEventListener('update', (e) => {
      $('sse-dot').style.background = 'var(--ok)';
      try {
        const ev = JSON.parse(e.data);
        if (ev.kind !== 'connected') scheduleRefresh(ev);
      } catch (_) {}
    });
    es.onerror = () => {
      $('sse-dot').style.background = 'var(--warn)';
    };
  }

  // ==================== BOOT ====================
  bindEvents();
  A.applyTheme();
  A.applyLanguage();
  Promise.all([A.loadInfoAndStations(), A.loadInstState()]).then(() => connectSse());

  Object.assign(A, {
    parseOptionalNumber, parseRequiredNumber, bindCalAndFixtureEvents, bindDiagnosticsAndScpiEvents, bindEvents, scheduleRefresh, connectSse
  });
})();
