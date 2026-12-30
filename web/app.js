(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, toast } = A;

  function parseOptionalNumber(raw, label) {
    const s = (raw == null ? '' : String(raw)).trim();
    if (s === '') return undefined;
    const v = Number(s);
    if (!Number.isFinite(v)) {
      throw new Error(`Invalid numeric value for ${label}: '${s}'`);
    }
    return v;
  }

  function parseOptionalAutoNumber(raw, label) {
    const s = (raw == null ? '' : String(raw)).trim();
    if (s === '' || /^(AUTO|OFF)$/i.test(s)) return undefined;
    return parseOptionalNumber(s, label);
  }

  function parseRequiredNumber(raw, label) {
    const v = parseOptionalNumber(raw, label);
    if (v === undefined) {
      throw new Error(`Missing required numeric value for ${label}`);
    }
    return v;
  }

  function formatCalSatMessage(info) {
    if (!info) return '';
    const ceilStr = info.maxLinearGainDb != null ? Number(info.maxLinearGainDb).toFixed(2) : '--';
    const gStr = Number(info.gainDb || 0).toFixed(2);
    if (info.kind === 'vsg') {
      return state.lang === 'zh'
        ? `SATURATED — 增益 ${gStr} dB 已进入 PA 压缩饱和区（未写入校准表），线性上限锁定为 ${ceilStr} dB；本频段有效增益已校完，请继续下一校准项。`
        : `SATURATED — Gain ${gStr} dB entered PA compression (skipped); max linear gain locked at ${ceilStr} dB. Band sweep complete — proceed to next item.`;
    }
    return state.lang === 'zh'
      ? `SATURATED — 增益 ${gStr} dB 已进入压缩饱和区（未写入校准表），线性上限锁定为 ${ceilStr} dB；本频段有效增益已校完，请继续下一校准项。`
      : `SATURATED — Gain ${gStr} dB entered compression (skipped); max linear gain locked at ${ceilStr} dB. Band sweep complete — proceed to next item.`;
  }

  function renderCalGainReport(repBox, kind, rep, linearText) {
    const gainDb = Number(rep.gain_db ?? 0);
    if (rep.gain_saturated) {
      state.lastCalSatReport = { kind, gainDb, maxLinearGainDb: rep.max_linear_gain_db };
      repBox.style.borderColor = 'var(--warn)';
      repBox.style.color = 'var(--warn)';
      repBox.textContent = formatCalSatMessage(state.lastCalSatReport);
    } else {
      state.lastCalSatReport = null;
      repBox.style.borderColor = 'var(--hairline)';
      repBox.style.color = 'var(--ink)';
      repBox.textContent = linearText(gainDb);
    }
  }

  async function runCalibrationMeasureStep() {
    const v1 = parseRequiredNumber($('in-cal-v1').value, 'Reference Value');
    const ext = parseOptionalAutoNumber($('in-cal-loss').value, 'External Loss (dB)');
    const gval = parseOptionalAutoNumber($('in-cal-gain') ? $('in-cal-gain').value : '', 'Gain Lock (dB)');
    const repBox = $('cal-rep');
    if (state.calTab === 'vsa') {
      const payload = { sg_power_dbm: v1, inst_id: state.ctx };
      if (ext !== undefined) payload.ext_loss_db = ext;
      if (gval !== undefined) payload.gain_db = gval;
      const rep = await A.apiJson('POST', '/api/v1/cal/vsa/measure', payload, true);
      renderCalGainReport(repBox, 'vsa', rep, (g) =>
        `LINEAR · VSA Gain ${g.toFixed(2)} dB → Offset ${rep.offset_db.toFixed(3)} dB (Raw ${rep.raw_measured_dbm.toFixed(2)} dBm, PortRef ${rep.port_ref_dbm.toFixed(2)} dBm)`);
    } else if (state.calTab === 'vsg') {
      const payload = { sa_measured_dbm: v1, inst_id: state.ctx };
      if (ext !== undefined) payload.ext_loss_db = ext;
      if (gval !== undefined) payload.gain_db = gval;
      const rep = await A.apiJson('POST', '/api/v1/cal/vsg/measure', payload, true);
      renderCalGainReport(repBox, 'vsg', rep, (g) =>
        `LINEAR · VSG Gain ${g.toFixed(2)} dB → Offset ${rep.offset_db.toFixed(3)} dB (Actual ${rep.port_actual_dbm.toFixed(2)} dBm, Target ${rep.target_power_dbm.toFixed(2)} dBm)`);
    } else {
      const rep = await A.apiJson('POST', '/api/v1/cal/freq/measure', { expected_offset_hz: v1, inst_id: state.ctx }, true);
      state.lastCalSatReport = null;
      repBox.style.borderColor = 'var(--hairline)';
      repBox.style.color = 'var(--ink)';
      repBox.textContent = `Freq PPM: ${rep.freq_ppm.toFixed(4)} ppm (Measured BB ${rep.measured_bb_hz.toFixed(2)} Hz)`;
    }
    A.clearDriveAlert();
    repBox.dataset.hasReport = '1';
    await A.loadCalibrationAndFixtures();
  }

  function bindCalibrationWizardEvents() {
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
        const gval = parseOptionalAutoNumber($('in-cal-gain') ? $('in-cal-gain').value : '', 'TX Gain (dB)');
        const cwPayload = { enable: next, inst_id: state.ctx };
        if (next && gval !== undefined) cwPayload.gain_db = gval;
        await A.apiJson('POST', '/api/v1/cal/vsg/cw', cwPayload, true);
        state.calCwOn = next;
        A.renderCalPanel();
        await A.loadInstState();
      } catch (err) { toast(err.message, true); }
    });
    $('btn-cal-meas').addEventListener('click', async () => {
      try { await runCalibrationMeasureStep(); } catch (err) { toast(err.message, true); }
    });
    $('btn-cal-clear').addEventListener('click', async () => {
      try {
        await A.apiJson('POST', '/api/v1/cal/clear', {}, true);
        state.lastCalSatReport = null;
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
  }

  async function handleCreateFixture() {
    const id = $('in-new-fix').value.trim().toUpperCase();
    if (!id) return;
    if (!/^[A-Za-z0-9_.-]{1,64}$/.test(id)) {
      toast('Invalid fixture ID: use 1..64 of A-Z, 0-9, _, -, .', true);
      return;
    }
    const prevSelected = state.fixtureData.selected_fixture || 'DEFAULT';
    const selFix = $('sel-fix');
    let addedOpt = null;
    // Update selected fixture & dropdown BEFORE awaiting POST so early SSE refreshes stay on id.
    state.fixtureData.selected_fixture = id;
    if (selFix) {
      if (![...selFix.options].some((o) => o.value === id)) {
        addedOpt = document.createElement('option');
        addedOpt.value = id;
        addedOpt.textContent = id;
        selFix.appendChild(addedOpt);
      }
      selFix.value = id;
    }
    try {
      if (state.ctx !== 'GLOBAL') {
        await A.apiJson('POST', `/api/v1/inst/${encodeURIComponent(state.ctx)}/fixture`, { fixture_id: id }, true);
        toast(`${state.ctx} fixture -> ${id}`);
      } else {
        await A.apiJson('POST', '/api/v1/fixtures/active', { fixture_id: id }, true);
        toast(`Fixture ${id} active`);
      }
      $('in-new-fix').value = '';
      await Promise.all([A.loadCalibrationAndFixtures(false, id), A.loadInfoAndStations(), A.loadInstState()]);
    } catch (err) {
      if (addedOpt && addedOpt.parentNode) addedOpt.parentNode.removeChild(addedOpt);
      state.fixtureData.selected_fixture = prevSelected;
      if (selFix && [...selFix.options].some((o) => o.value === prevSelected)) selFix.value = prevSelected;
      // Reload authoritative server state in case fixture switch persisted before retune failed.
      await Promise.all([A.loadCalibrationAndFixtures(false), A.loadInfoAndStations(), A.loadInstState()]).catch(() => {});
      toast(err.message, true);
    }
  }

  function handleAddLossPoint() {
    try {
      const fMhz = parseRequiredNumber($('in-lf').value, 'Frequency (MHz)');
      const l = parseRequiredNumber($('in-ld').value, 'Path Loss (dB)');
      if (fMhz <= 0) throw new Error('Frequency (MHz) must be > 0');
      const fHz = fMhz * 1e6;
      const idx = state.lossDraft.findIndex((p) => Math.round(p.freq_hz) === Math.round(fHz));
      if (idx >= 0) state.lossDraft[idx] = { freq_hz: fHz, loss_db: l };
      else state.lossDraft.push({ freq_hz: fHz, loss_db: l });
      state.lossDraftDirty = true;
      state.lossDraftFixture = state.fixtureData.selected_fixture || ($('sel-fix') && $('sel-fix').value) || 'DEFAULT';
      state.lossDraftPort = ($('sel-port') && $('sel-port').value) || 'PORT1';
      A.renderFixtureTable();
      A.drawLossCurve();
    } catch (err) { toast(err.message, true); }
  }

  function bindFixtureEvents() {
    $('sel-fix').addEventListener('change', () => {
      const nextFix = $('sel-fix').value || 'DEFAULT';
      state.fixtureData.selected_fixture = nextFix;
      state.lossDraftDirty = false;
      A.loadCalibrationAndFixtures(false, nextFix);
    });
    $('sel-port').addEventListener('change', () => {
      state.lossDraftDirty = false;
      A.loadCalibrationAndFixtures();
    });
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
        await Promise.all([A.loadCalibrationAndFixtures(false, fid), A.loadInfoAndStations(), A.loadInstState()]);
      } catch (err) {
        await Promise.all([A.loadCalibrationAndFixtures(false), A.loadInfoAndStations(), A.loadInstState()]).catch(() => {});
        toast(err.message, true);
      }
    });
    $('btn-new-fix').addEventListener('click', handleCreateFixture);
    $('btn-add-loss').addEventListener('click', handleAddLossPoint);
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
      } catch (err) {
        await Promise.all([A.loadCalibrationAndFixtures(false), A.loadInfoAndStations(), A.loadInstState()]).catch(() => {});
        toast(err.message, true);
      }
    });
  }

  function bindCalAndFixtureEvents() {
    bindCalibrationWizardEvents();
    bindFixtureEvents();
  }

  function bindLoggerEvents() {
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
  }

  function pushScpiLog(entry) {
    state.scpiLog.push(entry);
    if (state.scpiLog.length > 500) state.scpiLog.splice(0, state.scpiLog.length - 500);
  }

  async function sendScpiCommand(cmdText) {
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

  function bindScpiTerminalEvents() {
    $('scpi-form').addEventListener('submit', (e) => {
      e.preventDefault();
      const inp = $('scpi-in');
      const v = inp.value;
      inp.value = '';
      sendScpiCommand(v);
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
    document.querySelectorAll('.scpi-chip').forEach((b) => b.addEventListener('click', () => sendScpiCommand(b.textContent)));
  }

  function closeSseStream() {
    if (state.sseRetryTimer) {
      clearTimeout(state.sseRetryTimer);
      state.sseRetryTimer = null;
    }
    if (state.es) {
      state.es.close();
      state.es = null;
    }
  }

  function bindDiagnosticsAndScpiEvents() {
    bindLoggerEvents();
    bindScpiTerminalEvents();
    window.addEventListener('resize', () => requestAnimationFrame(A.drawVisibleCanvases));
    window.addEventListener('pagehide', closeSseStream);
    document.addEventListener('visibilitychange', () => {
      if (!document.hidden) {
        if (!state.es || state.es.readyState === EventSource.CLOSED) connectSse();
        scheduleRefresh(state.queuedRefreshEv || { kind: 'visible' });
      }
    });
  }

  function bindEvents() {
    A.bindNavigationAndResultsEvents();
    if (A.bindCellularPlotEvents) A.bindCellularPlotEvents();
    A.bindControlPanelEvents();
    bindCalAndFixtureEvents();
    bindDiagnosticsAndScpiEvents();
  }

  function mergeRefreshEvent(prev, next) {
    const exactCtx = (e) => Boolean(e && e.inst_id === state.ctx);
    const forCtx = (e) => Boolean(e && (!e.inst_id || e.inst_id === 'GLOBAL' || e.inst_id === state.ctx));
    const isMeas = (e) => Boolean(e && (e.kind === 'measurement' || e.kind === 'spectrum') && e.standard);
    if (exactCtx(next) && isMeas(next)) return next;
    if (exactCtx(prev) && isMeas(prev)) return prev;
    if (forCtx(next) && isMeas(next)) return next;
    if (forCtx(prev) && isMeas(prev)) return prev;
    if (forCtx(next) && !forCtx(prev)) return next;
    if (forCtx(prev) && !forCtx(next)) return prev;
    if (isMeas(next)) return next;
    if (isMeas(prev)) return prev;
    return next || prev || {};
  }

  async function executeScheduledRefresh() {
    state.refreshPending = false;
    if (document.hidden) return;
    state.refreshInFlight = true;
    const curEv = state.queuedRefreshEv || {};
    state.queuedRefreshEv = null;
    const matchesCtx = !curEv.inst_id || curEv.inst_id === 'GLOBAL' || curEv.inst_id === state.ctx;
    try {
      await A.loadInfoAndStations();
      if (matchesCtx) await A.loadInstState();
      if (state.view === 'results' && !state.historyId && matchesCtx) {
        if (curEv.standard && curEv.kind === 'measurement' && curEv.inst_id === state.ctx) {
          await A.selectContextAndStandard(state.ctx, curEv.standard, null);
        } else if (curEv.kind === 'spectrum' && curEv.standard === 'STITCHED' && curEv.inst_id === state.ctx) {
          state.showingStitchedSpec = true;
          state.specZoom = null;
        }
        await A.loadResultsAndTraces();
      } else if (state.view === 'calibration') {
        await A.loadCalibrationAndFixtures(true);
      }
    } finally {
      state.refreshInFlight = false;
      if (state.queuedRefreshEv && !document.hidden) {
        const nextEv = state.queuedRefreshEv;
        state.queuedRefreshEv = null;
        scheduleRefresh(nextEv);
      }
    }
  }

  function scheduleRefresh(ev) {
    state.queuedRefreshEv = mergeRefreshEvent(state.queuedRefreshEv, ev);
    if (document.hidden || state.refreshInFlight || state.refreshPending) {
      return;
    }
    state.refreshPending = true;
    setTimeout(executeScheduledRefresh, 16);
  }

  function connectSse() {
    closeSseStream();
    let hasConnectedOnce = Boolean(state._sseConnectedOnce);
    const es = new EventSource('/api/v1/events');
    state.es = es;
    es.addEventListener('update', (e) => {
      state.sseBackoffMs = 500;
      $('sse-dot').style.background = 'var(--ok)';
      try {
        const ev = JSON.parse(e.data);
        if (ev.kind === 'connected') {
          if (hasConnectedOnce) scheduleRefresh(ev);
          hasConnectedOnce = true;
          state._sseConnectedOnce = true;
        } else {
          scheduleRefresh(ev);
        }
      } catch (_) {}
    });
    es.onerror = () => {
      $('sse-dot').style.background = 'var(--warn)';
      if (es.readyState === EventSource.CLOSED && state.es === es) {
        state.es = null;
        const delayMs = state.sseBackoffMs || 500;
        state.sseBackoffMs = Math.min(8000, delayMs * 2);
        state.sseRetryTimer = setTimeout(() => {
          state.sseRetryTimer = null;
          if (!document.hidden) connectSse();
        }, delayMs);
      }
    };
  }

  Object.assign(A, {
    parseOptionalNumber, parseOptionalAutoNumber, parseRequiredNumber, formatCalSatMessage,
    bindCalAndFixtureEvents, bindDiagnosticsAndScpiEvents, bindEvents, scheduleRefresh, connectSse
  });

  bindEvents();
  A.applyTheme();
  A.applyLanguage();
  Promise.all([A.loadInfoAndStations(), A.loadInstState()]).then(() => connectSse());
})();
