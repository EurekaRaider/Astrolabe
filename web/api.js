(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, escHtml, toast } = A;

  // ==================== HTTP CLIENT ====================
  function authHeaders(isWrite) {
    const h = { 'Accept': 'application/json' };
    if (isWrite) {
      h['Content-Type'] = 'application/json';
      if (state.unlocked) h['X-Astrolabe-Control'] = 'unlock';
      if (state.token) h['X-Astrolabe-Token'] = state.token;
    } else if (state.token) {
      h['X-Astrolabe-Token'] = state.token;
    }
    return h;
  }

  function showDriveAlert(code, message) {
    const banner = $('drive-alert-banner');
    if (!banner) return;
    state.lastDriveAlertCode = code;
    const isUnder = (code === 'SIGNAL_UNDERDRIVEN');
    banner.dataset.kind = isUnder ? 'under' : 'over';
    $('drive-alert-pill').textContent = code;
    $('drive-alert-pill').className = `pill mono ${isUnder ? 'pill-warn' : 'pill-danger'}`;
    $('drive-alert-title').textContent = isUnder
      ? (state.lang === 'zh' ? '信号欠激励诊断 (Signal Underdriven)' : 'Signal Underdriven — Below Usable Dynamic Floor')
      : (state.lang === 'zh' ? '信号过驱保护已触发 (Signal Overdriven)' : 'Signal Overdriven — Overload / Saturation Protection');
    $('drive-alert-msg').textContent = message;
    banner.classList.remove('hidden');
  }

  function clearDriveAlert() {
    state.lastDriveAlertCode = '';
    const banner = $('drive-alert-banner');
    if (banner) banner.classList.add('hidden');
  }

  async function apiJson(method, path, bodyObj = null, isWrite = false) {
    const opts = { method, headers: authHeaders(isWrite) };
    if (bodyObj !== null) opts.body = JSON.stringify(bodyObj);
    const resp = await fetch(path, opts);
    const data = await resp.json().catch(() => ({}));
    if (!resp.ok) {
      const err = new Error(data.error || `HTTP ${resp.status}`);
      err.code = data.code || '';
      err.status = resp.status;
      if (err.code === 'SIGNAL_OVERDRIVEN' || err.code === 'SIGNAL_UNDERDRIVEN') {
        showDriveAlert(err.code, err.message);
      }
      throw err;
    }
    return data;
  }

  async function apiBinary(path) {
    const resp = await fetch(path, { headers: { 'Accept': 'application/octet-stream' } });
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    return resp.arrayBuffer();
  }

  // ==================== BINARY TRACE DECODERS ====================
  function decodeSpectrumBin(buf) {
    if (buf.byteLength < 40) return null;
    const dv = new DataView(buf);
    const magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3));
    if (magic !== 'ASPC' || dv.getUint32(4, true) !== 1) return null;
    const bins = dv.getUint32(8, true);
    const segments = dv.getUint32(12, true);
    const startHz = dv.getFloat64(16, true);
    const spacingHz = dv.getFloat64(24, true);
    const rbwHz = dv.getFloat64(32, true);
    if (bins === 0 || buf.byteLength < 40 + bins * 8) {
      return { bins: 0, segments, startHz, spacingHz, rbwHz, min: new Float32Array(0), max: new Float32Array(0) };
    }
    const min = new Float32Array(buf, 40, bins);
    const max = new Float32Array(buf, 40 + bins * 4, bins);
    return { bins, segments, startHz, spacingHz, rbwHz, min, max };
  }

  function decodeTimeDomainBin(buf) {
    if (buf.byteLength < 48) return null;
    const dv = new DataView(buf);
    const magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3));
    if (magic !== 'ATDM' || dv.getUint32(4, true) !== 1) return null;
    const buckets = dv.getUint32(8, true);
    const flags = dv.getUint32(12, true);
    const sampleRateHz = dv.getFloat64(16, true);
    const durationS = dv.getFloat64(24, true);
    const triggerDbm = dv.getFloat64(32, true);
    const adcFsDbm = dv.getFloat64(40, true);
    if (buckets === 0 || buf.byteLength < 48 + buckets * 12) {
      return { buckets: 0, saturated: (flags & 1) !== 0, sampleRateHz, durationS, triggerDbm, adcFsDbm };
    }
    const min = new Float32Array(buf, 48, buckets);
    const avg = new Float32Array(buf, 48 + buckets * 4, buckets);
    const max = new Float32Array(buf, 48 + buckets * 8, buckets);
    return { buckets, saturated: (flags & 1) !== 0, sampleRateHz, durationS, triggerDbm, adcFsDbm, min, avg, max };
  }

  function decodeConstellationBin(buf) {
    if (buf.byteLength < 32) return null;
    const dv = new DataView(buf);
    const magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3));
    if (magic !== 'ACNS' || dv.getUint32(4, true) !== 1) return null;
    const mode = dv.getUint32(8, true);
    const count = dv.getUint32(12, true);
    const total = dv.getUint32(16, true);
    const gridSize = dv.getUint32(20, true);
    const scale = dv.getFloat32(24, true);
    const maxCell = dv.getUint32(28, true);
    if (buf.byteLength < 32 + count * 8) return null;
    if (mode === 0) {
      const iq = count > 0 ? new Float32Array(buf, 32, count * 2) : new Float32Array(0);
      return { mode: 0, count, total, scale, iq };
    }
    const cells = new Array(count);
    let off = 32;
    for (let i = 0; i < count; i++, off += 8) {
      cells[i] = [dv.getUint16(off, true), dv.getUint16(off + 2, true), dv.getUint32(off + 4, true)];
    }
    return { mode: 1, count, total, gridSize: gridSize || 256, scale, maxCell: Math.max(1, maxCell), cells };
  }

  // ==================== DATA FETCHERS ====================
  async function loadInfoAndStations() {
    try {
      const [info, stResp] = await Promise.all([
        apiJson('GET', '/api/v1/info'),
        apiJson('GET', '/api/v1/stations')
      ]);
      state.info = info;
      state.tokenRequired = Boolean(info.token_required);
      state.stations = stResp.stations || [];
      syncContextDropdown();
      syncStandardTabs();
      A.renderOverview();
      A.renderDiagnostics();
    } catch (err) {
      $('conn-dot').style.background = 'var(--danger)';
      toast(err.message, true);
    }
  }

  async function loadInstState() {
    const targetCtx = state.ctx;
    const reqId = ++state.instReqId;
    try {
      const snap = await apiJson('GET', `/api/v1/inst/${encodeURIComponent(targetCtx)}/state`);
      if (reqId !== state.instReqId || state.ctx !== targetCtx) return;
      state.instState = snap;
      state.calCwOn = Boolean(snap.cal_vsg_cw_active);
      A.renderControlPanel();
      A.renderCalPanel();
      A.renderDiagnostics();
      A.syncRfIndicator();
    } catch (err) {
      if (reqId === state.instReqId && state.ctx === targetCtx) toast(err.message, true);
    }
  }

  async function fetchActiveTraceBinaries(reqId, targetCtx, targetStd, targetHistoryId) {
    const isStale = () => reqId !== state.traceReqId || state.ctx !== targetCtx ||
      state.std !== targetStd || state.historyId !== targetHistoryId;
    const useStitchedSpec = Boolean(
      (!state.resultObj || state.showingStitchedSpec) &&
      !targetHistoryId &&
      state.instState &&
      state.instState.has_stitched_spectrum
    );
    if (!state.resultObj && !useStitchedSpec) {
      state.spec = null; state.timeData = null; state.constData = null;
      state.lastBytes = { spec: 0, td: 0, cons: 0 };
      A.updatePerfBadges(0);
      A.drawResultsCanvases();
      return;
    }

    const zoomQ = state.specZoom
      ? `&start_hz=${state.specZoom.startHz}&stop_hz=${state.specZoom.stopHz}`
      : '';
    const stUrl = `/api/v1/inst/${encodeURIComponent(targetCtx)}/trace/STITCHED/spectrum.bin?max_bins=2048${zoomQ}`;

    if (!state.resultObj) {
      const sb = await apiBinary(stUrl);
      if (isStale()) return;
      const t0 = performance.now();
      state.spec = decodeSpectrumBin(sb);
      state.timeData = null;
      state.constData = null;
      state.lastBytes = { spec: sb.byteLength, td: 0, cons: 0 };
      if (state.spec) $('spec-seg-pill').textContent = `${state.spec.segments} Segments (Stitched)`;
      A.drawResultsCanvases();
      A.updatePerfBadges(performance.now() - t0);
      return;
    }

    const base = `/api/v1/inst/${encodeURIComponent(targetCtx)}/trace/${encodeURIComponent(targetStd)}`;
    const hq = targetHistoryId ? `history_id=${targetHistoryId}&` : '';
    const specUrl = useStitchedSpec ? stUrl : `${base}/spectrum.bin?${hq}max_bins=2048${zoomQ}`;
    const tdUrl = `${base}/timedomain.bin?${hq}max_buckets=1024`;
    const consUrl = `${base}/constellation.bin?${hq}mode=${state.constMode}&grid=256&max_points=4096`;

    const [sb, tb, cb] = await Promise.all([apiBinary(specUrl), apiBinary(tdUrl), apiBinary(consUrl)]);
    if (isStale()) return;

    const t0 = performance.now();
    state.spec = decodeSpectrumBin(sb);
    state.timeData = decodeTimeDomainBin(tb);
    state.constData = decodeConstellationBin(cb);
    state.lastBytes = { spec: sb.byteLength, td: tb.byteLength, cons: cb.byteLength };
    if (useStitchedSpec && state.spec) {
      $('spec-seg-pill').textContent = `${state.spec.segments} Segments (Stitched)`;
    }
    A.drawResultsCanvases();
    A.updatePerfBadges(performance.now() - t0);
  }

  async function loadResultsAndTraces() {
    if (document.hidden && state.view === 'results') return;
    const reqId = ++state.traceReqId;
    const targetCtx = state.ctx;
    const targetStd = state.std;
    const targetHistoryId = state.historyId;
    const isStale = () => reqId !== state.traceReqId || state.ctx !== targetCtx ||
      state.std !== targetStd || state.historyId !== targetHistoryId;
    try {
      const q = targetHistoryId ? `?history_id=${targetHistoryId}` : '';
      const [resResp, histResp] = await Promise.all([
        apiJson('GET', `/api/v1/inst/${encodeURIComponent(targetCtx)}/results/${encodeURIComponent(targetStd)}${q}`),
        apiJson('GET', `/api/v1/inst/${encodeURIComponent(targetCtx)}/history?limit=24`)
      ]);
      if (isStale()) return;
      state.resultObj = resResp.has_result ? resResp.result : null;
      state.history = histResp.history || [];
      A.renderResultPanel();
      await fetchActiveTraceBinaries(reqId, targetCtx, targetStd, targetHistoryId);
    } catch (err) {
      if (!isStale()) {
        state.spec = null; state.timeData = null; state.constData = null;
        state.lastBytes = { spec: 0, td: 0, cons: 0 };
        A.drawResultsCanvases();
        toast(err.message, true);
      }
    }
  }

  async function loadCalibrationAndFixtures(preserveDraft = false, fixtureOverride = null) {
    const reqId = ++state.calReqId;
    try {
      const selFixEl = $('sel-fix');
      const targetFix = fixtureOverride || state.fixtureData.selected_fixture || (selFixEl && selFixEl.value) || 'DEFAULT';
      const fixParam = encodeURIComponent(targetFix);
      const portParam = encodeURIComponent($('sel-port').value || 'PORT1');
      const [cal, fix] = await Promise.all([
        apiJson('GET', '/api/v1/cal/status'),
        apiJson('GET', `/api/v1/fixtures?fixture=${fixParam}&port=${portParam}`)
      ]);
      if (reqId !== state.calReqId) return;
      state.calStatus = cal;
      state.fixtureData = fix;
      const selPort = fix.selected_port || ($('sel-port') && $('sel-port').value) || 'PORT1';
      const keepDraft = preserveDraft && state.lossDraftDirty &&
        state.lossDraftFixture === fix.selected_fixture &&
        state.lossDraftPort === selPort;
      if (!keepDraft) {
        state.lossDraft = (fix.points || []).map((p) => ({ freq_hz: p.freq_hz, loss_db: p.loss_db }));
        state.lossDraftDirty = false;
        state.lossDraftFixture = fix.selected_fixture || targetFix;
        state.lossDraftPort = selPort;
      }
      A.renderCalPanel();
      A.renderFixtureTable();
      if (state.view === 'calibration') A.drawLossCurve();
    } catch (err) {
      if (reqId === state.calReqId) toast(err.message, true);
    }
  }

  function updateSelectSafely(sel, newHtml, targetVal) {
    if (!sel) return;
    if (document.activeElement !== sel && sel.innerHTML !== newHtml) {
      sel.innerHTML = newHtml;
    }
    if (targetVal !== undefined && [...sel.options].some((o) => o.value === targetVal)) {
      sel.value = targetVal;
    }
  }

  async function selectContextAndStandard(nextCtx, nextStd, historyId = null) {
    const sw = ++state.ctxSwitchSeq;
    const ctxChanged = Boolean(nextCtx && nextCtx !== state.ctx);
    const stdChanged = Boolean(nextStd && nextStd !== state.std);
    const histChanged = historyId !== state.historyId;
    ++state.stitchReqId;
    if (ctxChanged || stdChanged || histChanged || state.showingStitchedSpec || Boolean(state.specZoom)) ++state.traceReqId;
    state.historyId = historyId;
    state.specZoom = null;
    state.showingStitchedSpec = false;
    if ($('btn-spec-zoom-reset')) $('btn-spec-zoom-reset').classList.add('hidden');
    if (ctxChanged) {
      state.ctx = nextCtx;
      state.vsaDirty = false;
      state.vsgDirty = false;
      state.rxParamsDirty = false;
      clearDriveAlert();
      if ($('ctx-select')) $('ctx-select').value = state.ctx;
      $('res-ctx').textContent = state.ctx;
      $('ctrl-ctx').textContent = state.ctx;
      $('scpi-ctx').textContent = `[${state.ctx}] >`;
    }
    if (stdChanged) {
      state.std = nextStd;
      state.rxParamsDirty = false;
    }
    if (ctxChanged) {
      await loadInstState();
      if (sw !== state.ctxSwitchSeq) return false;
      const effFix = state.instState && state.instState.effective_fixture;
      if (effFix && (!state.lossDraftDirty || state.lossDraftFixture === effFix)) {
        state.fixtureData.selected_fixture = effFix;
      }
    }
    syncStandardTabs();
    A.renderControlPanel();
    return true;
  }

  function syncContextDropdown() {
    if (!state.info) return;
    const sel = $('ctx-select');
    const prev = state.ctx;
    const eps = state.info.inst_contexts || state.info.instances || [{ inst_id: 'GLOBAL', physical_channels: [], bound_port: 0 }];
    const html = eps.map((ep) => {
      const chArr = ep.physical_channels || ep.channels || [];
      const chTxt = chArr.length ? ` · CH${chArr.map(Number).join('+')}` : '';
      return `<option value="${escHtml(ep.inst_id)}">${escHtml(ep.inst_id)}${escHtml(chTxt)}</option>`;
    }).join('');
    const validPrev = eps.some((ep) => ep.inst_id === prev);
    state.ctx = validPrev ? prev : 'GLOBAL';
    updateSelectSafely(sel, html, state.ctx);
    $('res-ctx').textContent = state.ctx;
    $('ctrl-ctx').textContent = state.ctx;
    $('scpi-ctx').textContent = `[${state.ctx}] >`;

    const caps = state.info.capabilities;
    if (caps && $('sel-port')) {
      const portSel = $('sel-port');
      const prevPort = portSel.value || 'PORT1';
      const maxPorts = Math.max(1, caps.num_rx_channels || 1, caps.num_tx_channels || 1);
      const portOpts = [];
      for (let i = 1; i <= maxPorts; i++) {
        portOpts.push(`PORT${i}`, `VSA${i}`, `VSG${i}`);
      }
      const pHtml = portOpts.map((p) => `<option value="${p}">${p}</option>`).join('');
      updateSelectSafely(portSel, pHtml, portOpts.includes(prevPort) ? prevPort : 'PORT1');
    }
  }

  function syncStandardTabs() {
    if (!state.info || !state.info.standards) return;
    const stds = state.info.standards;
    if (!stds.some((s) => s.prefix === state.std) && stds.length) {
      state.std = stds[0].prefix;
    }
    const grp = $('std-seg-group');
    grp.innerHTML = stds.map((s) => {
      const pfx = escHtml(s.prefix);
      return `<button type="button" class="std-btn seg-item" data-std="${pfx}" data-active="${s.prefix === state.std}">${pfx}</button>`;
    }).join('');
    grp.querySelectorAll('.std-btn').forEach((b) => {
      b.addEventListener('click', async () => {
        await selectContextAndStandard(state.ctx, b.dataset.std, null);
        loadResultsAndTraces();
      });
    });

    const rxHtml = stds.map((s) => `<option value="${escHtml(s.prefix)}">${escHtml(s.prefix)}</option>`).join('');
    updateSelectSafely($('in-rx-std'), rxHtml, state.std);

    const txStds = stds.filter((s) => s.has_waveform_gen !== false);
    const txHtml = txStds.map((s) => `<option value="${escHtml(s.prefix)}">${escHtml(s.prefix)}</option>`).join('');
    const wfSel = $('in-wf-std');
    const curWf = wfSel && txStds.some((s) => s.prefix === wfSel.value)
      ? wfSel.value
      : (txStds[0] ? txStds[0].prefix : 'GPRF');
    updateSelectSafely(wfSel, txHtml, curWf);

    if ($('btn-mask-stitch') && A.stdSupportsMaskStitch) {
      $('btn-mask-stitch').disabled = !state.unlocked || !A.stdSupportsMaskStitch(state.std);
    }
    if (A.renderAllStandardBuilders) A.renderAllStandardBuilders(false);
  }

  Object.assign(A, {
    authHeaders, showDriveAlert, clearDriveAlert, apiJson, apiBinary,
    decodeSpectrumBin, decodeTimeDomainBin, decodeConstellationBin,
    loadInfoAndStations, loadInstState, loadResultsAndTraces, loadCalibrationAndFixtures,
    updateSelectSafely, selectContextAndStandard, syncContextDropdown, syncStandardTabs
  });
})();
