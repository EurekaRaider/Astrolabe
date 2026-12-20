(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, t, fmtFreq } = A;
  let cachedPaletteTheme = null;
  let cachedPalette = Object.create(null);
  function css(name) {
    if (cachedPaletteTheme !== state.theme) {
      cachedPaletteTheme = state.theme;
      cachedPalette = Object.create(null);
    }
    if (!cachedPalette[name]) cachedPalette[name] = A.css(name);
    return cachedPalette[name];
  }

  // ==================== HIGH-PERFORMANCE CANVAS RENDERERS ====================
  function prepCanvas(canvas) {
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    if (rect.width < 80 || rect.height < 50) return null;
    const targetW = Math.round(rect.width * dpr);
    const targetH = Math.round(rect.height * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w: rect.width, h: rect.height };
  }

  function drawEmptyPlot(canvas, message) {
    const c = prepCanvas(canvas);
    if (!c) return;
    const { ctx, w, h } = c;
    ctx.fillStyle = css('--plot-bg');
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = css('--ink-3');
    ctx.font = '12px -apple-system, BlinkMacSystemFont, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(message, w / 2, h / 2);
  }

  function computeSpectrumDbBounds(sp, spanHz) {
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < sp.bins; i++) {
      if (Number.isFinite(sp.min[i]) && sp.min[i] < lo) lo = sp.min[i];
      if (Number.isFinite(sp.max[i]) && sp.max[i] > hi) hi = sp.max[i];
    }
    if (state.showMaskOverlay && !state.showingStitchedSpec && state.resultObj &&
        state.resultObj.traces && Array.isArray(state.resultObj.traces.mask_segments)) {
      const fEnd = sp.startHz + spanHz;
      state.resultObj.traces.mask_segments.forEach((s) => {
        if (s.f1 >= sp.startHz && s.f0 <= fEnd) {
          if (Number.isFinite(s.l0) && s.l0 > hi) hi = s.l0;
          if (Number.isFinite(s.l1) && s.l1 > hi) hi = s.l1;
        }
      });
    }
    if (!Number.isFinite(lo) || !Number.isFinite(hi)) { lo = -120; hi = 0; }
    const maxDb = Math.ceil((hi + 8) / 10) * 10;
    const minDb = Math.max(maxDb - 115, Math.min(maxDb - 60, Math.floor((lo - 6) / 10) * 10));
    return { minDb, maxDb };
  }

  function drawSpectrumGridAndSegments(ctx, sp, spanHz, pad, w, h, minDb, maxDb, yDb) {
    const pw = w - pad.l - pad.r;
    ctx.fillStyle = css('--plot-bg');
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = css('--plot-grid');
    ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3');
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    for (let k = 0; k <= 5; k++) {
      const db = maxDb - (k / 5) * (maxDb - minDb);
      const y = yDb(db);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
      ctx.textAlign = 'right'; ctx.fillText(db.toFixed(0), pad.l - 7, y + 3.5);
    }
    for (let i = 0; i <= 4; i++) {
      const x = pad.l + (i / 4) * pw;
      ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(fmtFreq(sp.startHz + (i / 4) * spanHz), x, h - 7);
    }
    if (sp.segments > 1 && !state.specZoom) {
      ctx.save(); ctx.setLineDash([4, 4]); ctx.strokeStyle = css('--plot-seg');
      for (let s = 1; s < sp.segments; s++) {
        const sx = pad.l + (s / sp.segments) * pw;
        ctx.beginPath(); ctx.moveTo(sx, pad.t); ctx.lineTo(sx, h - pad.b); ctx.stroke();
      }
      ctx.restore();
    }
  }

  function drawSpectrumTraceAndCursor(ctx, sp, pad, w, h, yDb) {
    const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;
    const denom = Math.max(1, sp.bins - 1);
    ctx.beginPath();
    for (let i = 0; i < sp.bins; i++) {
      const x = pad.l + (i / denom) * pw;
      const y = yDb(sp.max[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    for (let i = sp.bins - 1; i >= 0; i--) {
      ctx.lineTo(pad.l + (i / denom) * pw, yDb(sp.min[i]));
    }
    ctx.closePath();
    ctx.fillStyle = css('--plot-trace-fill');
    ctx.fill();

    ctx.beginPath();
    for (let i = 0; i < sp.bins; i++) {
      const x = pad.l + (i / denom) * pw;
      const y = yDb(sp.max[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    ctx.strokeStyle = css('--plot-trace');
    ctx.lineWidth = 1.5;
    ctx.stroke();

    if (A.drawSpectrumMaskOverlay) A.drawSpectrumMaskOverlay(ctx, sp, pad.l, pw, pad.t, ph, yDb);
    if (Number.isFinite(sp.rbwHz) && sp.rbwHz > 0) {
      ctx.fillStyle = css('--ink-3');
      ctx.textAlign = 'right';
      ctx.fillText(`RBW ${fmtFreq(sp.rbwHz)}`, w - pad.r - 4, pad.t + 11);
    }
    if (state.specDrag) {
      const x1 = Math.min(state.specDrag.x0, state.specDrag.x1);
      const x2 = Math.max(state.specDrag.x0, state.specDrag.x1);
      ctx.fillStyle = css('--brand-soft');
      ctx.fillRect(x1, pad.t, x2 - x1, ph);
    }
    if (state.specHover >= 0 && state.specHover < sp.bins) {
      const hx = pad.l + (state.specHover / denom) * pw;
      ctx.strokeStyle = css('--ink-3'); ctx.setLineDash([2, 2]);
      ctx.beginPath(); ctx.moveTo(hx, pad.t); ctx.lineTo(hx, h - pad.b); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = css('--plot-trace');
      ctx.beginPath(); ctx.arc(hx, yDb(sp.max[state.specHover]), 3.5, 0, Math.PI * 2); ctx.fill();
    } else {
      const rbwTxt = Number.isFinite(sp.rbwHz) && sp.rbwHz > 0 ? `RBW ${fmtFreq(sp.rbwHz)} · ` : '';
      $('spec-readout').textContent = `${rbwTxt}${t('drag_zoom')} · ${(state.lastBytes.spec / 1024).toFixed(1)} KB`;
    }
  }

  function drawSpectrum() {
    const cv = $('cv-spectrum');
    const sp = state.spec;
    if (!sp || !sp.bins) {
      $('spec-readout').textContent = '--';
      return drawEmptyPlot(cv, t('empty_result'));
    }
    const c = prepCanvas(cv);
    if (!c) return;
    const { ctx, w, h } = c;
    const pad = { l: 48, r: 14, t: 14, b: 26 };
    const ph = h - pad.t - pad.b;
    const spanHz = sp.spacingHz * Math.max(1, sp.bins - 1);
    const { minDb, maxDb } = computeSpectrumDbBounds(sp, spanHz);
    const yDb = (v) => {
      const sv = Number.isFinite(v) ? v : minDb;
      return pad.t + ((maxDb - Math.max(minDb, Math.min(maxDb, sv))) / Math.max(1, maxDb - minDb)) * ph;
    };
    drawSpectrumGridAndSegments(ctx, sp, spanHz, pad, w, h, minDb, maxDb, yDb);
    drawSpectrumTraceAndCursor(ctx, sp, pad, w, h, yDb);
  }

  const offConst = document.createElement('canvas');
  let cachedConstImg = null;
  let cachedConstGrid = 0;
  function drawConstellationDensity(ctx, cd, ox, oy, size, pass) {
    const g = cd.gridSize;
    if (offConst.width !== g || offConst.height !== g) { offConst.width = g; offConst.height = g; }
    const octx = offConst.getContext('2d');
    if (!cachedConstImg || cachedConstGrid !== g) {
      cachedConstImg = octx.createImageData(g, g);
      cachedConstGrid = g;
    } else {
      cachedConstImg.data.fill(0);
    }
    const img = cachedConstImg;
    const data = img.data;
    const logMax = Math.log1p(cd.maxCell);
    const isDark = state.theme === 'dark';
    const cLow = isDark ? [125, 68, 50] : [225, 168, 144];
    const cMid = pass ? (isDark ? [218, 119, 86] : [201, 100, 66]) : [210, 72, 66];
    const cHigh = isDark ? [252, 232, 210] : [118, 40, 24];

    for (let i = 0; i < cd.cells.length; i++) {
      const [gx, gy, cnt] = cd.cells[i];
      const n = Math.log1p(cnt) / Math.max(0.001, logMax);
      const from = n < 0.55 ? cLow : cMid;
      const to = n < 0.55 ? cMid : cHigh;
      const k = n < 0.55 ? (n / 0.55) : ((n - 0.55) / 0.45);
      const r = from[0] + (to[0] - from[0]) * k;
      const gr = from[1] + (to[1] - from[1]) * k;
      const b = from[2] + (to[2] - from[2]) * k;
      const alpha = Math.min(255, Math.round(135 + n * 120));
      // Paint a crisp 2x2 pixel splat so sparse symbols remain legible on HiDPI screens
      for (let dy = 0; dy <= 1; dy++) {
        const yy = Math.min(g - 1, gy + dy);
        for (let dx = 0; dx <= 1; dx++) {
          const xx = Math.min(g - 1, gx + dx);
          const idx = (yy * g + xx) * 4;
          data[idx] = r; data[idx + 1] = gr; data[idx + 2] = b;
          data[idx + 3] = Math.max(data[idx + 3], alpha);
        }
      }
    }
    octx.putImageData(img, 0, 0);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(offConst, ox, oy, size, size);
  }

  function drawConstellationScatter(ctx, cd, ox, oy, size, pass) {
    ctx.fillStyle = pass ? css('--plot-trace') : css('--danger');
    const safeScale = (Number.isFinite(cd.scale) && cd.scale > 0) ? cd.scale : 1.0;
    const inv = 0.5 / Math.max(0.01, safeScale);
    for (let i = 0; i < cd.count; i++) {
      const re = cd.iq[i * 2], im = cd.iq[i * 2 + 1];
      if (!Number.isFinite(re) || !Number.isFinite(im)) continue;
      ctx.fillRect(ox + (re * inv + 0.5) * size - 1, oy + (-im * inv + 0.5) * size - 1, 2.2, 2.2);
    }
  }

  function drawConstellation() {
    const cv = $('cv-const');
    const cd = state.constData;
    if (!cd || cd.total === 0) return drawEmptyPlot(cv, t('no_const'));
    const c = prepCanvas(cv);
    if (!c) return;
    const { ctx, w, h } = c;
    ctx.fillStyle = css('--plot-bg');
    ctx.fillRect(0, 0, w, h);

    const size = Math.min(w, h) * 0.84;
    const ox = (w - size) / 2, oy = (h - size) / 2, cx = w / 2, cy = h / 2;
    ctx.strokeStyle = css('--plot-grid');
    ctx.lineWidth = 1;
    ctx.strokeRect(ox, oy, size, size);
    ctx.beginPath();
    ctx.moveTo(ox, cy); ctx.lineTo(ox + size, cy);
    ctx.moveTo(cx, oy); ctx.lineTo(cx, oy + size);
    ctx.stroke();

    const pass = !state.resultObj || state.resultObj.pass;
    if (cd.mode === 1) drawConstellationDensity(ctx, cd, ox, oy, size, pass);
    else drawConstellationScatter(ctx, cd, ox, oy, size, pass);

    ctx.fillStyle = css('--ink-3');
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillText('I', ox + size - 10, cy - 5);
    ctx.fillText('Q', cx + 5, oy + 12);
  }

  function computeTimeDomainDbBounds(td) {
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < td.buckets; i++) {
      if (Number.isFinite(td.min[i]) && td.min[i] < lo) lo = td.min[i];
      if (Number.isFinite(td.max[i]) && td.max[i] > hi) hi = td.max[i];
    }
    if (!Number.isFinite(lo) || !Number.isFinite(hi)) { lo = -120; hi = 0; }
    const trigRef = Number.isFinite(td.triggerDbm) ? td.triggerDbm : hi;
    const hasAdcFs = Number.isFinite(td.adcFsDbm) && td.adcFsDbm > -150 && td.adcFsDbm < 100;
    const adcRef = (hasAdcFs && Math.abs(td.adcFsDbm - hi) <= 80) ? td.adcFsDbm : hi;
    const maxDb = Math.ceil((Math.max(hi, trigRef, adcRef) + 10) / 10) * 10;
    const minDb = Math.min(maxDb - 40, Math.floor((lo - 8) / 10) * 10);
    return { minDb, maxDb, hasAdcFs };
  }

  function drawTimeDomainGrid(ctx, td, pad, w, h, minDb, maxDb, yDb) {
    const pw = w - pad.l - pad.r;
    ctx.fillStyle = css('--plot-bg');
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = css('--plot-grid');
    ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3');
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    for (let k = 0; k <= 4; k++) {
      const db = maxDb - (k / 4) * (maxDb - minDb);
      const y = yDb(db);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
      ctx.textAlign = 'right'; ctx.fillText(db.toFixed(0), pad.l - 7, y + 3.5);
    }
    const durUs = (Number.isFinite(td.durationS) && td.durationS > 0 ? td.durationS : 0) * 1e6;
    for (let i = 0; i <= 4; i++) {
      const x = pad.l + (i / 4) * pw;
      ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${((i / 4) * durUs).toFixed(0)} µs`, x, h - 6);
    }
  }

  function drawTimeDomainThresholds(ctx, td, pad, w, minDb, maxDb, hasAdcFs, yDb) {
    if (Number.isFinite(td.triggerDbm) && td.triggerDbm >= minDb && td.triggerDbm <= maxDb) {
      const yt = yDb(td.triggerDbm);
      ctx.save(); ctx.setLineDash([4, 4]); ctx.strokeStyle = css('--plot-seg');
      ctx.beginPath(); ctx.moveTo(pad.l, yt); ctx.lineTo(w - pad.r, yt); ctx.stroke();
      ctx.restore();
      ctx.fillStyle = css('--plot-seg');
      ctx.textAlign = 'left';
      ctx.fillText(`Trig ${td.triggerDbm.toFixed(0)} dBm`, pad.l + 6, Math.max(pad.t + 11, yt - 4));
    }
    if (!hasAdcFs) return;
    const adcLbl = `0 dBFS ${td.adcFsDbm.toFixed(1)} dBm`;
    ctx.fillStyle = css('--danger');
    ctx.textAlign = 'right';
    if (td.adcFsDbm >= minDb && td.adcFsDbm <= maxDb) {
      const yAdc = yDb(td.adcFsDbm);
      ctx.save(); ctx.setLineDash([5, 3]); ctx.strokeStyle = css('--danger');
      ctx.beginPath(); ctx.moveTo(pad.l, yAdc); ctx.lineTo(w - pad.r, yAdc); ctx.stroke();
      ctx.restore();
      ctx.fillText(adcLbl, w - pad.r - 4, Math.max(pad.t + 11, yAdc - 4));
    } else {
      ctx.fillText(adcLbl, w - pad.r - 4, pad.t + 11);
    }
  }

  function drawTimeDomainEnvelopeAndCursor(ctx, td, pad, w, h, yDb) {
    const pw = w - pad.l - pad.r;
    const denom = Math.max(1, td.buckets - 1);
    ctx.beginPath();
    for (let i = 0; i < td.buckets; i++) {
      const x = pad.l + (i / denom) * pw;
      const y = yDb(td.max[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    for (let i = td.buckets - 1; i >= 0; i--) {
      ctx.lineTo(pad.l + (i / denom) * pw, yDb(td.min[i]));
    }
    ctx.closePath();
    ctx.fillStyle = css('--plot-env-band');
    ctx.fill();

    ctx.beginPath();
    for (let i = 0; i < td.buckets; i++) {
      const x = pad.l + (i / denom) * pw;
      const y = yDb(td.avg[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    ctx.strokeStyle = css('--plot-env');
    ctx.lineWidth = 1.5;
    ctx.stroke();

    if (state.timeHover >= 0 && state.timeHover < td.buckets) {
      const hx = pad.l + (state.timeHover / denom) * pw;
      ctx.strokeStyle = css('--ink-3'); ctx.setLineDash([2, 2]);
      ctx.beginPath(); ctx.moveTo(hx, pad.t); ctx.lineTo(hx, h - pad.b); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = css('--plot-env');
      ctx.beginPath(); ctx.arc(hx, yDb(td.avg[state.timeHover]), 3.5, 0, Math.PI * 2); ctx.fill();
    } else {
      $('time-readout').textContent = `${t('hover_time')} · ${(state.lastBytes.td / 1024).toFixed(1)} KB`;
    }
  }

  function drawTimeDomain() {
    const cv = $('cv-time');
    const td = state.timeData;
    if (!td || !td.buckets) {
      $('time-readout').textContent = '--';
      return drawEmptyPlot(cv, t('empty_result'));
    }
    const c = prepCanvas(cv);
    if (!c) return;
    const { ctx, w, h } = c;
    const pad = { l: 48, r: 14, t: 12, b: 24 };
    const ph = h - pad.t - pad.b;
    const { minDb, maxDb, hasAdcFs } = computeTimeDomainDbBounds(td);
    const yDb = (v) => {
      const sv = Number.isFinite(v) ? v : minDb;
      return pad.t + ((maxDb - Math.max(minDb, Math.min(maxDb, sv))) / Math.max(1, maxDb - minDb)) * ph;
    };
    drawTimeDomainGrid(ctx, td, pad, w, h, minDb, maxDb, yDb);
    drawTimeDomainThresholds(ctx, td, pad, w, minDb, maxDb, hasAdcFs, yDb);
    drawTimeDomainEnvelopeAndCursor(ctx, td, pad, w, h, yDb);
  }

  function drawLossCurve() {
    const cv = $('cv-loss');
    const pts = (state.lossDraft || []).filter((p) => Number.isFinite(p.freq_hz) && Number.isFinite(p.loss_db));
    if (!pts.length) return drawEmptyPlot(cv, t('empty_loss'));
    const c = prepCanvas(cv);
    if (!c) return;
    const { ctx, w, h } = c;
    const padL = 48, padR = 16, padT = 16, padB = 24;
    const pw = w - padL - padR, ph = h - padT - padB;
    const minF = Math.min(...pts.map((p) => p.freq_hz)) * 0.9;
    const maxF = Math.max(...pts.map((p) => p.freq_hz)) * 1.1 || minF + 1e9;
    const minL = Math.min(0, Math.floor(Math.min(...pts.map((p) => p.loss_db)) - 1));
    const maxL = Math.max(minL + 2, Math.ceil(Math.max(...pts.map((p) => p.loss_db)) + 1));
    const spanL = Math.max(1, maxL - minL);

    ctx.fillStyle = css('--plot-bg'); ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = css('--plot-grid'); ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3'); ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    for (let k = 0; k <= 4; k++) {
      const y = padT + (k / 4) * ph;
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.textAlign = 'right'; ctx.fillText(`${(maxL - (k / 4) * spanL).toFixed(1)} dB`, padL - 7, y + 3.5);
    }
    for (let i = 0; i <= 4; i++) {
      const x = padL + (i / 4) * pw;
      ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, h - padB); ctx.stroke();
      ctx.textAlign = 'center'; ctx.fillText(fmtFreq(minF + (i / 4) * (maxF - minF)), x, h - 6);
    }
    ctx.beginPath();
    pts.forEach((p, i) => {
      const x = padL + ((p.freq_hz - minF) / Math.max(1, maxF - minF)) * pw;
      const y = padT + ((maxL - p.loss_db) / spanL) * ph;
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.strokeStyle = css('--brand'); ctx.lineWidth = 1.8; ctx.stroke();
    ctx.fillStyle = css('--brand');
    pts.forEach((p) => {
      const x = padL + ((p.freq_hz - minF) / Math.max(1, maxF - minF)) * pw;
      const y = padT + ((maxL - p.loss_db) / spanL) * ph;
      ctx.beginPath(); ctx.arc(x, y, 3.5, 0, Math.PI * 2); ctx.fill();
    });
  }

  function drawResultsCanvases() {
    drawSpectrum();
    drawConstellation();
    drawTimeDomain();
    if (A.renderCellularSection) A.renderCellularSection();
  }
  function drawVisibleCanvases() {
    if (state.view === 'results') drawResultsCanvases();
    if (state.view === 'calibration') drawLossCurve();
  }

  Object.assign(A, {
    prepCanvas, drawEmptyPlot, drawSpectrum, drawConstellation, drawTimeDomain, drawLossCurve, drawResultsCanvases, drawVisibleCanvases
  });
})();
