(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, t, css, fmtFreq } = A;

  // ==================== HIGH-PERFORMANCE CANVAS RENDERERS ====================
  function prepCanvas(canvas) {
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    if (rect.width < 80 || rect.height < 50) return null;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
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
    const padL = 48, padR = 14, padT = 14, padB = 26;
    const pw = w - padL - padR, ph = h - padT - padB;

    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < sp.bins; i++) {
      if (Number.isFinite(sp.min[i]) && sp.min[i] < lo) lo = sp.min[i];
      if (Number.isFinite(sp.max[i]) && sp.max[i] > hi) hi = sp.max[i];
    }
    const spanHz = sp.spacingHz * Math.max(1, sp.bins - 1);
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
    const yDb = (v) => {
      const sv = Number.isFinite(v) ? v : minDb;
      return padT + ((maxDb - Math.max(minDb, Math.min(maxDb, sv))) / Math.max(1, maxDb - minDb)) * ph;
    };

    ctx.fillStyle = css('--plot-bg');
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = css('--plot-grid');
    ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3');
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    for (let k = 0; k <= 5; k++) {
      const db = maxDb - (k / 5) * (maxDb - minDb);
      const y = yDb(db);
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.textAlign = 'right'; ctx.fillText(db.toFixed(0), padL - 7, y + 3.5);
    }

    for (let i = 0; i <= 4; i++) {
      const x = padL + (i / 4) * pw;
      ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, h - padB); ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(fmtFreq(sp.startHz + (i / 4) * spanHz), x, h - 7);
    }

    if (sp.segments > 1 && !state.specZoom) {
      ctx.save(); ctx.setLineDash([4, 4]); ctx.strokeStyle = css('--plot-seg');
      for (let s = 1; s < sp.segments; s++) {
        const sx = padL + (s / sp.segments) * pw;
        ctx.beginPath(); ctx.moveTo(sx, padT); ctx.lineTo(sx, h - padB); ctx.stroke();
      }
      ctx.restore();
    }

    // Min/Max peak-preserving band
    ctx.beginPath();
    for (let i = 0; i < sp.bins; i++) {
      const x = padL + (i / Math.max(1, sp.bins - 1)) * pw;
      const y = yDb(sp.max[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    for (let i = sp.bins - 1; i >= 0; i--) {
      const x = padL + (i / Math.max(1, sp.bins - 1)) * pw;
      ctx.lineTo(x, yDb(sp.min[i]));
    }
    ctx.closePath();
    ctx.fillStyle = css('--plot-trace-fill');
    ctx.fill();

    // Peak trace line
    ctx.beginPath();
    for (let i = 0; i < sp.bins; i++) {
      const x = padL + (i / Math.max(1, sp.bins - 1)) * pw;
      const y = yDb(sp.max[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    ctx.strokeStyle = css('--plot-trace');
    ctx.lineWidth = 1.5;
    ctx.stroke();
    if (A.drawSpectrumMaskOverlay) {
      A.drawSpectrumMaskOverlay(ctx, sp, padL, pw, padT, ph, yDb);
    }

    // Drag zoom selection
    if (state.specDrag) {
      const x1 = Math.min(state.specDrag.x0, state.specDrag.x1);
      const x2 = Math.max(state.specDrag.x0, state.specDrag.x1);
      ctx.fillStyle = css('--brand-soft');
      ctx.fillRect(x1, padT, x2 - x1, ph);
    }

    if (state.specHover >= 0 && state.specHover < sp.bins) {
      const hx = padL + (state.specHover / Math.max(1, sp.bins - 1)) * pw;
      const hy = yDb(sp.max[state.specHover]);
      ctx.strokeStyle = css('--ink-3');
      ctx.setLineDash([2, 2]);
      ctx.beginPath(); ctx.moveTo(hx, padT); ctx.lineTo(hx, h - padB); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = css('--plot-trace');
      ctx.beginPath(); ctx.arc(hx, hy, 3.5, 0, Math.PI * 2); ctx.fill();
    } else {
      $('spec-readout').textContent = `${t('drag_zoom')} · ${(state.lastBytes.spec / 1024).toFixed(1)} KB`;
    }
  }

  const offConst = document.createElement('canvas');
  function drawConstellation() {
    const cv = $('cv-const');
    const cd = state.constData;
    if (!cd || cd.total === 0) {
      return drawEmptyPlot(cv, t('no_const'));
    }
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
    if (cd.mode === 1) {
      const g = cd.gridSize;
      if (offConst.width !== g || offConst.height !== g) { offConst.width = g; offConst.height = g; }
      const octx = offConst.getContext('2d');
      const img = octx.createImageData(g, g);
      const data = img.data;
      const logMax = Math.log1p(cd.maxCell);
      const isDark = state.theme === 'dark';
      const cLow = isDark ? [125, 68, 50] : [225, 168, 144];
      const cMid = pass ? (isDark ? [218, 119, 86] : [201, 100, 66]) : [210, 72, 66];
      const cHigh = isDark ? [252, 232, 210] : [118, 40, 24];

      for (let i = 0; i < cd.cells.length; i++) {
        const [gx, gy, cnt] = cd.cells[i];
        const n = Math.log1p(cnt) / Math.max(0.001, logMax);
        let r, gr, b;
        if (n < 0.55) {
          const k = n / 0.55;
          r = cLow[0] + (cMid[0] - cLow[0]) * k;
          gr = cLow[1] + (cMid[1] - cLow[1]) * k;
          b = cLow[2] + (cMid[2] - cLow[2]) * k;
        } else {
          const k = (n - 0.55) / 0.45;
          r = cMid[0] + (cHigh[0] - cMid[0]) * k;
          gr = cMid[1] + (cHigh[1] - cMid[1]) * k;
          b = cMid[2] + (cHigh[2] - cMid[2]) * k;
        }
        // Paint a crisp 2x2 pixel splat so sparse symbols remain legible on HiDPI screens
        for (let dy = 0; dy <= 1; dy++) {
          const yy = Math.min(g - 1, gy + dy);
          for (let dx = 0; dx <= 1; dx++) {
            const xx = Math.min(g - 1, gx + dx);
            const idx = (yy * g + xx) * 4;
            data[idx] = r; data[idx + 1] = gr; data[idx + 2] = b;
            data[idx + 3] = Math.max(data[idx + 3], Math.min(255, Math.round(135 + n * 120)));
          }
        }
      }
      octx.putImageData(img, 0, 0);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(offConst, ox, oy, size, size);
    } else {
      ctx.fillStyle = pass ? css('--plot-trace') : css('--danger');
      const safeScale = (Number.isFinite(cd.scale) && cd.scale > 0) ? cd.scale : 1.0;
      const inv = 0.5 / Math.max(0.01, safeScale);
      for (let i = 0; i < cd.count; i++) {
        const re = cd.iq[i * 2], im = cd.iq[i * 2 + 1];
        if (!Number.isFinite(re) || !Number.isFinite(im)) continue;
        const px = ox + (re * inv + 0.5) * size;
        const py = oy + (-im * inv + 0.5) * size;
        ctx.fillRect(px - 1, py - 1, 2.2, 2.2);
      }
    }

    ctx.fillStyle = css('--ink-3');
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillText('I', ox + size - 10, cy - 5);
    ctx.fillText('Q', cx + 5, oy + 12);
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
    const padL = 48, padR = 14, padT = 12, padB = 24;
    const pw = w - padL - padR, ph = h - padT - padB;

    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < td.buckets; i++) {
      if (Number.isFinite(td.min[i]) && td.min[i] < lo) lo = td.min[i];
      if (Number.isFinite(td.max[i]) && td.max[i] > hi) hi = td.max[i];
    }
    if (!Number.isFinite(lo) || !Number.isFinite(hi)) { lo = -120; hi = 0; }
    const trigRef = Number.isFinite(td.triggerDbm) ? td.triggerDbm : hi;
    const maxDb = Math.ceil((Math.max(hi, trigRef) + 10) / 10) * 10;
    const minDb = Math.min(maxDb - 40, Math.floor((lo - 8) / 10) * 10);
    const yDb = (v) => {
      const sv = Number.isFinite(v) ? v : minDb;
      return padT + ((maxDb - Math.max(minDb, Math.min(maxDb, sv))) / Math.max(1, maxDb - minDb)) * ph;
    };

    ctx.fillStyle = css('--plot-bg');
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = css('--plot-grid');
    ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3');
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';

    for (let k = 0; k <= 4; k++) {
      const db = maxDb - (k / 4) * (maxDb - minDb);
      const y = yDb(db);
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.textAlign = 'right'; ctx.fillText(db.toFixed(0), padL - 7, y + 3.5);
    }
    const durUs = (Number.isFinite(td.durationS) && td.durationS > 0 ? td.durationS : 0) * 1e6;
    for (let i = 0; i <= 4; i++) {
      const x = padL + (i / 4) * pw;
      ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, h - padB); ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${((i / 4) * durUs).toFixed(0)} µs`, x, h - 6);
    }

    // Trigger threshold line
    if (td.triggerDbm >= minDb && td.triggerDbm <= maxDb) {
      const yt = yDb(td.triggerDbm);
      ctx.save(); ctx.setLineDash([4, 4]); ctx.strokeStyle = css('--plot-seg');
      ctx.beginPath(); ctx.moveTo(padL, yt); ctx.lineTo(w - padR, yt); ctx.stroke();
      ctx.restore();
      ctx.fillStyle = css('--plot-seg');
      ctx.textAlign = 'left';
      ctx.fillText(`Trig ${td.triggerDbm.toFixed(0)} dBm`, padL + 6, yt - 4);
    }

    // Min/Max envelope band
    ctx.beginPath();
    for (let i = 0; i < td.buckets; i++) {
      const x = padL + (i / Math.max(1, td.buckets - 1)) * pw;
      const y = yDb(td.max[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    for (let i = td.buckets - 1; i >= 0; i--) {
      const x = padL + (i / Math.max(1, td.buckets - 1)) * pw;
      ctx.lineTo(x, yDb(td.min[i]));
    }
    ctx.closePath();
    ctx.fillStyle = css('--plot-env-band');
    ctx.fill();

    // Avg envelope line
    ctx.beginPath();
    for (let i = 0; i < td.buckets; i++) {
      const x = padL + (i / Math.max(1, td.buckets - 1)) * pw;
      const y = yDb(td.avg[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    ctx.strokeStyle = css('--plot-env');
    ctx.lineWidth = 1.5;
    ctx.stroke();

    if (state.timeHover >= 0 && state.timeHover < td.buckets) {
      const hx = padL + (state.timeHover / Math.max(1, td.buckets - 1)) * pw;
      ctx.strokeStyle = css('--ink-3'); ctx.setLineDash([2, 2]);
      ctx.beginPath(); ctx.moveTo(hx, padT); ctx.lineTo(hx, h - padB); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = css('--plot-env');
      ctx.beginPath(); ctx.arc(hx, yDb(td.avg[state.timeHover]), 3.5, 0, Math.PI * 2); ctx.fill();
    } else {
      $('time-readout').textContent = `${t('hover_time')} · ${(state.lastBytes.td / 1024).toFixed(1)} KB`;
    }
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
    const rawMinL = Math.min(...pts.map((p) => p.loss_db));
    const rawMaxL = Math.max(...pts.map((p) => p.loss_db));
    const minL = Math.min(0, Math.floor(rawMinL - 1));
    const maxL = Math.max(minL + 2, Math.ceil(rawMaxL + 1));
    const spanL = Math.max(1, maxL - minL);

    ctx.fillStyle = css('--plot-bg'); ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = css('--plot-grid'); ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3'); ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    for (let k = 0; k <= 4; k++) {
      const lv = maxL - (k / 4) * spanL;
      const y = padT + (k / 4) * ph;
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.textAlign = 'right'; ctx.fillText(`${lv.toFixed(1)} dB`, padL - 7, y + 3.5);
    }
    for (let i = 0; i <= 4; i++) {
      const f = minF + (i / 4) * (maxF - minF);
      const x = padL + (i / 4) * pw;
      ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, h - padB); ctx.stroke();
      ctx.textAlign = 'center'; ctx.fillText(fmtFreq(f), x, h - 6);
    }

    ctx.beginPath();
    pts.forEach((p, i) => {
      const x = padL + ((p.freq_hz - minF) / Math.max(1, maxF - minF)) * pw;
      const y = padT + ((maxL - p.loss_db) / spanL) * ph;
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.strokeStyle = css('--brand'); ctx.lineWidth = 1.8; ctx.stroke();
    pts.forEach((p) => {
      const x = padL + ((p.freq_hz - minF) / Math.max(1, maxF - minF)) * pw;
      const y = padT + ((maxL - p.loss_db) / spanL) * ph;
      ctx.fillStyle = css('--brand');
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
