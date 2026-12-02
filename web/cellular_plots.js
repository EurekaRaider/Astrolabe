(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, t, css, escHtml } = A;

  function metricVal(res, key) {
    if (!res || !Array.isArray(res.metrics)) return null;
    const hit = res.metrics.find((m) => m.name === key);
    return hit && hit.value !== null && Number.isFinite(Number(hit.value)) ? Number(hit.value) : null;
  }

  function isCellularResult(res, stdKey) {
    const u = String((res && (res.standard_prefix || res.standard)) || stdKey || '').toUpperCase();
    return u.startsWith('LTE') || u.startsWith('NR5G');
  }

  function drawSpectrumMaskOverlay(ctx, sp, padL, pw, padT, ph, yDb) {
    if (!state.showMaskOverlay || state.showingStitchedSpec || !state.resultObj) return;
    const tr = state.resultObj.traces;
    const segs = tr && Array.isArray(tr.mask_segments) ? tr.mask_segments : [];
    const spanHz = sp.spacingHz * Math.max(1, sp.bins - 1);
    if (!segs.length || !(sp.bins > 1) || !(spanHz > 0) || !(pw > 0) || !(ph > 0)) return;

    const fStart = sp.startHz, fStop = fStart + spanHz;
    const xFreq = (f) => padL + ((f - fStart) / spanHz) * pw;

    ctx.save();
    ctx.beginPath(); ctx.rect(padL, padT, pw, ph); ctx.clip();
    ctx.strokeStyle = css('--plot-mask');
    ctx.lineWidth = 1.45;
    ctx.setLineDash([5, 3]);
    let prevF = null;
    ctx.beginPath();
    for (let i = 0; i < segs.length; i++) {
      const s = segs[i];
      if (!Number.isFinite(s.f0) || !Number.isFinite(s.f1) || !Number.isFinite(s.l0) || !Number.isFinite(s.l1)) continue;
      if (s.f1 < fStart && s.f0 < fStart) continue;
      if (s.f0 > fStop && s.f1 > fStop) continue;
      if (prevF !== null && Math.abs(s.f0 - prevF) <= Math.max(1000, spanHz * 1e-4)) {
        ctx.lineTo(xFreq(s.f0), yDb(s.l0));
      } else {
        ctx.moveTo(xFreq(s.f0), yDb(s.l0));
      }
      ctx.lineTo(xFreq(s.f1), yDb(s.l1));
      prevF = s.f1;
    }
    ctx.stroke();
    ctx.restore();
  }

  function renderCaSplitCard(res) {
    const card = $('ca-split-card');
    if (!card) return;
    const p0 = metricVal(res, 'CC0_POWER_RMS');
    const p1 = metricVal(res, 'CC1_POWER_RMS');
    if (p0 === null || p1 === null) {
      card.classList.add('hidden'); card.innerHTML = ''; return;
    }
    const fmt = (v, d = 2, u = '') => (v === null ? '--' : `${v.toFixed(d)}${u ? ' ' + u : ''}`);
    const cols = [0, 1].map((idx) => {
      const pfx = `CC${idx}_`;
      const crc = metricVal(res, `${pfx}CRC_PASS`);
      const pass = crc === null ? true : crc >= 0.5;
      const obw = metricVal(res, `${pfx}OBW_HZ`);
      return `<div class="well ca-carrier-pane">
        <div class="foot-row" style="padding-bottom:6px;border-bottom:1px solid var(--hairline);">
          <strong class="mono">${escHtml(t('ca_cc_lbl'))} CC${idx}</strong>
          <span class="pill mono ${pass ? 'pill-ok' : 'pill-danger'}">${pass ? 'CRC PASS' : 'CRC FAIL'}</span>
        </div>
        <div class="grid-stat-4 mono" style="margin-top:8px;font-size:12px;">
          <div><div class="faint">${escHtml(t('ca_pwr'))}</div><div style="font-weight:600;">${fmt(metricVal(res, `${pfx}POWER_RMS`), 2, 'dBm')}</div></div>
          <div><div class="faint">EVM</div><div style="font-weight:600;">${fmt(metricVal(res, `${pfx}EVM_RMS_PCT`), 2, '%')} (${fmt(metricVal(res, `${pfx}EVM_RMS_DB`), 1, 'dB')})</div></div>
          <div><div class="faint">${escHtml(t('ca_ferr'))}</div><div style="font-weight:600;">${fmt(metricVal(res, `${pfx}FREQ_ERROR`), 1, 'Hz')}</div></div>
          <div><div class="faint">${escHtml(t('ca_obw'))}</div><div style="font-weight:600;">${obw && obw > 0 ? `${(obw / 1e6).toFixed(2)} MHz` : '--'}</div></div>
        </div>
      </div>`;
    }).join('');
    card.classList.remove('hidden');
    card.innerHTML = `<div class="foot-row" style="margin-bottom:10px;">
      <span class="card-title">${escHtml(t('ca_split_hd'))}</span>
      <span class="pill pill-brand mono">${escHtml(t('ca_contig_tag'))}</span>
    </div><div class="grid-2">${cols}</div>`;
  }

  function drawPlotGridDb(ctx, w, padL, padR, yDb, ticks) {
    ctx.strokeStyle = css('--plot-grid');
    ctx.fillStyle = css('--ink-3');
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    ticks.forEach((db) => {
      const y = yDb(db);
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.textAlign = 'right'; ctx.fillText(`${db}`, padL - 6, y + 3.5);
    });
  }

  function drawRbAxisAndHover(ctx, rbp, nRb, padL, padT, h, padB, stepW) {
    ctx.fillStyle = css('--ink-3');
    if (nRb === 1) {
      ctx.textAlign = 'center';
      ctx.fillText('RB0', padL + 0.5 * stepW, h - 6);
    } else {
      const seen = new Set();
      const steps = Math.min(4, nRb - 1);
      for (let k = 0; k <= steps; k++) {
        const rbIdx = Math.round((k / steps) * (nRb - 1));
        if (seen.has(rbIdx)) continue;
        seen.add(rbIdx);
        const x = padL + (rbIdx + 0.5) * stepW;
        ctx.textAlign = k === 0 ? 'left' : (k === steps ? 'right' : 'center');
        ctx.fillText(`RB${rbIdx}`, x, h - 6);
      }
    }

    if (state.rbHover >= 0 && state.rbHover < nRb) {
      const hi = state.rbHover;
      const hx = padL + (hi + 0.5) * stepW;
      ctx.strokeStyle = css('--ink-3'); ctx.setLineDash([2, 2]);
      ctx.beginPath(); ctx.moveTo(hx, padT); ctx.lineTo(hx, h - padB); ctx.stroke();
      ctx.setLineDash([]);
      const allocTxt = (rbp.allocated && rbp.allocated[hi]) ? t('rb_alloc') : t('rb_unalloc');
      const ccTxt = rbp.cc_split_rb > 0
        ? (hi < rbp.cc_split_rb ? `CC0 RB#${hi} · ` : `CC1 RB#${hi - rbp.cc_split_rb} · `)
        : `RB#${hi} · `;
      const rawV = Number(rbp.power_dbc[hi]);
      $('rb-readout').textContent = `${ccTxt}${allocTxt} · ${Number.isFinite(rawV) ? rawV.toFixed(2) : '--'} dBc`;
    } else if ($('rb-readout')) {
      $('rb-readout').textContent = t('hover_rb');
    }
  }

  function drawRbProfile() {
    const cv = $('cv-rb-profile');
    if (!cv) return;
    const res = state.resultObj;
    const rbp = res && res.traces && res.traces.has_rb_profile ? res.traces.rb_profile : null;
    if (!rbp || !rbp.total_rb || !Array.isArray(rbp.power_dbc)) {
      if ($('rb-meta-pill')) $('rb-meta-pill').textContent = '--';
      if ($('rb-readout')) $('rb-readout').textContent = '--';
      return A.drawEmptyPlot(cv, t('no_rb_profile'));
    }

    const nRb = rbp.total_rb;
    const allocCnt = (rbp.allocated || []).reduce((acc, x) => acc + (x ? 1 : 0), 0);
    if ($('rb-meta-pill')) {
      $('rb-meta-pill').textContent = `${allocCnt}/${nRb} RB · ${Number(rbp.scs_khz || 15).toFixed(0)} kHz`;
    }

    const c = A.prepCanvas(cv);
    if (!c) return;
    const { ctx, w, h } = c;
    const padL = 46, padR = 14, padT = 14, padB = 24;
    const pw = w - padL - padR, ph = h - padT - padB;
    const minDb = -70, maxDb = 8;
    const yDb = (v) => padT + ((maxDb - Math.max(minDb, Math.min(maxDb, v))) / (maxDb - minDb)) * ph;

    ctx.fillStyle = css('--plot-bg'); ctx.fillRect(0, 0, w, h);
    drawPlotGridDb(ctx, w, padL, padR, yDb, [0, -20, -40, -60]);

    if (allocCnt > 0 && allocCnt < nRb) {
      const yLim = yDb(-25);
      ctx.save(); ctx.setLineDash([4, 3]); ctx.strokeStyle = css('--plot-mask');
      ctx.beginPath(); ctx.moveTo(padL, yLim); ctx.lineTo(w - padR, yLim); ctx.stroke();
      ctx.restore();
      ctx.fillStyle = css('--plot-mask'); ctx.textAlign = 'right';
      ctx.fillText('IBE -25 dBc', w - padR - 4, yLim - 4);
    }

    const stepW = pw / Math.max(1, nRb);
    const barW = stepW <= 1.2 ? Math.max(0.5, stepW) : Math.max(1.0, stepW - (nRb > 140 ? 0.3 : 0.9));
    const yBot = yDb(minDb);
    for (let i = 0; i < nRb; i++) {
      const v = Number.isFinite(rbp.power_dbc[i]) ? rbp.power_dbc[i] : minDb;
      const isAlloc = Boolean(rbp.allocated && rbp.allocated[i]);
      ctx.fillStyle = isAlloc ? css('--plot-trace') : (v > -25 ? css('--danger') : css('--plot-env'));
      ctx.globalAlpha = stepW <= 1.2 ? 1.0 : (isAlloc ? 0.88 : 0.68);
      ctx.fillRect(padL + i * stepW, yDb(v), barW, Math.max(1, yBot - yDb(v)));
    }
    ctx.globalAlpha = 1.0;

    if (rbp.cc_split_rb > 0 && rbp.cc_split_rb < nRb) {
      const sx = padL + rbp.cc_split_rb * stepW;
      ctx.save(); ctx.setLineDash([4, 4]); ctx.strokeStyle = css('--plot-seg');
      ctx.beginPath(); ctx.moveTo(sx, padT); ctx.lineTo(sx, h - padB); ctx.stroke();
      ctx.restore();
      ctx.fillStyle = css('--plot-seg'); ctx.textAlign = 'center';
      ctx.fillText('CC0 | CC1', sx, padT + 10);
    }
    drawRbAxisAndHover(ctx, rbp, nRb, padL, padT, h, padB, stepW);
  }

  function inferCarrierBwHz(res) {
    const tr = (res && res.traces) || {};
    const segs = Array.isArray(tr.mask_segments) ? tr.mask_segments : [];
    const fc = Number(res && res.center_freq_hz);
    const cap = segs.find((s) => Number.isFinite(fc) && s.f0 < fc && s.f1 > fc && Math.abs(s.l0 - s.l1) < 1e-3);
    if (cap && cap.f1 > cap.f0) return cap.f1 - cap.f0;
    const rbp = tr.rb_profile;
    if (rbp && rbp.total_rb > 0 && rbp.scs_khz > 0) return (rbp.total_rb * 12 * rbp.scs_khz * 1e3) / 0.92;
    return metricVal(res, 'OBW_HZ') || 20e6;
  }

  function drawAclrBars() {
    const cv = $('cv-aclr');
    if (!cv) return;
    const res = state.resultObj;
    const adjL = metricVal(res, 'ACP_ADJ1'), adjU = metricVal(res, 'ACP_ADJ2');
    const mainDbm = metricVal(res, 'POWER_RMS') ?? metricVal(res, 'MASK_REF_PEAK');
    if (adjL === null || adjU === null) {
      if ($('aclr-meta-pill')) $('aclr-meta-pill').textContent = '--';
      return A.drawEmptyPlot(cv, t('no_aclr'));
    }

    const tr = res.traces || {};
    const f0 = Number(tr.spectrum_start_hz), df = Number(tr.spectrum_bin_spacing_hz), nBins = Number(tr.spectrum_bins || 0);
    const f1 = f0 + Math.max(0, nBins - 1) * df;
    const fc = Number(res.center_freq_hz || 0);
    const chBw = inferCarrierBwHz(res);
    const spanKnown = nBins > 1 && df > 0 && Number.isFinite(f0) && Number.isFinite(fc);
    const adjValid = spanKnown
      ? (f0 <= fc - 1.44 * chBw + df && f1 >= fc + 1.44 * chBw - df)
      : !(adjL === -80 && adjU === -80);
    const utraNeed = 0.5 * chBw + 2.5e6 + 1.92e6;
    const uL = metricVal(res, 'ACLR_UTRA1_LOWER_DBC'), uU = metricVal(res, 'ACLR_UTRA1_UPPER_DBC');
    const hasUtra = uL !== null && uU !== null && (spanKnown
      ? (f0 <= fc - utraNeed + df && f1 >= fc + utraNeed - df)
      : !(uL === -80 && uU === -80));
    const adjLim = metricVal(res, 'ACLR_LIMIT_DBC') ?? -30;

    if ($('aclr-meta-pill')) {
      const worst = Math.max(adjL, adjU);
      $('aclr-meta-pill').textContent = adjValid ? `${t('aclr_worst')} ${worst.toFixed(1)} dBc` : t('aclr_need_span');
      $('aclr-meta-pill').className = `pill mono ${!adjValid ? 'pill-warn' : (worst <= adjLim ? 'pill-ok' : 'pill-danger')}`;
    }

    const bars = [];
    if (hasUtra) bars.push({ lbl: 'UTRA-', val: uL, ok: uL <= -33, valid: true });
    bars.push({ lbl: 'ADJ-', val: adjL, ok: adjL <= adjLim, valid: adjValid });
    bars.push({ lbl: 'MAIN', val: 0, main: true, sub: mainDbm !== null ? `${mainDbm.toFixed(1)} dBm` : '0 dBc', valid: true });
    bars.push({ lbl: 'ADJ+', val: adjU, ok: adjU <= adjLim, valid: adjValid });
    if (hasUtra) bars.push({ lbl: 'UTRA+', val: uU, ok: uU <= -33, valid: true });

    const c = A.prepCanvas(cv);
    if (!c) return;
    const { ctx, w, h } = c;
    const padL = 44, padR = 14, padT = 18, padB = 26;
    const pw = w - padL - padR, ph = h - padT - padB;
    const minDb = -75, maxDb = 6;
    const yDb = (v) => padT + ((maxDb - Math.max(minDb, Math.min(maxDb, v))) / (maxDb - minDb)) * ph;

    ctx.fillStyle = css('--plot-bg'); ctx.fillRect(0, 0, w, h);
    drawPlotGridDb(ctx, w, padL, padR, yDb, [0, -20, -40, -60]);

    const yLim = yDb(adjLim);
    ctx.save(); ctx.setLineDash([4, 3]); ctx.strokeStyle = css('--plot-mask');
    ctx.beginPath(); ctx.moveTo(padL, yLim); ctx.lineTo(w - padR, yLim); ctx.stroke();
    ctx.restore();
    ctx.fillStyle = css('--plot-mask'); ctx.textAlign = 'right';
    ctx.fillText(`${adjLim.toFixed(0)} dBc`, w - padR - 4, yLim - 4);

    const slotW = pw / bars.length, bw = Math.min(44, slotW * 0.56), yBot = yDb(minDb);
    bars.forEach((b, idx) => {
      const cx = padL + (idx + 0.5) * slotW, x = cx - bw / 2;
      if (!b.valid) {
        ctx.strokeStyle = css('--hairline-strong'); ctx.setLineDash([3, 3]);
        ctx.strokeRect(x, yDb(-35), bw, yBot - yDb(-35)); ctx.setLineDash([]);
        ctx.fillStyle = css('--ink-3'); ctx.textAlign = 'center'; ctx.fillText('SPAN', cx, yDb(-35) - 5);
      } else {
        const y = yDb(b.val);
        ctx.fillStyle = b.main ? css('--brand') : (b.ok ? css('--plot-env') : css('--danger'));
        ctx.globalAlpha = b.main ? 0.9 : 0.82;
        ctx.fillRect(x, y, bw, Math.max(2, yBot - y)); ctx.globalAlpha = 1.0;
        ctx.fillStyle = css('--ink'); ctx.textAlign = 'center';
        ctx.fillText(b.main ? b.sub : `${b.val.toFixed(1)}`, cx, Math.max(12, y - 5));
      }
      ctx.fillStyle = css('--ink-2'); ctx.textAlign = 'center'; ctx.fillText(b.lbl, cx, h - 7);
    });
  }

  function renderCellularSection() {
    const sec = $('cellular-section');
    if (!sec) return;
    const maskBtn = $('btn-mask-overlay');
    if (maskBtn) {
      const tr = state.resultObj && state.resultObj.traces;
      const hasMask = Boolean(tr && tr.has_mask && Array.isArray(tr.mask_segments) && tr.mask_segments.length > 0 && !state.showingStitchedSpec);
      maskBtn.classList.toggle('hidden', !hasMask);
      maskBtn.dataset.active = String(state.showMaskOverlay);
    }
    const show = isCellularResult(state.resultObj, state.std);
    sec.classList.toggle('hidden', !show);
    if (!show) return;
    renderCaSplitCard(state.resultObj);
    drawRbProfile();
    drawAclrBars();
  }

  function bindCellularPlotEvents() {
    const cvRb = $('cv-rb-profile');
    if (cvRb) {
      cvRb.addEventListener('mousemove', (e) => {
        const rbp = state.resultObj && state.resultObj.traces && state.resultObj.traces.rb_profile;
        if (!rbp || !rbp.total_rb) return;
        const r = cvRb.getBoundingClientRect(), padL = 46, padR = 14, pw = r.width - padL - padR;
        if (pw <= 0) return;
        const u = Math.max(0, Math.min(0.9999, (e.clientX - r.left - padL) / pw));
        state.rbHover = Math.floor(u * rbp.total_rb);
        drawRbProfile();
      });
      cvRb.addEventListener('mouseleave', () => { state.rbHover = -1; drawRbProfile(); });
    }
    const maskBtn = $('btn-mask-overlay');
    if (maskBtn) {
      maskBtn.addEventListener('click', () => {
        state.showMaskOverlay = !state.showMaskOverlay;
        maskBtn.dataset.active = String(state.showMaskOverlay);
        A.drawSpectrum();
      });
    }
  }

  Object.assign(A, {
    drawSpectrumMaskOverlay, renderCellularSection, drawRbProfile, drawAclrBars, bindCellularPlotEvents
  });
})();
