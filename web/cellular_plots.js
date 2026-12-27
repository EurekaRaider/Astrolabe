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

    const fStart = sp.startHz;
    const fStop = fStart + spanHz;
    const xFreq = (f) => padL + ((f - fStart) / spanHz) * pw;

    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, pw, ph);
    ctx.clip();
    ctx.strokeStyle = css('--plot-mask');
    ctx.lineWidth = 1.45;
    ctx.setLineDash([5, 3]);
    let prevF = null;
    ctx.beginPath();
    for (let i = 0; i < segs.length; i++) {
      const s = segs[i];
      if (!Number.isFinite(s.f0) || !Number.isFinite(s.f1) || !Number.isFinite(s.l0) || !Number.isFinite(s.l1)) {
        continue;
      }
      if ((s.f1 < fStart && s.f0 < fStart) || (s.f0 > fStop && s.f1 > fStop)) continue;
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
      card.classList.add('hidden');
      card.innerHTML = '';
      return;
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
    ctx.textAlign = 'right';
    ticks.forEach((db) => {
      const y = yDb(db);
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.fillText(`${db}`, padL - 6, y + 3.5);
    });
  }

  function carrierLeakageLimitDbc(pwrDbm) {
    if (pwrDbm > 10.0) return -28.0;
    if (pwrDbm >= 0.0) return -25.0;
    if (pwrDbm >= -30.0) return -20.0;
    return -10.0;
  }

  function resolveSegmentIbeParams(res, segIdx, is2cc) {
    const stdName = String((res && (res.standard_prefix || res.standard)) || state.std || '').toUpperCase();
    const stdKey = stdName.startsWith('NR5G') ? 'NR5G' : 'LTE';
    const rawPm = (!state.historyId && state.instState && state.instState.standard_params &&
                   state.instState.standard_params[stdKey]) || {};
    const pm = A.expandPresetFields ? A.expandPresetFields(stdKey, rawPm) : rawPm;
    const pfx = is2cc ? `cc${segIdx}.` : '';
    const isCtrlCh = /(PUCCH|PRACH|SRS)/.test(String((res && res.standard) || '').toUpperCase());
    let mod = '64QAM';
    if (isCtrlCh) {
      mod = 'QPSK';
    } else if (pm[`${pfx}mod`] || pm.mod) {
      mod = String(pm[`${pfx}mod`] || pm.mod).toUpperCase();
    } else if (pm[`${pfx}mcs`] !== undefined || pm.mcs !== undefined) {
      const mcs = pm[`${pfx}mcs`] ?? pm.mcs;
      mod = stdKey === 'NR5G' && A.nrMcsToMod ? A.nrMcsToMod(mcs) : (A.lteMcsToMod ? A.lteMcsToMod(mcs, 'UL') : '64QAM');
    }
    const evmMap = { PI2BPSK: stdKey === 'NR5G' ? 30.0 : 17.5, BPSK: stdKey === 'NR5G' ? 30.0 : 17.5, QPSK: 17.5, '16QAM': 12.5, '64QAM': 8.0, '256QAM': 3.5 };
    const evmOv = Number(pm[`${pfx}evm_limit_pct`] ?? pm.evm_limit_pct);
    const evmLimitPct = Number.isFinite(evmOv) && evmOv > 0 ? evmOv : (evmMap[mod] ?? 8.0);
    const pwrDbm = (is2cc ? metricVal(res, `CC${segIdx}_POWER_RMS`) : null) ?? metricVal(res, 'POWER_RMS') ?? 0.0;
    const scsKhz = Number(pm[`${pfx}scs`] || pm.scs) || null;
    return { iqDbc: mod === '256QAM' ? -28.0 : -25.0, evmLimitPct, pwrDbm, scsKhz };
  }

  function compute2ccSegmentPsdOffsets(segments, alloc, rbp, res) {
    if (segments.length !== 2) return [0.0, 0.0];
    const baseScs = Math.max(1.0, Number(rbp.scs_khz || 15));
    const psds = segments.map(([s0, s1], idx) => {
      let cnt = 0;
      for (let i = s0; i < s1; i++) if (alloc[i]) cnt++;
      const p = resolveSegmentIbeParams(res, idx, true);
      return p.pwrDbm - 10.0 * Math.log10(Math.max(1, cnt) * Math.max(1.0, p.scsKhz || baseScs));
    });
    const peak = Math.max(psds[0], psds[1]);
    return psds.map((v) => (Number.isFinite(v - peak) ? v - peak : 0.0));
  }

  // Matches C++ 3GPP TS 36.101 / TS 38.101-1 compute_3gpp_ibe_limit_dbc + merge_2cc_rb_profiles PSD offset.
  function computeIbeLimits(rbp, res = state.resultObj) {
    const nRb = rbp.total_rb;
    const alloc = rbp.allocated || [];
    const limits = new Array(nRb).fill(null);
    const split = rbp.cc_split_rb > 0 && rbp.cc_split_rb < nRb ? rbp.cc_split_rb : 0;
    const segments = split > 0 ? [[0, split], [split, nRb]] : [[0, nRb]];
    const psdOffs = compute2ccSegmentPsdOffsets(segments, alloc, rbp, res);

    segments.forEach(([segStart, segEnd], segIdx) => {
      const segLen = segEnd - segStart;
      const allocLocal = [];
      for (let loc = 0; loc < segLen; loc++) if (alloc[segStart + loc]) allocLocal.push(loc);
      const effAlloc = allocLocal.length;
      if (!effAlloc || effAlloc >= segLen) return;
      const { iqDbc, evmLimitPct, pwrDbm } = resolveSegmentIbeParams(res, segIdx, split > 0);
      const psdShift = psdOffs[segIdx] || 0.0;
      const floorNrbDbc = -25.0 - 10.0 * Math.log10(segLen / effAlloc);
      const evmFrac = Math.max(0.01, Math.min(1.0, evmLimitPct / 100.0));
      const absFloorDbc = -57.0 - (pwrDbm - 10.0 * Math.log10(effAlloc));
      const dcPwrTerm = effAlloc * Math.pow(10.0, carrierLeakageLimitDbc(pwrDbm) / 10.0);
      const iqPwrTerm = Math.pow(10.0, iqDbc / 10.0);
      const half = Math.floor(segLen / 2);

      for (let loc = 0; loc < segLen; loc++) {
        const rb = segStart + loc;
        if (alloc[rb]) continue;
        let minDelta = segLen;
        for (let j = 0; j < effAlloc; j++) {
          const d = Math.abs(loc - allocLocal[j]);
          if (d < minDelta) minDelta = d;
        }
        const evmSlopeDbc = 20.0 * Math.log10(evmFrac) - 3.0 - 5.0 * (minDelta - 1) / effAlloc;
        const pGen = Math.pow(10.0, Math.max(floorNrbDbc, evmSlopeDbc, absFloorDbc) / 10.0);
        const pIq = alloc[segStart + (segLen - 1 - loc)] ? iqPwrTerm : 0.0;
        const isDcRb = loc === half || (segLen % 2 === 0 && loc + 1 === half);
        const pDc = isDcRb ? dcPwrTerm : 0.0;
        limits[rb] = 10.0 * Math.log10(Math.max(1e-20, pGen + pIq + pDc)) + psdShift;
      }
    });
    return limits;
  }

  function drawIbeLimitOverlay(ctx, ibeLimits, padL, padR, w, stepW, yDb) {
    let minLim = Infinity;
    let maxLim = -Infinity;
    let inRun = false;
    let prevY = null;

    ctx.save(); ctx.setLineDash([4, 3]); ctx.strokeStyle = css('--plot-mask'); ctx.lineWidth = 1.3;
    ctx.beginPath();
    for (let i = 0; i < ibeLimits.length; i++) {
      const lim = ibeLimits[i];
      if (lim === null || !Number.isFinite(lim)) { inRun = false; prevY = null; continue; }
      if (lim < minLim) minLim = lim;
      if (lim > maxLim) maxLim = lim;
      const x0 = padL + i * stepW, x1 = x0 + stepW, y = yDb(lim);
      if (!inRun) { ctx.moveTo(x0, y); inRun = true; } else if (prevY !== y) { ctx.lineTo(x0, y); }
      ctx.lineTo(x1, y);
      prevY = y;
    }
    ctx.stroke(); ctx.restore();
    if (Number.isFinite(maxLim)) {
      const label = Math.abs(maxLim - minLim) < 0.05
        ? `IBE ${maxLim.toFixed(1)} dBc`
        : `IBE ${minLim.toFixed(1)}..${maxLim.toFixed(1)} dBc`;
      ctx.fillStyle = css('--plot-mask'); ctx.textAlign = 'right';
      ctx.fillText(label, w - padR - 4, Math.max(24, yDb(maxLim) - 4));
    }
  }

  function drawRbBars(ctx, rbp, ibeLimits, nRb, padL, stepW, yDb, minDb) {
    const barW = stepW <= 1.2 ? Math.max(0.5, stepW) : Math.max(1.0, stepW - (nRb > 140 ? 0.3 : 0.9));
    const yBot = yDb(minDb);
    const cAlloc = css('--plot-trace');
    const cDanger = css('--danger');
    const cEnv = css('--plot-env');
    for (let i = 0; i < nRb; i++) {
      const v = Number.isFinite(rbp.power_dbc[i]) ? rbp.power_dbc[i] : minDb;
      const isAlloc = Boolean(rbp.allocated && rbp.allocated[i]);
      const lim = ibeLimits[i] ?? -25;
      ctx.fillStyle = isAlloc ? cAlloc : (v > lim ? cDanger : cEnv);
      ctx.globalAlpha = stepW <= 1.2 ? 1.0 : (isAlloc ? 0.88 : 0.68);
      ctx.fillRect(padL + i * stepW, yDb(v), barW, Math.max(1, yBot - yDb(v)));
    }
    ctx.globalAlpha = 1.0;
  }

  function drawRbAxisAndHover(ctx, rbp, ibeLimits, nRb, padL, padT, h, padB, stepW) {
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
        ctx.textAlign = k === 0 ? 'left' : (k === steps ? 'right' : 'center');
        ctx.fillText(`RB${rbIdx}`, padL + (rbIdx + 0.5) * stepW, h - 6);
      }
    }

    if (state.rbHover >= 0 && state.rbHover < nRb) {
      const hi = state.rbHover;
      const hx = padL + (hi + 0.5) * stepW;
      ctx.strokeStyle = css('--ink-3');
      ctx.setLineDash([2, 2]);
      ctx.beginPath();
      ctx.moveTo(hx, padT);
      ctx.lineTo(hx, h - padB);
      ctx.stroke();
      ctx.setLineDash([]);
      const allocTxt = (rbp.allocated && rbp.allocated[hi]) ? t('rb_alloc') : t('rb_unalloc');
      const ccTxt = rbp.cc_split_rb > 0
        ? (hi < rbp.cc_split_rb ? `CC0 RB#${hi} · ` : `CC1 RB#${hi - rbp.cc_split_rb} · `)
        : `RB#${hi} · `;
      const rawV = Number(rbp.power_dbc[hi]);
      const limTxt = ibeLimits[hi] !== null ? ` (IBE ${ibeLimits[hi].toFixed(1)} dBc)` : '';
      $('rb-readout').textContent = `${ccTxt}${allocTxt} · ${Number.isFinite(rawV) ? rawV.toFixed(2) : '--'} dBc${limTxt}`;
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

    ctx.fillStyle = css('--plot-bg');
    ctx.fillRect(0, 0, w, h);
    drawPlotGridDb(ctx, w, padL, padR, yDb, [0, -20, -40, -60]);

    const stepW = pw / Math.max(1, nRb);
    const ibeLimits = computeIbeLimits(rbp, res);
    drawRbBars(ctx, rbp, ibeLimits, nRb, padL, stepW, yDb, minDb);
    drawIbeLimitOverlay(ctx, ibeLimits, padL, padR, w, stepW, yDb);

    if (rbp.cc_split_rb > 0 && rbp.cc_split_rb < nRb) {
      const sx = padL + rbp.cc_split_rb * stepW;
      ctx.save(); ctx.setLineDash([4, 4]); ctx.strokeStyle = css('--plot-seg');
      ctx.beginPath(); ctx.moveTo(sx, padT); ctx.lineTo(sx, h - padB); ctx.stroke(); ctx.restore();
      ctx.fillStyle = css('--plot-seg'); ctx.textAlign = 'center'; ctx.fillText('CC0 | CC1', sx, padT + 10);
    }
    drawRbAxisAndHover(ctx, rbp, ibeLimits, nRb, padL, padT, h, padB, stepW);
  }

  function inferCarrierBwHz(res) {
    const tr = (res && res.traces) || {};
    const segs = Array.isArray(tr.mask_segments) ? tr.mask_segments : [];
    const fc = Number(res && res.center_freq_hz);
    if (Number.isFinite(fc) && segs.length > 0) {
      const cap = segs.find((s) => s.f0 < fc && s.f1 > fc && Math.abs(s.l0 - s.l1) < 1e-3);
      if (cap && cap.f1 > cap.f0) return cap.f1 - cap.f0;
      let loEdge = -Infinity;
      let hiEdge = Infinity;
      for (const s of segs) {
        if (Number.isFinite(s.f1) && s.f1 <= fc && s.f1 > loEdge) loEdge = s.f1;
        if (Number.isFinite(s.f0) && s.f0 >= fc && s.f0 < hiEdge) hiEdge = s.f0;
      }
      if (Number.isFinite(loEdge) && Number.isFinite(hiEdge) && hiEdge > loEdge) {
        return hiEdge - loEdge;
      }
    }
    const rbp = tr.rb_profile;
    if (rbp && rbp.total_rb > 0 && rbp.scs_khz > 0) return (rbp.total_rb * 12 * rbp.scs_khz * 1e3) / 0.92;
    return metricVal(res, 'OBW_HZ') || 20e6;
  }

  function resolveAclrBars(res, adjL, adjU) {
    const tr = res.traces || {};
    const f0 = Number(tr.spectrum_start_hz);
    const df = Number(tr.spectrum_bin_spacing_hz);
    const nBins = Number(tr.spectrum_bins || 0);
    const f1 = f0 + Math.max(0, nBins - 1) * df;
    const fc = Number(res.center_freq_hz || 0);
    const chBw = inferCarrierBwHz(res);
    const spanKnown = nBins > 1 && df > 0 && Number.isFinite(f0) && Number.isFinite(fc);

    const rbp = tr.rb_profile;
    const is2cc = Boolean(rbp && rbp.cc_split_rb > 0) || metricVal(res, 'CC1_POWER_RMS') !== null;
    const adjIntegBw = (!is2cc && rbp && rbp.total_rb > 0 && rbp.scs_khz > 0)
      ? Math.min(chBw, rbp.total_rb * 12 * rbp.scs_khz * 1e3)
      : (is2cc ? 0.94 : 0.90) * chBw;
    const adjNeed = chBw + 0.5 * adjIntegBw;
    const adjNotSentinel = !(adjL === -80 && adjU === -80);
    const adjSpanOk = !spanKnown || (f0 <= fc - adjNeed + df && f1 >= fc + adjNeed - df);
    const adjValid = adjNotSentinel && adjSpanOk;

    // Matches C++ measure_aclr_offset_dbc: WCDMA 3.84 Mcps RRC roll-off alpha=0.22 (1.22x).
    const utraNeed = 0.5 * chBw + 2.5e6 + 0.5 * 1.22 * 3.84e6;
    const uL = metricVal(res, 'ACLR_UTRA1_LOWER_DBC');
    const uU = metricVal(res, 'ACLR_UTRA1_UPPER_DBC');
    const utraNotSentinel = uL !== null && uU !== null && !(uL === -80 && uU === -80);
    const utraSpanOk = !spanKnown || (f0 <= fc - utraNeed + df && f1 >= fc + utraNeed - df);
    const hasUtra = utraNotSentinel && utraSpanOk;

    const adjLim = metricVal(res, 'ACLR_LIMIT_DBC') ?? -30;
    const utraLim = -33.0;
    const mainDbm = metricVal(res, 'POWER_RMS') ?? metricVal(res, 'MASK_REF_PEAK');
    const bars = [];
    if (hasUtra) bars.push({ lbl: 'UTRA-', val: uL, ok: uL <= utraLim, valid: true });
    bars.push({ lbl: 'ADJ-', val: adjL, ok: adjL <= adjLim, valid: adjValid });
    bars.push({ lbl: 'MAIN', val: 0, main: true, sub: mainDbm !== null ? `${mainDbm.toFixed(1)} dBm` : '0 dBc', valid: true });
    bars.push({ lbl: 'ADJ+', val: adjU, ok: adjU <= adjLim, valid: adjValid });
    if (hasUtra) bars.push({ lbl: 'UTRA+', val: uU, ok: uU <= utraLim, valid: true });
    return { bars, adjValid, adjLim };
  }

  function drawAclrBarSlots(ctx, bars, padL, pw, h, yDb, minDb) {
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

  function drawAclrBars() {
    const cv = $('cv-aclr');
    if (!cv) return;
    const res = state.resultObj;
    const adjL = metricVal(res, 'ACP_ADJ1');
    const adjU = metricVal(res, 'ACP_ADJ2');
    if (adjL === null || adjU === null) {
      if ($('aclr-meta-pill')) $('aclr-meta-pill').textContent = '--';
      return A.drawEmptyPlot(cv, t('no_aclr'));
    }

    const { bars, adjValid, adjLim } = resolveAclrBars(res, adjL, adjU);
    if ($('aclr-meta-pill')) {
      const worst = Math.max(adjL, adjU);
      const allOk = bars.every((b) => b.main || !b.valid || b.ok);
      $('aclr-meta-pill').textContent = adjValid ? `${t('aclr_worst')} ${worst.toFixed(1)} dBc` : t('aclr_need_span');
      $('aclr-meta-pill').className = `pill mono ${!allOk ? 'pill-danger' : (adjValid ? 'pill-ok' : 'pill-warn')}`;
    }

    const c = A.prepCanvas(cv);
    if (!c) return;
    const { ctx, w, h } = c;
    const padL = 44, padR = 14, padT = 18, padB = 26;
    const pw = w - padL - padR, ph = h - padT - padB;
    const minDb = -75, maxDb = 6;
    const yDb = (v) => padT + ((maxDb - Math.max(minDb, Math.min(maxDb, v))) / (maxDb - minDb)) * ph;

    ctx.fillStyle = css('--plot-bg');
    ctx.fillRect(0, 0, w, h);
    drawPlotGridDb(ctx, w, padL, padR, yDb, [0, -20, -40, -60]);

    const yLim = yDb(adjLim);
    ctx.save(); ctx.setLineDash([4, 3]); ctx.strokeStyle = css('--plot-mask');
    ctx.beginPath(); ctx.moveTo(padL, yLim); ctx.lineTo(w - padR, yLim); ctx.stroke(); ctx.restore();
    ctx.fillStyle = css('--plot-mask'); ctx.textAlign = 'right';
    const limLabel = Number.isInteger(adjLim) ? adjLim.toFixed(0) : adjLim.toFixed(1);
    ctx.fillText(`${limLabel} dBc`, w - padR - 4, Math.max(padT + 10, yLim - 4));

    drawAclrBarSlots(ctx, bars, padL, pw, h, yDb, minDb);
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
