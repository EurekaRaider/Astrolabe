(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state, $, t, escHtml, toast, fmtFreq } = A;

  function syncRfIndicator() {
    const anyTx = (state.instState && state.instState.vsg && state.instState.vsg.playing) ||
                  (state.info && state.info.any_tx_active);
    const btn = $('btn-estop');
    const dot = $('estop-dot');
    const txt = $('estop-text');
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

  function renderOverview() {
    if (!state.info) return;
    const c = state.info.capabilities;
    const ep = state.info.endpoints;
    const cal = state.info.calibration;
    $('side-ver').textContent = `v${state.info.version}`;
    $('side-hw').textContent = c.model_name;
    $('side-cal').textContent = `v${cal.active_version}`;
    $('side-fix').textContent = cal.active_fixture;
    $('side-tcp').textContent = ep.scpi_tcp_port ? `TCP :${ep.scpi_tcp_port}` : 'TCP OFF';
    $('side-hislip').textContent = ep.hislip_port ? `HiSLIP :${ep.hislip_port}` : 'HiSLIP OFF';

    $('hdr-serial').textContent = c.serial;
    $('hdr-model').textContent = c.model_name;
    $('conn-dot').style.background = 'var(--ok)';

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

    $('ov-std-pills').innerHTML = (state.info.standards || []).map((s) =>
      `<span class="pill ${s.external_plugin ? 'pill-brand' : ''}">${escHtml(s.prefix)}${s.external_plugin ? ' · C-ABI' : ''}</span>`
    ).join('');

    $('ov-cal-label').textContent = `v${cal.active_version} (${cal.staged_points} staged)`;
    $('ov-fix-label').textContent = cal.active_fixture;
    $('ov-ep-label').textContent = `TCP:${ep.scpi_tcp_port || '-'} · Web:${ep.web_port}`;
    $('ov-log-badge').textContent = state.info.logger.enabled ? `ON (${state.info.logger.level})` : 'OFF';
    $('ov-log-badge').style.color = state.info.logger.enabled ? 'var(--ok)' : 'var(--ink-3)';

    const tb = $('stations-tbody');
    if (!state.stations.length) {
      tb.innerHTML = `<tr><td colspan="6" class="empty-state">${escHtml(t('empty_stations'))}</td></tr>`;
    } else {
      tb.innerHTML = state.stations.map((st) => {
        const readout = st.has_result && st.headline_key
          ? `${escHtml(st.headline_key)} ${Number(st.headline_val).toFixed(2)} ${escHtml(st.headline_unit || '')}`
          : '--';
        const verdict = !st.has_result
          ? '<span class="pill">IDLE</span>'
          : `<span class="pill ${st.pass ? 'pill-ok' : 'pill-danger'}">${st.pass ? 'PASS' : 'FAIL'}</span>`;
        return `<tr class="row-click" data-inst="${escHtml(st.name)}" data-std="${escHtml(st.standard)}">
          <td><strong>${escHtml(st.name)}</strong>${st.bound_port ? ` <span class="faint">:${Number(st.bound_port)}</span>` : ''}</td>
          <td class="muted">CH${(st.channels || []).map(Number).join('+')}</td>
          <td><span class="pill">${escHtml(st.standard)}</span></td>
          <td>${escHtml(fmtFreq(st.center_freq_hz))}</td>
          <td class="muted">${readout}</td>
          <td class="text-right">${verdict}</td>
        </tr>`;
      }).join('');
      tb.querySelectorAll('.row-click').forEach((row) => {
        row.addEventListener('click', async () => {
          const id = row.dataset.inst;
          const nextCtx = [...$('ctx-select').options].some((o) => o.value === id) ? id : state.ctx;
          await A.selectContextAndStandard(nextCtx, row.dataset.std || state.std, null);
          A.goView('results');
        });
      });
    }
    syncRfIndicator();
  }

  function updatePerfBadges(renderMs) {
    const totalKb = ((state.lastBytes.spec + state.lastBytes.td + state.lastBytes.cons) / 1024).toFixed(1);
    $('badge-payload').textContent = `Binary: ${totalKb} KB`;
    $('badge-frametime').textContent = `Render: ${renderMs.toFixed(1)} ms`;
  }

  function renderResultPanel() {
    const r = state.resultObj;
    const vp = $('verdict-pill');
    if (!r) {
      vp.textContent = '--';
      vp.className = 'verdict-pill mono pill';
      $('res-mode').textContent = `${state.std}`;
      $('res-submeta').textContent = t('empty_result');
      for (let i = 1; i <= 4; i++) {
        $(`kpi-lbl-${i}`).textContent = '--';
        $(`kpi-val-${i}`).textContent = '--';
        $(`kpi-val-${i}`).style.color = 'var(--ink)';
      }
      $('metrics-tbody').innerHTML = `<tr><td colspan="3" class="empty-state">${escHtml(t('empty_result'))}</td></tr>`;
    } else {
      vp.textContent = r.pass ? 'PASS' : 'FAIL';
      vp.className = `verdict-pill mono ${r.pass ? 'pill-ok' : 'pill-danger'}`;
      $('res-mode').textContent = r.standard || r.standard_prefix;
      const tsStr = r.timestamp_ms ? new Date(r.timestamp_ms).toLocaleTimeString() : '--';
      $('res-submeta').textContent = `${fmtFreq(r.center_freq_hz)} · Cal v${r.calibration_version} · Loss ${Number(r.applied_fixture_loss_db).toFixed(2)} dB · ${tsStr}`;

      const metrics = r.metrics || [];
      for (let i = 0; i < 4; i++) {
        const m = metrics[i];
        const mFin = m && m.value !== null && Number.isFinite(Number(m.value));
        $(`kpi-lbl-${i + 1}`).textContent = m ? m.name : '--';
        $(`kpi-val-${i + 1}`).textContent = mFin ? `${Number(m.value).toFixed(2)} ${m.unit || ''}`.trim() : '--';
        $(`kpi-val-${i + 1}`).style.color = (i === 1 && mFin) ? (r.pass ? 'var(--ok)' : 'var(--danger)') : 'var(--ink)';
      }
      $('metrics-tbody').innerHTML = metrics.map((m) => {
        const vTxt = (m && m.value !== null && Number.isFinite(Number(m.value))) ? Number(m.value).toFixed(4) : '--';
        return `
        <tr>
          <td><strong>${escHtml(m.name)}</strong></td>
          <td class="text-right">${vTxt}</td>
          <td class="faint">${escHtml(m.unit || '')}</td>
        </tr>
      `;
      }).join('');

      const tr = r.traces || {};
      if (state.showingStitchedSpec && state.spec) {
        $('spec-seg-pill').textContent = `${state.spec.segments} Segments (Stitched)`;
      } else {
        $('spec-seg-pill').textContent = tr.spectrum_segments > 1 ? `${tr.spectrum_segments} Segments` : `${tr.spectrum_bins || 0} bins`;
      }
      $('const-perf-pill').textContent = `${(tr.constellation_points || 0).toLocaleString()} pts`;
      $('time-meta-pill').textContent = `${(tr.timedomain_total_samples || 0).toLocaleString()} IQ → ${tr.timedomain_buckets || 0} buckets${tr.is_saturated ? ' · SATURATED!' : ''}`;
      $('time-meta-pill').className = `pill mono ${tr.is_saturated ? 'pill-danger' : 'pill-ok'}`;
    }

    const hbox = $('history-list');
    if (!state.history.length) {
      hbox.innerHTML = `<div class="empty-state">${escHtml(t('empty_history'))}</div>`;
    } else {
      hbox.innerHTML = state.history.map((h) => {
        const ts = h.timestamp_ms ? new Date(h.timestamp_ms).toLocaleTimeString() : '';
        const hid = Number(h.id);
        return `<button type="button" class="history-btn" data-hid="${hid}" data-std="${escHtml(h.standard)}" data-active="${state.historyId === hid}">
          <div class="mono" style="min-width:0;">
            <div class="truncate" style="font-size:12px;"><span class="faint">${escHtml(ts)}</span> · ${escHtml(h.inst_id)} · <strong>${escHtml(h.standard)}</strong></div>
            <div class="truncate muted" style="font-size:11.5px;">${escHtml(h.headline || fmtFreq(h.center_freq_hz))}</div>
          </div>
          <span class="pill mono ${h.pass ? 'pill-ok' : 'pill-danger'}">${h.pass ? 'PASS' : 'FAIL'}</span>
        </button>`;
      }).join('');
      hbox.querySelectorAll('.history-btn').forEach((b) => {
        b.addEventListener('click', async () => {
          const clickedHid = Number(b.dataset.hid);
          const nextHid = state.historyId === clickedHid ? null : clickedHid;
          await A.selectContextAndStandard(state.ctx, b.dataset.std, nextHid);
          A.loadResultsAndTraces();
        });
      });
    }
    if (A.renderCellularSection) A.renderCellularSection();
  }

  function setValIfIdle(id, val) {
    const el = $(id);
    if (el && document.activeElement !== el) el.value = val;
  }

  function renderControlPanel() {
    const s = state.instState;
    if (!s) return;
    if (!state.vsaDirty) {
      setValIfIdle('in-vsa-f', (s.vsa.center_freq_hz / 1e6).toFixed(3));
      setValIfIdle('in-vsa-srate', (s.vsa.sample_rate_hz / 1e6).toFixed(3));
      setValIfIdle('in-vsa-bw', (s.vsa.bandwidth_hz / 1e6).toFixed(3));
      setValIfIdle('in-vsa-refl', s.vsa.ref_level_dbm);
      setValIfIdle('in-vsa-time', (s.vsa.capture_time_s * 1e3).toFixed(3));
      setValIfIdle('in-vsa-count', s.vsa.capture_count);
      setValIfIdle('in-vsa-trig', s.vsa.trigger_source);
      setValIfIdle('in-vsa-trig-lvl', s.vsa.trigger_level_dbm);
      setValIfIdle('in-vsa-loss', s.vsa.path_loss_override_db !== null ? s.vsa.path_loss_override_db : '');
      if ($('in-vsa-gain')) {
        setValIfIdle('in-vsa-gain',
          (s.vsa.hw_gain_override_db !== null && s.vsa.hw_gain_override_db !== undefined)
            ? s.vsa.hw_gain_override_db : '');
      }
      setValIfIdle('in-vsa-ch', (s.vsa.channels || [0]).join(','));
      if (document.activeElement !== $('chk-vsa-stitch')) $('chk-vsa-stitch').checked = s.vsa.stitch_mode !== 'OFF';
      if (document.activeElement !== $('chk-vsa-again')) $('chk-vsa-again').checked = s.vsa.mask_auto_gain !== false;
    }
    $('in-vsa-loss').placeholder = `AUTO (${Number(s.vsa.effective_loss_db).toFixed(2)} dB)`;
    if ($('in-vsa-gain')) {
      const effRxG = (s.vsa.effective_rx_gain_db !== undefined) ? Number(s.vsa.effective_rx_gain_db).toFixed(2) : '--';
      $('in-vsa-gain').placeholder = `AUTO (${effRxG} dB)`;
    }
    const rxBuilder = $('rx-std-builder');
    if (!state.rxParamsDirty && !(rxBuilder && rxBuilder.contains(document.activeElement))) {
      const curStdParams = (s.standard_params && s.standard_params[state.std]) || {};
      setValIfIdle('in-rx-params', Object.entries(curStdParams).map(([k, v]) => `${k}=${v}`).join(';'));
    }
    if (A.renderAllStandardBuilders) A.renderAllStandardBuilders(false);
    updateGuardrailPreview();

    setValIfIdle('in-vsg-f', (s.vsg.center_freq_hz / 1e6).toFixed(3));
    setValIfIdle('in-vsg-p', s.vsg.power_dbm);
    setValIfIdle('in-vsg-rep', s.vsg.repeat_count);
    setValIfIdle('in-vsg-loss', s.vsg.path_loss_override_db !== null ? s.vsg.path_loss_override_db : '');
    $('in-vsg-loss').placeholder = `AUTO (${Number(s.vsg.effective_loss_db).toFixed(2)} dB)`;
    if ($('in-vsg-gain')) {
      setValIfIdle('in-vsg-gain',
        (s.vsg.hw_gain_override_db !== null && s.vsg.hw_gain_override_db !== undefined)
          ? s.vsg.hw_gain_override_db : '');
      const effTxG = (s.vsg.effective_tx_gain_db !== undefined) ? Number(s.vsg.effective_tx_gain_db).toFixed(2) : '--';
      $('in-vsg-gain').placeholder = `AUTO (${effTxG} dB)`;
    }
    setValIfIdle('in-vsg-ch', (s.vsg.channels || [0]).join(','));

    if (s.loaded_waveform) {
      const wf = s.loaded_waveform;
      $('wf-info-line').textContent = `${wf.standard} · SR ${(wf.sample_rate_hz / 1e6).toFixed(2)} MS/s · PAPR ${wf.papr_db.toFixed(1)} dB · Eff Loss ${s.vsg.effective_loss_db.toFixed(2)} dB`;
    } else {
      $('wf-info-line').textContent = `Eff TX Loss: ${s.vsg.effective_loss_db.toFixed(2)} dB · Fixture: ${s.effective_fixture}`;
    }

    const playing = Boolean(s.vsg.playing);
    $('btn-rf-toggle').dataset.on = String(playing);
    $('btn-rf-toggle').setAttribute('aria-checked', String(playing));
    $('rf-toggle-state').textContent = playing ? 'ON' : 'OFF';
    $('rf-toggle-state').style.color = playing ? 'var(--danger)' : 'var(--ink-3)';
    $('vsg-pill').textContent = playing ? 'TX ON' : 'TX OFF';
    $('vsg-pill').className = `pill mono ${playing ? 'pill-danger' : ''}`;
    $('vsg-rf-sub').textContent = playing
      ? `${(s.vsg.center_freq_hz / 1e6).toFixed(2)} MHz · ${s.vsg.power_dbm} dBm`
      : t('vsg_rf_idle');
    $('rf-switch-well').style.borderColor = playing ? 'color-mix(in srgb, var(--danger) 48%, transparent)' : 'var(--hairline)';
  }

  function updateGuardrailPreview() {
    if (!state.info) return;
    const caps = state.info.capabilities;
    const bar = $('guard-bar'), txt = $('guard-txt');
    const gainRaw = ($('in-vsa-gain') && $('in-vsa-gain').value.trim()) || '';
    if (gainRaw !== '') {
      const g = parseFloat(gainRaw);
      const minG = Number(caps.rx_min_gain_db ?? 0);
      const maxG = Number(caps.rx_max_gain_db ?? 60);
      if (isNaN(g) || g < minG || g > maxG) {
        txt.textContent = `OUT OF RANGE (${minG}..${maxG} dB)`;
        txt.style.color = 'var(--danger)'; bar.style.background = 'var(--danger)'; bar.style.width = '100%';
      } else {
        const pct = Math.max(10, Math.min(94, ((g - minG) / Math.max(1, maxG - minG)) * 100));
        txt.textContent = `MANUAL GAIN ${g.toFixed(1)} dB (${minG}..${maxG} dB)`;
        txt.style.color = 'var(--ok)'; bar.style.background = 'var(--brand)'; bar.style.width = `${pct.toFixed(0)}%`;
      }
      return;
    }
    const refl = parseFloat($('in-vsa-refl').value);
    if (isNaN(refl)) return;
    const maxRStr = `${caps.rx_max_ref_level_dbm >= 0 ? '+' : ''}${caps.rx_max_ref_level_dbm}`;
    if (refl > caps.rx_max_ref_level_dbm) {
      txt.textContent = `OVERLOAD (> ${maxRStr} dBm)`;
      txt.style.color = 'var(--danger)'; bar.style.background = 'var(--danger)'; bar.style.width = '96%';
    } else if (refl < caps.rx_min_ref_level_dbm) {
      txt.textContent = `UNDERLOAD (< ${caps.rx_min_ref_level_dbm} dBm)`;
      txt.style.color = 'var(--warn)'; bar.style.background = 'var(--warn)'; bar.style.width = '18%';
    } else {
      const pct = Math.max(12, Math.min(92, ((refl - caps.rx_min_ref_level_dbm) /
        Math.max(1, caps.rx_max_ref_level_dbm - caps.rx_min_ref_level_dbm)) * 100));
      txt.textContent = `SAFE (${caps.rx_min_ref_level_dbm}..${maxRStr} dBm)`;
      txt.style.color = 'var(--ok)'; bar.style.background = 'var(--ok)'; bar.style.width = `${pct.toFixed(0)}%`;
    }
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

    if (!state.calStatus) return;
    $('cal-staged-n').textContent = String(state.calStatus.staged_points || 0);
    if (!$('cal-rep').dataset.hasReport) {
      $('cal-rep').textContent = `${state.calStatus.summary || ''} — ${t('cal_wait')}`;
    }

    const box = $('cal-ver-list');
    const recs = state.calStatus.records || [];
    if (!recs.length) {
      box.innerHTML = `<div class="empty-state">${escHtml(t('empty_cal'))}</div>`;
      return;
    }
    box.innerHTML = recs.map((r) => `
      <div style="padding:11px 18px;display:flex;align-items:center;justify-content:space-between;gap:10px;background:${r.is_active ? 'var(--subtle)' : 'transparent'};">
        <div style="min-width:0;">
          <div class="mono" style="font-size:12.5px;font-weight:600;display:flex;align-items:center;gap:6px;">
            <span>v${Number(r.version)}</span>
            ${r.is_active ? '<span class="pill pill-ok">ACTIVE</span>' : ''}
            <span class="faint" style="font-weight:400;">${escHtml(r.model_type)}</span>
          </div>
          <div class="faint truncate" style="font-size:11.5px;margin-top:2px;">${escHtml(r.created_utc)}</div>
        </div>
        ${r.is_active ? '' : `<button type="button" data-actv="${Number(r.version)}" class="ctrl-write btn btn-secondary btn-sm">${escHtml(t('btn_activate'))}</button>`}
      </div>
    `).join('');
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

  function renderFixtureTable() {
    const fd = state.fixtureData;
    const sel = $('sel-fix');
    const opts = fd.fixtures || ['DEFAULT'];
    const fHtml = opts.map((f) => `<option value="${escHtml(f)}">${escHtml(f)}${f === fd.active_fixture ? ' ★' : ''}</option>`).join('');
    if (A.updateSelectSafely) A.updateSelectSafely(sel, fHtml, fd.selected_fixture || 'DEFAULT');

    const tb = $('loss-tbody');
    state.lossDraft.sort((a, b) => a.freq_hz - b.freq_hz);
    if (!state.lossDraft.length) {
      tb.innerHTML = `<tr><td colspan="3" class="empty-state">${escHtml(t('empty_loss'))}</td></tr>`;
    } else {
      tb.innerHTML = state.lossDraft.map((p, i) => `
        <tr>
          <td>${(p.freq_hz / 1e6).toFixed(2)}</td>
          <td>${Number(p.loss_db).toFixed(2)}</td>
          <td class="text-right"><button type="button" data-dl="${i}" class="ctrl-write btn btn-ghost btn-sm danger" style="height:22px;padding:0 6px;">${escHtml(t('btn_delete'))}</button></td>
        </tr>
      `).join('');
      tb.querySelectorAll('[data-dl]').forEach((b) => {
        b.disabled = !state.unlocked;
        b.addEventListener('click', () => {
          state.lossDraft.splice(Number(b.dataset.dl), 1);
          state.lossDraftDirty = true;
          renderFixtureTable();
          A.drawLossCurve();
        });
      });
    }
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
    const box = $('err-list');
    if (!errs.length) {
      box.innerHTML = `<div class="ok">${escHtml(t('empty_err'))}</div>`;
    } else {
      box.innerHTML = errs.map((e) => `<div class="well" style="padding:8px 10px;">${escHtml(e)}</div>`).join('');
    }
  }

  function renderScpiLog() {
    const box = $('scpi-out');
    box.innerHTML = state.scpiLog.map((l) => `
      <div class="scpi-line">
        <span style="color:${l.dir === 'tx' ? 'var(--brand)' : 'var(--ok)'};flex-shrink:0;">${l.dir === 'tx' ? `[${escHtml(l.ctx)}] &gt;` : '&lt;'}</span>
        <span style="color:${l.dir === 'tx' ? 'var(--ink)' : 'var(--ink-2)'};">${escHtml(l.txt)}</span>
      </div>
    `).join('');
    box.scrollTop = box.scrollHeight;
  }


  Object.assign(A, {
    syncRfIndicator, renderOverview, updatePerfBadges, renderResultPanel, renderControlPanel, updateGuardrailPreview, renderCalPanel, renderFixtureTable, renderDiagnostics, renderScpiLog
  });
})();
