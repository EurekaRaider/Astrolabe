(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const {
    state, $, t, escHtml, toast, LTE_BWS, NR_FR1_GRIDS, LTE_UL_PRESETS, LTE_DL_PRESETS, NR_UL_PRESETS, NR_DL_PRESETS,
    parseKvString, serializeKvMap, lteMaxRb, nrGridInfo, lteMcsToMod, nrMcsToMod, lteModToMcs, nrModToMcs, stdPlaceholder,
    val1cc, is2ccMode, stripCcPrefixes, canonicalize1ccKeys, isPrachCh, isDlConfig, isDlForPrefix, presetField,
    materialize2ccPresetGrids, expandPresetFields, recommendedVsaSettings, largest235SmoothLe, snapUlSmoothRbs,
    clearRxDlFields, nrValidPrachFormats, clampNrSubchannelRb, applyNrGridResize
  } = A;

  const renderDlNoteHtml = (showDlNote) => showDlNote ? `<div class="warn" style="font-size:11.5px;">${escHtml(t('sb_dl_tx_only'))}</div>` : '';
  const normUiCh = (ch) => isPrachCh(ch) ? 'PRACH' : (ch === 'ULSCH' ? 'PUSCH' : ch);
  const renderNum = (key, label, val, min, max, step = 1) =>
    `<div class="field-group"><label class="field-label">${escHtml(label)}</label><input type="number" data-bkey="${escHtml(key)}" value="${escHtml(val)}" min="${min}" max="${max}" step="${step}" class="ctrl-write field field-sm mono" /></div>`;

  function renderSelect(key, label, val, options) {
    const optsHtml = options.map(([v, txt]) =>
      `<option value="${escHtml(v)}" ${String(v).toUpperCase() === String(val).toUpperCase() ? 'selected' : ''}>${escHtml(txt)}</option>`
    ).join('');
    return `<div class="field-group"><label class="field-label">${escHtml(label)}</label><select data-bkey="${escHtml(key)}" class="ctrl-write field field-sm mono">${optsHtml}</select></div>`;
  }

  function buildLte2ccHtml(head, pm) {
    const bwOpts = LTE_BWS.map((b) => [b.bw, `${b.bw} MHz (${b.nrb} RB)`]);
    const modOpts = [['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']];
    const rows = [0, 1].map((c) => {
      const pfx = `cc${c}.`;
      const bw = pm[`${pfx}bw`] || pm.bw || presetField('LTE', pm, pfx, 'bw') || '20';
      const maxRb = lteMaxRb(bw);
      const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(pm[`${pfx}rb_start`] ?? pm.rb_start ?? '0', 10) || 0));
      const rem = Math.max(1, maxRb - rb0);
      const rbN = Math.max(1, Math.min(rem, parseInt(pm[`${pfx}rb_num`] ?? pm.rb_num ?? pm[`${pfx}rb_len`] ?? pm.rb_len ?? presetField('LTE', pm, pfx, 'rb_num') ?? String(rem), 10) || rem));
      const mcs = pm[`${pfx}mcs`] ?? pm.mcs;
      const mod = pm[`${pfx}mod`] || pm.mod || (mcs !== undefined && mcs !== '' ? lteMcsToMod(mcs, isDlForPrefix(pm, pfx) ? 'DL' : 'UL') : presetField('LTE', pm, pfx, 'mod')) || '64QAM';
      return `<div class="ca-cc-box"><span class="pill mono">CC${c}</span><div class="grid-form-4" style="flex:1;">` +
        renderSelect(`${pfx}bw`, t('sb_bw'), bw, bwOpts) + renderSelect(`${pfx}mod`, t('sb_mod'), mod, modOpts) +
        renderNum(`${pfx}rb_start`, t('sb_rb0'), rb0, 0, maxRb - 1) +
        renderNum(`${pfx}rb_num`, `${t('sb_rblen')} (≤${rem})`, rbN, 1, rem) +
        `</div></div>`;
    }).join('');
    return head + rows + renderDlNoteHtml(isDlConfig(pm));
  }

  function buildLtePucchHtml(head, base, pm, rb0, maxRb, rem) {
    const pfmt = String(val1cc(pm, 'pucch_fmt', '1A')).toUpperCase();
    const isF1 = ['1', '1A', '1B'].includes(pfmt), isF2 = ['2', '2A', '2B'].includes(pfmt);
    const fmtOpts = [
      ['1', 'Fmt 1 (1b)'], ['1A', 'Fmt 1a (1b)'], ['1B', 'Fmt 1b (2b)'], ['2', 'Fmt 2'], ['2A', 'Fmt 2a'],
      ['2B', 'Fmt 2b'], ['3', 'Fmt 3'], ['4', 'Fmt 4 (1-4 RB)'], ['5', 'Fmt 5']
    ];
    if (isF1) return head + `<div class="grid-form-4">` + base + renderSelect('pucch_fmt', t('sb_pucch_fmt'), pfmt, fmtOpts) + renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) + `</div>`;
    const minU = (isF2 || pfmt === '3') ? 1 : 12, maxU = isF2 ? 13 : (pfmt === '3' ? 22 : 64);
    const uVal = Math.max(minU, Math.min(maxU, parseInt(val1cc(pm, 'uci_bits', String(isF2 ? 4 : 16)), 10) || minU));
    if (pfmt === '4') {
      const maxF4Rb = Math.min(4, rem), rb4 = Math.max(1, Math.min(maxF4Rb, parseInt(val1cc(pm, 'rb_num', val1cc(pm, 'rb_len', '2')), 10) || 1));
      return head + `<div class="grid-form-3">` + base + renderSelect('pucch_fmt', t('sb_pucch_fmt'), pfmt, fmtOpts) +
        `</div><div class="grid-form-3">` + renderNum('uci_bits', `${t('sb_uci_bits')} (${minU}..${maxU})`, uVal, minU, maxU) +
        renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) + renderNum('rb_num', `${t('sb_rblen')} (1..${maxF4Rb})`, rb4, 1, maxF4Rb) + `</div>`;
    }
    return head + `<div class="grid-form-5">` + base + renderSelect('pucch_fmt', t('sb_pucch_fmt'), pfmt, fmtOpts) +
      renderNum('uci_bits', `${t('sb_uci_bits')} (${minU}..${maxU})`, uVal, minU, maxU) + renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) + `</div>`;
  }

  function buildLteFieldsHtml(rawPm, isTx) {
    const pm = expandPresetFields('LTE', rawPm);
    const is2cc = ['2CC', 'ON', '2', '1', 'TRUE'].includes(String(pm.ca || '').toUpperCase());
    const presets = (isTx ? [...LTE_UL_PRESETS, ...LTE_DL_PRESETS] : LTE_UL_PRESETS)
      .map((p) => [p[0], p[1] || t('sb_custom')]);
    const head = `<div class="grid-form-3">` +
      renderSelect('ca', t('sb_ca'), is2cc ? '2CC' : '1CC', [['1CC', t('sb_1cc')], ['2CC', t('sb_2cc')]]) +
      renderSelect('duplex', t('sb_duplex'), val1cc(pm, 'duplex', 'FDD'), [['FDD', 'FDD'], ['TDD', 'TDD']]) +
      (is2cc
        ? (isTx ? renderSelect('dir', t('sb_dir'), isDlConfig(pm) ? 'DL' : 'UL', [['UL', 'UL (UE→BS)'], ['DL', 'DL (BS→UE)']]) : `<div></div>`)
        : renderSelect('preset', t('sb_preset'), val1cc(pm, 'preset', 'NONE'), presets)) +
      `</div>`;
    if (is2cc) return buildLte2ccHtml(head, pm);

    const dl = isDlConfig(pm);
    const dir = isTx && dl ? 'DL' : 'UL';
    const ch = dir === 'DL' ? 'PDSCH' : String(val1cc(pm, 'ch', 'PUSCH')).toUpperCase();
    const bw = val1cc(pm, 'bw', '20');
    const maxRb = lteMaxRb(bw);
    const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(val1cc(pm, 'rb_start', '0'), 10) || 0));
    const rem = Math.max(1, maxRb - rb0);
    const chOpts = isTx
      ? [['PUSCH', 'UL PUSCH'], ['PUCCH', 'UL PUCCH'], ['PRACH', 'UL PRACH'], ['SRS', 'UL SRS'], ['PDSCH', 'DL PDSCH/RMC']]
      : [['PUSCH', 'UL PUSCH'], ['PUCCH', 'UL PUCCH'], ['PRACH', 'UL PRACH'], ['SRS', 'UL SRS']];
    const base = renderSelect('ch', t('sb_ch'), normUiCh(ch), chOpts) +
      renderSelect('bw', t('sb_bw'), bw, LTE_BWS.map((b) => [b.bw, `${b.bw} MHz (${b.nrb} RB)`]));

    if (ch === 'PUCCH') return buildLtePucchHtml(head, base, pm, rb0, maxRb, rem);
    if (isPrachCh(ch)) {
      return head + `<div class="grid-form-4">` + base +
        renderSelect('prach_fmt', t('sb_prach_fmt'), val1cc(pm, 'prach_fmt', '0'),
          [['0', 'Fmt 0 (839)'], ['1', 'Fmt 1'], ['2', 'Fmt 2'], ['3', 'Fmt 3'], ['4', 'Fmt 4 (139)']]) +
        renderNum('prach_idx', t('sb_prach_idx'), val1cc(pm, 'prach_idx', '3'), 0, 63) + `</div>`;
    }
    const rbN = Math.max(1, Math.min(rem, parseInt(val1cc(pm, 'rb_num', val1cc(pm, 'rb_len', String(rem))), 10) || rem));
    if (ch === 'SRS') {
      return head + `<div class="grid-form-4">` + base +
        renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) +
        renderNum('rb_num', `${t('sb_rblen')} (≤${rem})`, rbN, 1, rem) + `</div>`;
    }
    const mcs1 = val1cc(pm, 'mcs', ''), mod1 = val1cc(pm, 'mod', mcs1 !== '' ? lteMcsToMod(mcs1, dir) : '64QAM');
    return head + `<div class="grid-form-3">` + base +
      renderSelect('mod', t('sb_mod'), mod1, [['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']]) +
      `</div><div class="grid-form-3">` +
      renderNum('mcs', `${t('sb_mcs')} (0..28)`, val1cc(pm, 'mcs', '21'), 0, 28) +
      renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) +
      renderNum('rb_num', `${t('sb_rblen')} (≤${rem})`, rbN, 1, rem) + `</div>` + renderDlNoteHtml(dl);
  }

  function buildNr2ccHtml(head, pm) {
    const scsOpts = [['15', '15 kHz'], ['30', '30 kHz'], ['60', '60 kHz']];
    const modOpts = [['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']];
    const rows = [0, 1].map((c) => {
      const pfx = `cc${c}.`;
      const scs = pm[`${pfx}scs`] || pm.scs || presetField('NR5G', pm, pfx, 'scs') || '30';
      const gList = NR_FR1_GRIDS[scs] || NR_FR1_GRIDS['30'];
      const g = nrGridInfo(pm[`${pfx}bw`] || pm.bw || presetField('NR5G', pm, pfx, 'bw') || 20, scs);
      const rb0 = Math.max(0, Math.min(g[1] - 1, parseInt(pm[`${pfx}rb_start`] ?? pm.rb_start ?? '0', 10) || 0));
      const rem = Math.max(1, g[1] - rb0);
      const ccDl = isDlForPrefix(pm, pfx), mcs = pm[`${pfx}mcs`] ?? pm.mcs;
      const mod = pm[`${pfx}mod`] || pm.mod || (mcs !== undefined && mcs !== '' ? nrMcsToMod(mcs) : presetField('NR5G', pm, pfx, 'mod')) || '64QAM';
      const defRb = (!ccDl && A.isNrDftsOfdm(pm, pfx)) ? largest235SmoothLe(rem) : rem;
      const rbN = Math.max(1, Math.min(rem, parseInt(pm[`${pfx}rb_num`] ?? pm.rb_num ?? pm[`${pfx}rb_len`] ?? pm.rb_len ?? String(defRb), 10) || defRb));
      return `<div class="ca-cc-box"><span class="pill mono">CC${c}</span><div class="grid-form-5" style="flex:1;">` +
        renderSelect(`${pfx}scs`, t('sb_scs'), scs, scsOpts) +
        renderSelect(`${pfx}bw`, t('sb_bw'), String(g[0]), gList.map((r) => [String(r[0]), `${r[0]}M (${r[1]}RB)`])) +
        renderSelect(`${pfx}mod`, t('sb_mod'), mod, ccDl ? modOpts : [['PI2BPSK', 'π/2-BPSK'], ...modOpts]) +
        renderNum(`${pfx}rb_start`, t('sb_rb0'), rb0, 0, g[1] - 1) +
        renderNum(`${pfx}rb_num`, `${t('sb_rblen')}(≤${rem})`, rbN, 1, rem) +
        `</div></div>`;
    }).join('');
    return head + rows + renderDlNoteHtml(isDlConfig(pm));
  }

  function buildNrSubchannelHtml(head, row1, ch, pm, rb0, maxRb, rem) {
    if (ch === 'PUCCH') {
      const pf = parseInt(val1cc(pm, 'pucch_fmt', '2'), 10) || 0;
      const minU = pf <= 1 ? 1 : 4, maxU = pf <= 1 ? 2 : 64;
      const uVal = Math.max(minU, Math.min(maxU, parseInt(val1cc(pm, 'uci_bits', pf <= 1 ? '2' : '16'), 10) || minU));
      const maxPucchRb = (pf === 2 || pf === 3) ? Math.min(16, rem) : 1;
      const pRb = Math.max(1, Math.min(maxPucchRb, parseInt(val1cc(pm, 'rb_num', val1cc(pm, 'rb_len', (pf === 2 || pf === 3) ? '4' : '1')), 10) || 1));
      return head + row1 + `<div class="grid-form-4">` +
        renderSelect('pucch_fmt', t('sb_pucch_fmt'), String(pf),
          [['0', 'Fmt 0 (1-2b)'], ['1', 'Fmt 1 (1-2b)'], ['2', 'Fmt 2 (Polar)'], ['3', 'Fmt 3 (Polar)'], ['4', 'Fmt 4 (Polar)']]) +
        renderNum('uci_bits', `${t('sb_uci_bits')} (${minU}..${maxU})`, uVal, minU, maxU) +
        renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) +
        renderNum('rb_num', `${t('sb_rblen')} (≤${maxPucchRb})`, pRb, 1, maxPucchRb) + `</div>`;
    }
    if (isPrachCh(ch)) {
      const pFmts = nrValidPrachFormats(val1cc(pm, 'scs', '30'), maxRb);
      const curFmt = String(val1cc(pm, 'prach_fmt', pFmts.includes('A1') ? 'A1' : (pFmts[0] || '0'))).toUpperCase();
      const selFmt = pFmts.includes(curFmt) ? curFmt : (pFmts[0] || '0');
      return head + row1 + `<div class="grid-form-2">` +
        renderSelect('prach_fmt', t('sb_prach_fmt'), selFmt, pFmts.map((f) => [f, `Format ${f}`])) +
        renderNum('prach_idx', t('sb_prach_idx'), val1cc(pm, 'prach_idx', '23'), 0, 63) + `</div>`;
    }
    const maxSrsRb = Math.max(4, Math.floor(rem / 4) * 4);
    const rawSrs = parseInt(val1cc(pm, 'rb_num', val1cc(pm, 'rb_len', String(maxSrsRb))), 10) || maxSrsRb;
    const srsRb = Math.max(4, Math.min(maxSrsRb, Math.floor(rawSrs / 4) * 4));
    return head + row1 + `<div class="grid-form-3">` +
      renderSelect('srs_comb', t('sb_srs_comb'), val1cc(pm, 'srs_comb', '2'), [['2', 'Comb-2'], ['4', 'Comb-4']]) +
      renderNum('rb_start', t('sb_rb0'), rb0, 0, Math.max(0, maxRb - 4)) +
      renderNum('rb_num', `${t('sb_rblen')} (4..${maxSrsRb})`, srsRb, 4, maxSrsRb, 4) + `</div>`;
  }

  function buildNrFieldsHtml(rawPm, isTx) {
    const pm = expandPresetFields('NR5G', rawPm);
    const is2cc = ['2CC', 'ON', '2', '1', 'TRUE'].includes(String(pm.ca || '').toUpperCase());
    const presets = (isTx ? [...NR_UL_PRESETS, ...NR_DL_PRESETS] : NR_UL_PRESETS)
      .map((p) => [p[0], p[1] || t('sb_custom')]);
    const head = `<div class="grid-form-3">` +
      renderSelect('ca', t('sb_ca'), is2cc ? '2CC' : '1CC', [['1CC', t('sb_1cc')], ['2CC', t('sb_2cc')]]) +
      renderSelect('duplex', t('sb_duplex'), val1cc(pm, 'duplex', 'TDD'), [['TDD', 'TDD'], ['FDD', 'FDD']]) +
      (is2cc
        ? (isTx ? renderSelect('dir', t('sb_dir'), isDlConfig(pm) ? 'DL' : 'UL', [['UL', 'UL (UE→gNB)'], ['DL', 'DL (gNB→UE)']]) : `<div></div>`)
        : renderSelect('preset', t('sb_preset'), val1cc(pm, 'preset', 'NONE'), presets)) +
      `</div>`;
    if (is2cc) return buildNr2ccHtml(head, pm);

    const dl = isDlConfig(pm);
    const dir = isTx && dl ? 'DL' : 'UL';
    const ch = dir === 'DL' ? 'PDSCH' : String(val1cc(pm, 'ch', 'PUSCH')).toUpperCase();
    const scs = val1cc(pm, 'scs', '30');
    const gList = NR_FR1_GRIDS[scs] || NR_FR1_GRIDS['30'];
    const g = nrGridInfo(val1cc(pm, 'bw', 20), scs);
    const maxRb = g[1];
    const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(val1cc(pm, 'rb_start', '0'), 10) || 0));
    const rem = Math.max(1, maxRb - rb0);
    const chOpts = isTx
      ? [['PUSCH', 'UL PUSCH'], ['PUCCH', 'UL PUCCH'], ['PRACH', 'UL PRACH'], ['SRS', 'UL SRS'], ['PDSCH', 'DL PDSCH/TM']]
      : [['PUSCH', 'UL PUSCH'], ['PUCCH', 'UL PUCCH'], ['PRACH', 'UL PRACH'], ['SRS', 'UL SRS']];
    const row1 = `<div class="grid-form-3">` +
      renderSelect('ch', t('sb_ch'), normUiCh(ch), chOpts) +
      renderSelect('scs', t('sb_scs'), scs, [['15', '15 kHz (μ=0)'], ['30', '30 kHz (μ=1)'], ['60', '60 kHz (μ=2)']]) +
      renderSelect('bw', t('sb_bw'), String(g[0]), gList.map((r) => [String(r[0]), `${r[0]} MHz (${r[1]} RB)`])) +
      `</div>`;

    if (ch === 'PUCCH' || isPrachCh(ch) || ch === 'SRS') {
      return buildNrSubchannelHtml(head, row1, ch, pm, rb0, maxRb, rem);
    }
    const isDfts = dir !== 'DL' && A.isNrDftsOfdm(pm), defRb = isDfts ? largest235SmoothLe(rem) : rem;
    const modOpts = dir === 'DL'
      ? [['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']]
      : [['PI2BPSK', 'π/2-BPSK'], ['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']];
    const rbN = Math.max(1, Math.min(rem, parseInt(val1cc(pm, 'rb_num', val1cc(pm, 'rb_len', String(defRb))), 10) || defRb));
    const mcs1 = val1cc(pm, 'mcs', ''), mod1 = val1cc(pm, 'mod', mcs1 !== '' ? nrMcsToMod(mcs1) : '64QAM');
    return head + row1 + `<div class="${dir === 'DL' ? 'grid-form-4' : 'grid-form-5'}">` +
      (dir === 'DL' ? '' : renderSelect('tp', t('sb_wf'), isDfts ? '1' : '0', [['0', 'CP-OFDM'], ['1', 'DFT-s-OFDM']])) +
      renderSelect('mod', t('sb_mod'), mod1, modOpts) +
      renderNum('mcs', `${t('sb_mcs')} (0..27)`, val1cc(pm, 'mcs', '17'), 0, 27) +
      renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) +
      renderNum('rb_num', `${t('sb_rblen')} (≤${rem})`, rbN, 1, rem) + `</div>` + renderDlNoteHtml(dl);
  }

  const stripSubchannelKeys = (obj) => {
    ['pucch_fmt', 'uci_bits', 'prach_fmt', 'prach_idx', 'prach_root', 'prach_ncs', 'prach_rb_offset',
      'srs_comb', 'srs_comb_off', 'srs_symbols', 'mux_uci', 'waveform'].forEach((k) => { delete obj[k]; delete obj[`cc0.${k}`]; });
  };

  function applyPresetOrCaChange(u, next, key, val, isTx) {
    if (key === 'preset') {
      stripCcPrefixes(next);
      if (val !== 'NONE') stripSubchannelKeys(next);
      next.preset = val;
      const list = u === 'LTE' ? [...LTE_UL_PRESETS, ...LTE_DL_PRESETS] : [...NR_UL_PRESETS, ...NR_DL_PRESETS];
      const hit = list.find((p) => p[0] === val);
      if (hit && hit[2]) { Object.assign(next, hit[2]); if (hit[2].dir === 'DL') delete next.tp; if (hit[2].tp === '1' && String(next.dmrs_type || '') === '2') delete next.dmrs_type; }
      return next;
    }
    const was2cc = is2ccMode(next), wasDl = isTx && isDlConfig(next);
    if (val === '1CC') {
      if (was2cc) {
        Object.keys(next).forEach((k) => { if (/^cc0\./i.test(k) && next[k] !== '') next[k.slice(4)] = next[k]; });
        stripCcPrefixes(next);
      } else { canonicalize1ccKeys(next); }
      if (next.rb_num === undefined && next.rb_len !== undefined) next.rb_num = next.rb_len;
      delete next.rb_len; next.ca = '1CC';
      if (next.preset && next.preset !== 'NONE') Object.assign(next, expandPresetFields(u, next));
      const isDl1 = isTx && isDlConfig(next);
      if (isDl1) {
        next.dir = 'DL'; next.ch = 'PDSCH'; delete next.tp; delete next.waveform;
        if (isPi2Bpsk(next.mod)) { next.mod = 'QPSK'; next.mcs = nrModToMcs('QPSK'); }
      } else {
        delete next.dir;
        if (A.isDlCh(String(next.ch || '').trim().toUpperCase())) next.ch = 'PUSCH';
        if (A.isDlPreset(String(next.preset || '').trim().toUpperCase())) next.preset = 'NONE';
      }
      const chU = String(next.ch || 'PUSCH').trim().toUpperCase();
      if (u === 'NR5G') {
        const g = nrGridInfo(next.bw || 20, next.scs || '30'); next.bw = String(g[0]);
        if (next.prach_rb_offset !== undefined && (parseInt(next.prach_rb_offset, 10) || 0) >= g[1]) delete next.prach_rb_offset;
        if (isPrachCh(chU)) { delete next.rb_start; delete next.rb_num; } else clampNrSubchannelRb(next, g[1], isDl1);
        snapUlSmoothRbs(u, next);
      } else {
        const maxRb = lteMaxRb(next.bw || '20');
        if (next.prach_rb_offset !== undefined && (parseInt(next.prach_rb_offset, 10) || 0) > Math.max(0, maxRb - 6)) delete next.prach_rb_offset;
        const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(next.rb_start || '0', 10) || 0));
        if (next.rb_start !== undefined) next.rb_start = String(rb0);
        if (next.rb_num !== undefined) next.rb_num = String(Math.max(1, Math.min(maxRb - rb0, parseInt(next.rb_num, 10) || 1)));
        snapUlSmoothRbs(u, next);
      }
      return next;
    }
    const duplex = val1cc(next, 'duplex', '');
    Object.keys(next).forEach((k) => delete next[k]);
    next.ca = '2CC'; if (duplex) next.duplex = duplex; if (wasDl) next.dir = 'DL';
    Object.assign(next, u === 'LTE'
      ? { 'cc0.bw': '20', 'cc0.mod': '64QAM', 'cc1.bw': '20', 'cc1.mod': '64QAM' }
      : { 'cc0.scs': '30', 'cc0.bw': '100', 'cc0.mod': '64QAM', 'cc1.scs': '30', 'cc1.bw': '100', 'cc1.mod': '64QAM' });
    return next;
  }

  const isPi2Bpsk = (m) => String(m || '').toUpperCase().replace(/[^A-Z0-9]/g, '') === 'PI2BPSK';
  const needLteSmoothRb = (u, next, pfx) =>
    u === 'LTE' && !isDlForPrefix(next, pfx) && (Boolean(pfx) || A.isPuschCh(String(val1cc(next, 'ch', 'PUSCH')).trim().toUpperCase()));

  function applyChannelChange(u, next, val, isTx) {
    stripSubchannelKeys(next);
    const chU = String(val || 'PUSCH').toUpperCase();
    const chMaxRb = u === 'LTE'
      ? lteMaxRb(next.bw || '20')
      : nrGridInfo(next.bw || 20, next.scs || '30')[1];
    if (isTx && chU === 'PDSCH') {
      next.dir = 'DL'; next.ch = 'PDSCH'; delete next.tp;
      if (isPi2Bpsk(next.mod)) { next.mod = 'QPSK'; next.mcs = nrModToMcs('QPSK'); }
      next.rb_start = '0'; next.rb_num = String(chMaxRb);
    } else {
      if (isTx) next.dir = 'UL'; else delete next.dir;
      next.ch = chU;
      if (chU === 'PUCCH') {
        next.rb_start = '0';
        if (u === 'NR5G') { next.pucch_fmt = '2'; next.rb_num = '4'; next.uci_bits = '16'; }
        else { next.pucch_fmt = '1A'; next.rb_num = '1'; }
      } else if (chU === 'PRACH') {
        delete next.rb_start; delete next.rb_num;
        if (u === 'NR5G') {
          const valid = nrValidPrachFormats(next.scs || '30', chMaxRb);
          if (valid.length) next.prach_fmt = valid.includes('A1') ? 'A1' : valid[0];
        }
      } else if (chU === 'SRS' && u === 'NR5G') {
        next.rb_start = '0'; next.rb_num = String(Math.max(4, Math.floor(chMaxRb / 4) * 4));
      } else {
        const smooth = (u === 'NR5G' && A.isNrDftsOfdm(next)) || needLteSmoothRb(u, next, '');
        if (u === 'NR5G' && A.isNrDftsOfdm(next) && String(next.dmrs_type || '') === '2') delete next.dmrs_type;
        next.rb_start = '0'; next.rb_num = String(smooth ? largest235SmoothLe(chMaxRb) : chMaxRb);
      }
    }
    if (next.preset && next.preset !== 'NONE') next.preset = 'NONE';
    return next;
  }

  const FIELD_MUTATORS = {
    dir: (u, next, _k, val) => {
      const is2cc = is2ccMode(next), toDl = String(val).toUpperCase() === 'DL';
      if (is2cc) { materialize2ccPresetGrids(u, next, toDl ? 'UL' : 'DL'); delete next['cc0.dir']; delete next['cc1.dir']; }
      if (toDl) {
        ['tp', 'cc0.tp', 'cc1.tp', 'waveform', 'cc0.waveform', 'cc1.waveform'].forEach((k) => delete next[k]);
        ['', 'cc0.', 'cc1.'].forEach((p) => { if (isPi2Bpsk(next[`${p}mod`])) { next[`${p}mod`] = 'QPSK'; next[`${p}mcs`] = nrModToMcs('QPSK'); } });
        ['preset', 'cc0.preset', 'cc1.preset'].forEach((k) => { if (next[k] && !A.isDlPreset(String(next[k]).trim().toUpperCase())) delete next[k]; });
      } else {
        ['ch', 'cc0.ch', 'cc1.ch'].forEach((k) => { if (A.isDlCh(String(next[k] || '').trim().toUpperCase())) delete next[k]; });
        ['preset', 'cc0.preset', 'cc1.preset'].forEach((k) => { if (A.isDlPreset(String(next[k] || '').trim().toUpperCase())) delete next[k]; });
        A.snapUlSmoothRbs(u, next);
      }
    },
    bw: (u, next, _key, _val, pfx, maxRb) => {
      if (u === 'LTE') {
        const chU = String(next.ch || '').toUpperCase();
        delete next[`${pfx}prach_rb_offset`];
        if (pfx && next.prach_rb_offset !== undefined && (parseInt(next.prach_rb_offset, 10) || 0) > Math.max(0, maxRb - 6)) delete next.prach_rb_offset;
        if (!pfx && isPrachCh(chU)) { delete next.rb_start; delete next.rb_num; return; }
        next[`${pfx}rb_start`] = '0';
        next[`${pfx}rb_num`] = (!pfx && chU === 'PUCCH')
          ? (String(next.pucch_fmt || '').toUpperCase() === '4' ? String(Math.min(2, maxRb)) : '1')
          : String(needLteSmoothRb(u, next, pfx) ? largest235SmoothLe(maxRb) : maxRb);
      } else if (u === 'NR5G') applyNrGridResize(next, pfx, isDlForPrefix(next, pfx));
    },
    scs: (u, next, _key, _val, pfx) => { if (u === 'NR5G') applyNrGridResize(next, pfx, isDlForPrefix(next, pfx)); },
    rb_start: (u, next, key, val, pfx, maxRb) => {
      if (!pfx && u === 'NR5G') { clampNrSubchannelRb(next, maxRb, isDlConfig(next)); return; }
      const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(val, 10) || 0)); next[key] = String(rb0);
      const isLtePucch = !pfx && u === 'LTE' && String(next.ch || '').toUpperCase() === 'PUCCH';
      const rem = isLtePucch ? (String(next.pucch_fmt || '').toUpperCase() === '4' ? Math.min(4, Math.max(1, maxRb - rb0)) : 1) : Math.max(1, maxRb - rb0);
      const curN = pfx ? (next[`${pfx}rb_num`] ?? next.rb_num ?? (u === 'LTE' ? presetField('LTE', next, pfx, 'rb_num') : undefined)) : next.rb_num;
      const rawN = Math.max(1, Math.min(rem, parseInt(curN ?? String(rem), 10) || rem));
      const smooth = needLteSmoothRb(u, next, pfx) || (u === 'NR5G' && !isDlForPrefix(next, pfx) && A.isNrDftsOfdm(next, pfx));
      next[`${pfx}rb_num`] = String(smooth ? largest235SmoothLe(rawN) : rawN);
    },
    rb_num: (u, next, key, val, pfx, maxRb) => {
      if (!pfx && u === 'NR5G') { clampNrSubchannelRb(next, maxRb, isDlConfig(next)); return; }
      const cur0 = pfx ? (next[`${pfx}rb_start`] ?? next.rb_start) : next.rb_start;
      const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(cur0 || '0', 10) || 0));
      const cap = (!pfx && u === 'LTE' && String(next.ch || '').toUpperCase() === 'PUCCH' && String(next.pucch_fmt || '').toUpperCase() === '4')
        ? Math.min(4, Math.max(1, maxRb - rb0)) : Math.max(1, maxRb - rb0);
      const rawN = Math.max(1, Math.min(cap, parseInt(val, 10) || 1));
      const smooth = needLteSmoothRb(u, next, pfx) || (u === 'NR5G' && !isDlForPrefix(next, pfx) && A.isNrDftsOfdm(next, pfx));
      next[key] = String(smooth ? largest235SmoothLe(rawN) : rawN);
    },
    mcs: (u, next, _key, val, pfx) => { next[`${pfx}mod`] = u === 'LTE' ? lteMcsToMod(val, isDlForPrefix(next, pfx) ? 'DL' : 'UL') : nrMcsToMod(val); },
    mod: (u, next, key, val, pfx, maxRb) => {
      next[`${pfx}mcs`] = u === 'LTE' ? lteModToMcs(val) : nrModToMcs(val);
      if (isPi2Bpsk(val)) {
        next[`${pfx}tp`] = '1'; delete next[`${pfx}waveform`];
        if (String(next[`${pfx}dmrs_type`] || '') === '2') delete next[`${pfx}dmrs_type`];
        if (!pfx) clampNrSubchannelRb(next, maxRb, false);
        else { if (String(next.dmrs_type || '') === '2') delete next.dmrs_type; snapUlSmoothRbs(u, next); }
      } else if (pfx && u === 'NR5G') {
        delete next[`${pfx}tp`];
      }
    },
    tp: (u, next, key, val, pfx, maxRb) => {
      if (u !== 'NR5G' || pfx || key !== 'tp') return;
      delete next.waveform;
      if (val === '0' && isPi2Bpsk(next.mod)) { next.mod = 'QPSK'; next.mcs = nrModToMcs('QPSK'); }
      if (val === '1') { if (String(next.dmrs_type || '') === '2') delete next.dmrs_type; if (A.isPuschCh(String(next.ch || 'PUSCH').trim().toUpperCase())) clampNrSubchannelRb(next, maxRb, false); }
    },
    prach_fmt: (_u, next) => { delete next.prach_root; delete next.prach_ncs; delete next.prach_rb_offset; },
    srs_comb: (_u, next, _k, val) => { if (next.srs_comb_off !== undefined && (parseInt(next.srs_comb_off, 10) || 0) >= (parseInt(val, 10) || 2)) delete next.srs_comb_off; },
    pucch_fmt: (u, next, _key, val, _pfx, maxRb) => {
      const rem = Math.max(1, maxRb - (parseInt(next.rb_start || '0', 10) || 0));
      if (u === 'NR5G') {
        const pf = parseInt(val, 10) || 0;
        next.uci_bits = pf <= 1 ? '2' : '16';
        const rawN = (pf === 2 || pf === 3) ? Math.min(4, rem) : 1;
        next.rb_num = String(pf === 3 ? largest235SmoothLe(rawN) : rawN);
      } else if (u === 'LTE') {
        const pfU = String(val).toUpperCase();
        if (['1', '1A', '1B'].includes(pfU)) delete next.uci_bits;
        else next.uci_bits = ['2', '2A', '2B'].includes(pfU) ? '4' : '16';
        next.rb_num = pfU === '4' ? String(Math.min(2, rem)) : '1';
      }
    }
  };

  function applyControlChange(std, pm, key, val, isTx) {
    const u = String(std || '').toUpperCase();
    // Materialize active SCPI/input preset fields before mutating individual controls.
    const basePm = (key === 'ca' || (key === 'preset' && val !== 'NONE')) ? pm : expandPresetFields(u, pm);
    const next = Object.assign({}, basePm);
    if (!is2ccMode(next) && key !== 'ca') canonicalize1ccKeys(next);
    if (key !== 'ca') {
      const hadGlobalRbNum = next.rb_num !== undefined && next.rb_num !== '';
      ['cc0.', 'cc1.', ''].forEach((p) => {
        if (next[`${p}rb_num`] === undefined && next[`${p}rb_len`] !== undefined && (!p || !hadGlobalRbNum)) next[`${p}rb_num`] = next[`${p}rb_len`];
        delete next[`${p}rb_len`];
      });
    }

    if (!isTx) clearRxDlFields(u, next);
    if (key === 'preset' || key === 'ca') return applyPresetOrCaChange(u, next, key, val, isTx);
    if (key === 'ch') return applyChannelChange(u, next, val, isTx);
    next[key] = val;
    if (next.preset && next.preset !== 'NONE' && ['bw', 'scs', 'mod', 'mcs', 'tp', 'rb_start', 'rb_num'].includes(key)) next.preset = 'NONE';
    const pfx = key.startsWith('cc') ? key.slice(0, 4) : '', baseKey = pfx ? key.slice(4) : key;
    const effBw = pfx ? (next[`${pfx}bw`] || next.bw || presetField(u, next, pfx, 'bw') || '20') : (next.bw || '20');
    const effScs = pfx ? (next[`${pfx}scs`] || next.scs || presetField(u, next, pfx, 'scs') || '30') : (next.scs || '30');
    const maxRb = u === 'LTE' ? lteMaxRb(effBw) : nrGridInfo(effBw, effScs)[1];
    if (FIELD_MUTATORS[baseKey]) FIELD_MUTATORS[baseKey](u, next, key, val, pfx, maxRb);
    return next;
  }

  async function handleSyncTxToRx(std, inp) {
    const cur = expandPresetFields(std, parseKvString(inp.value));
    const dl = isDlConfig(cur);
    ++state.traceReqId; ++state.stitchReqId;
    state.std = std; state.historyId = null; state.specZoom = null; state.showingStitchedSpec = false;
    if ($('btn-spec-zoom-reset')) $('btn-spec-zoom-reset').classList.add('hidden');
    if ($('in-rx-std')) $('in-rx-std').value = std;
    const rxCopy = Object.assign({}, cur);
    delete rxCopy.srate; delete rxCopy.idle_us;
    if (dl) {
      const maskOnly = {};
      if (is2ccMode(rxCopy)) { materialize2ccPresetGrids(std, rxCopy); ['ca', 'bw', 'scs', 'cc0.bw', 'cc0.scs', 'cc1.bw', 'cc1.scs'].forEach((k) => { if (rxCopy[k]) maskOnly[k] = rxCopy[k]; }); }
      else ['ca', 'bw', 'scs'].forEach((k) => { const v = val1cc(rxCopy, k, ''); if (v) maskOnly[k] = v; });
      $('in-rx-params').value = serializeKvMap(maskOnly);
    } else {
      if (is2ccMode(rxCopy)) materialize2ccPresetGrids(std, rxCopy, 'DL');
      ['dir', 'cc0.dir', 'cc1.dir'].forEach((k) => delete rxCopy[k]);
      ['preset', 'cc0.preset', 'cc1.preset'].forEach((k) => { if (A.isDlPreset(String(rxCopy[k] || '').trim().toUpperCase())) delete rxCopy[k]; });
      ['ch', 'cc0.ch', 'cc1.ch'].forEach((k) => { if (A.isDlCh(String(rxCopy[k] || '').trim().toUpperCase())) delete rxCopy[k]; });
      snapUlSmoothRbs(std, rxCopy);
      $('in-rx-params').value = serializeKvMap(rxCopy);
    }
    $('in-vsa-f').value = $('in-vsg-f').value;
    const rec = recommendedVsaSettings(std, rxCopy);
    if (rec) { $('in-vsa-srate').value = String(rec.srMhz); $('in-vsa-bw').value = String(rec.bwMhz); $('in-vsa-time').value = rec.timeMs.toFixed(1); }
    state.vsaDirty = true; state.rxParamsDirty = true;
    A.updateGuardrailPreview(); A.syncStandardTabs(); renderStandardBuilder('rx', true);
    if (state.unlocked && A.persistVsaAndRxParams) {
      try { await A.persistVsaAndRxParams(); } catch (err) { toast(err.message, true); return; }
    }
    toast(dl ? t('sb_dl_mask_synced') : t('sb_synced_ok'));
  }

  function renderStandardBuilder(kind, force = false) {
    const isTx = (kind === 'tx'), box = $(isTx ? 'wf-std-builder' : 'rx-std-builder');
    const inp = $(isTx ? 'in-wf-params' : 'in-rx-params'), sel = $(isTx ? 'in-wf-std' : 'in-rx-std');
    if (!box || !inp || !sel) return;
    const std = String(sel.value || state.std || 'GPRF').toUpperCase();
    inp.placeholder = stdPlaceholder(std, isTx);
    if (isTx && $('wf-file-btn') && $('wf-file-btn').dataset.active === 'true') { box.classList.add('hidden'); return; }
    if (std !== 'LTE' && std !== 'NR5G') { box.classList.add('hidden'); box.innerHTML = ''; return; }
    if (!force && box.contains(document.activeElement)) return;
    const pm = parseKvString(inp.value), rec = !isTx ? recommendedVsaSettings(std, pm) : null;
    const actionBtn = isTx
      ? `<button type="button" data-bact="sync-to-rx" class="ctrl-write btn-chip mono">${escHtml(t('sb_sync_rx'))}</button>`
      : `<button type="button" data-bact="auto-srbw" class="ctrl-write btn-chip mono">${escHtml(t('sb_auto_srbw'))}${rec ? ` (${rec.srMhz}M)` : ''}</button>`;
    box.classList.remove('hidden');
    box.innerHTML = `<div class="sb-head"><span class="mono faint">${escHtml(std)} · 3GPP ${std === 'LTE' ? 'TS 36.521-1' : 'TS 38.521-1 FR1'}</span>${actionBtn}</div>${std === 'LTE' ? buildLteFieldsHtml(pm, isTx) : buildNrFieldsHtml(pm, isTx)}`;
    box.querySelectorAll('.ctrl-write').forEach((el) => { el.disabled = !state.unlocked; });
    box.querySelectorAll('[data-bkey]').forEach((el) => {
      el.addEventListener('change', () => {
        const bkey = el.dataset.bkey, n = parseInt(el.value, 10), lo = Number(el.min), hi = Number(el.max);
        const v = el.type === 'number' ? String(Number.isFinite(n) ? Math.max(lo, Math.min(hi, n)) : lo) : el.value;
        inp.value = serializeKvMap(applyControlChange(std, parseKvString(inp.value), bkey, v, isTx));
        if (!isTx) { state.rxParamsDirty = true; A.updateGuardrailPreview(); }
        renderStandardBuilder(kind, true);
        const restored = box.querySelector(`[data-bkey="${CSS.escape(bkey)}"]`);
        if (restored) restored.focus();
      });
    });
    const autoBtn = box.querySelector('[data-bact="auto-srbw"]');
    if (autoBtn && rec) autoBtn.addEventListener('click', () => {
      $('in-vsa-srate').value = String(rec.srMhz); $('in-vsa-bw').value = String(rec.bwMhz); $('in-vsa-time').value = rec.timeMs.toFixed(1);
      state.vsaDirty = true; A.updateGuardrailPreview(); toast(`${std}: SR ${rec.srMhz} MS/s · BW ${rec.bwMhz} MHz · ${rec.timeMs.toFixed(1)} ms`);
    });
    const syncRxBtn = box.querySelector('[data-bact="sync-to-rx"]');
    if (syncRxBtn) syncRxBtn.addEventListener('click', () => handleSyncTxToRx(std, inp));
  }

  function renderAllStandardBuilders(force = false) { renderStandardBuilder('rx', force); renderStandardBuilder('tx', force); }
  Object.assign(A, { applyControlChange, renderStandardBuilder, renderAllStandardBuilders });
})();
