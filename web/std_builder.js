(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const {
    state, $, t, escHtml, toast,
    LTE_BWS, NR_FR1_GRIDS, LTE_UL_PRESETS, LTE_DL_PRESETS, NR_UL_PRESETS, NR_DL_PRESETS,
    parseKvString, serializeKvMap, lteMaxRb, nrGridInfo, lteMcsToMod, nrMcsToMod,
    lteModToMcs, nrModToMcs, stdPlaceholder, expandPresetFields, recommendedVsaSettings
  } = A;

  function val1cc(pm, key, fallback) {
    if (pm[key] !== undefined && pm[key] !== '') return pm[key];
    const is1cc = ['1CC', 'OFF', '0', 'FALSE'].includes(String(pm.ca || '').toUpperCase());
    if (!is1cc && pm[`cc0.${key}`] !== undefined && pm[`cc0.${key}`] !== '') return pm[`cc0.${key}`];
    return fallback;
  }

  function isDlConfig(pm) {
    const dir = String(pm.dir || '').toUpperCase();
    const ch = String(pm.ch || '').toUpperCase();
    const pr = String(pm.preset || '').toUpperCase();
    return dir === 'DL' || ch === 'PDSCH' || /^(ETM|NR-FR1-TM|DL_|R\.)/.test(pr);
  }

  function renderDlNoteHtml(showDlNote) {
    return showDlNote
      ? `<div class="warn" style="font-size:11.5px;">${escHtml(t('sb_dl_tx_only'))}</div>`
      : '';
  }

  function renderSelect(key, label, val, options) {
    const optsHtml = options.map(([v, txt]) =>
      `<option value="${escHtml(v)}" ${String(v).toUpperCase() === String(val).toUpperCase() ? 'selected' : ''}>${escHtml(txt)}</option>`
    ).join('');
    return `<div class="field-group"><label class="field-label">${escHtml(label)}</label>` +
           `<select data-bkey="${escHtml(key)}" class="ctrl-write field field-sm mono">${optsHtml}</select></div>`;
  }

  function renderNum(key, label, val, min, max, step = 1) {
    return `<div class="field-group"><label class="field-label">${escHtml(label)}</label>` +
           `<input type="number" data-bkey="${escHtml(key)}" value="${escHtml(val)}" min="${min}" max="${max}" step="${step}" class="ctrl-write field field-sm mono" /></div>`;
  }

  function buildLte2ccHtml(head, pm) {
    const bwOpts = LTE_BWS.map((b) => [b.bw, `${b.bw} MHz (${b.nrb} RB)`]);
    const modOpts = [['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']];
    const rows = [0, 1].map((c) => {
      const pfx = `cc${c}.`;
      const bw = pm[`${pfx}bw`] || pm.bw || '20';
      const maxRb = lteMaxRb(bw);
      const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(pm[`${pfx}rb_start`] ?? '0', 10) || 0));
      const rem = Math.max(1, maxRb - rb0);
      const rbN = Math.max(1, Math.min(rem, parseInt(pm[`${pfx}rb_num`] ?? String(rem), 10) || rem));
      return `<div class="ca-cc-box"><span class="pill mono">CC${c}</span><div class="grid-form-4" style="flex:1;">` +
        renderSelect(`${pfx}bw`, t('sb_bw'), bw, bwOpts) +
        renderSelect(`${pfx}mod`, t('sb_mod'), pm[`${pfx}mod`] || pm.mod || '64QAM', modOpts) +
        renderNum(`${pfx}rb_start`, t('sb_rb0'), rb0, 0, maxRb - 1) +
        renderNum(`${pfx}rb_num`, `${t('sb_rblen')} (≤${rem})`, rbN, 1, rem) +
        `</div></div>`;
    }).join('');
    return head + rows + renderDlNoteHtml(String(pm.dir || '').toUpperCase() === 'DL');
  }

  function buildLtePucchHtml(head, base, pm, rb0, maxRb, rem) {
    const pfmt = String(val1cc(pm, 'pucch_fmt', '1A')).toUpperCase();
    const isF1 = ['1', '1A', '1B'].includes(pfmt);
    const isF2 = ['2', '2A', '2B'].includes(pfmt);
    const fmtOpts = [
      ['1', 'Fmt 1 (1b)'], ['1A', 'Fmt 1a (1b)'], ['1B', 'Fmt 1b (2b)'],
      ['2', 'Fmt 2'], ['2A', 'Fmt 2a'], ['2B', 'Fmt 2b'],
      ['3', 'Fmt 3'], ['4', 'Fmt 4 (1-4 RB)'], ['5', 'Fmt 5']
    ];
    if (isF1) {
      return head + `<div class="grid-form-4">` + base +
        renderSelect('pucch_fmt', t('sb_pucch_fmt'), pfmt, fmtOpts) +
        renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) + `</div>`;
    }
    const minU = isF2 ? 1 : 12, maxU = isF2 ? 11 : 64;
    const uVal = Math.max(minU, Math.min(maxU, parseInt(val1cc(pm, 'uci_bits', String(isF2 ? 4 : 16)), 10) || minU));
    if (pfmt === '4') {
      const maxF4Rb = Math.min(4, rem);
      const rb4 = Math.max(1, Math.min(maxF4Rb, parseInt(val1cc(pm, 'rb_num', '2'), 10) || 1));
      return head + `<div class="grid-form-3">` + base +
        renderSelect('pucch_fmt', t('sb_pucch_fmt'), pfmt, fmtOpts) +
        `</div><div class="grid-form-3">` +
        renderNum('uci_bits', `${t('sb_uci_bits')} (${minU}..${maxU})`, uVal, minU, maxU) +
        renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) +
        renderNum('rb_num', `${t('sb_rblen')} (1..${maxF4Rb})`, rb4, 1, maxF4Rb) + `</div>`;
    }
    return head + `<div class="grid-form-5">` + base +
      renderSelect('pucch_fmt', t('sb_pucch_fmt'), pfmt, fmtOpts) +
      renderNum('uci_bits', `${t('sb_uci_bits')} (${minU}..${maxU})`, uVal, minU, maxU) +
      renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) + `</div>`;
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
        ? (isTx ? renderSelect('dir', t('sb_dir'), pm.dir || 'UL', [['UL', 'UL (UE→BS)'], ['DL', 'DL (BS→UE)']]) : `<div></div>`)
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
    const base = renderSelect('ch', t('sb_ch'), ch, chOpts) +
      renderSelect('bw', t('sb_bw'), bw, LTE_BWS.map((b) => [b.bw, `${b.bw} MHz (${b.nrb} RB)`]));

    if (ch === 'PUCCH') return buildLtePucchHtml(head, base, pm, rb0, maxRb, rem);
    if (ch === 'PRACH') {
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
    return head + `<div class="grid-form-3">` + base +
      renderSelect('mod', t('sb_mod'), val1cc(pm, 'mod', '64QAM'),
        [['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']]) +
      `</div><div class="grid-form-3">` +
      renderNum('mcs', `${t('sb_mcs')} (0..28)`, val1cc(pm, 'mcs', '16'), 0, 28) +
      renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) +
      renderNum('rb_num', `${t('sb_rblen')} (≤${rem})`, rbN, 1, rem) + `</div>` +
      renderDlNoteHtml(dl);
  }

  function buildNr2ccHtml(head, pm) {
    const scsOpts = [['15', '15 kHz'], ['30', '30 kHz'], ['60', '60 kHz']];
    const modOpts = [['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']];
    const rows = [0, 1].map((c) => {
      const pfx = `cc${c}.`;
      const scs = pm[`${pfx}scs`] || pm.scs || '30';
      const gList = NR_FR1_GRIDS[scs] || NR_FR1_GRIDS['30'];
      const g = nrGridInfo(pm[`${pfx}bw`] || pm.bw || 20, scs);
      const rb0 = Math.max(0, Math.min(g[1] - 1, parseInt(pm[`${pfx}rb_start`] ?? '0', 10) || 0));
      const rem = Math.max(1, g[1] - rb0);
      const rbN = Math.max(1, Math.min(rem, parseInt(pm[`${pfx}rb_num`] ?? String(rem), 10) || rem));
      return `<div class="ca-cc-box"><span class="pill mono">CC${c}</span><div class="grid-form-5" style="flex:1;">` +
        renderSelect(`${pfx}scs`, t('sb_scs'), scs, scsOpts) +
        renderSelect(`${pfx}bw`, t('sb_bw'), String(g[0]), gList.map((r) => [String(r[0]), `${r[0]}M (${r[1]}RB)`])) +
        renderSelect(`${pfx}mod`, t('sb_mod'), pm[`${pfx}mod`] || pm.mod || '64QAM', modOpts) +
        renderNum(`${pfx}rb_start`, t('sb_rb0'), rb0, 0, g[1] - 1) +
        renderNum(`${pfx}rb_num`, `${t('sb_rblen')}(≤${rem})`, rbN, 1, rem) +
        `</div></div>`;
    }).join('');
    return head + rows + renderDlNoteHtml(String(pm.dir || '').toUpperCase() === 'DL');
  }

  function buildNrSubchannelHtml(head, row1, ch, pm, rb0, maxRb, rem) {
    if (ch === 'PUCCH') {
      const pf = parseInt(val1cc(pm, 'pucch_fmt', '2'), 10) || 0;
      const minU = pf <= 1 ? 1 : 4, maxU = pf <= 1 ? 2 : 64;
      const uVal = Math.max(minU, Math.min(maxU, parseInt(val1cc(pm, 'uci_bits', pf <= 1 ? '2' : '16'), 10) || minU));
      const maxPucchRb = (pf === 2 || pf === 3) ? Math.min(16, rem) : 1;
      const pRb = Math.max(1, Math.min(maxPucchRb, parseInt(val1cc(pm, 'rb_num', (pf === 2 || pf === 3) ? '4' : '1'), 10) || 1));
      return head + row1 + `<div class="grid-form-4">` +
        renderSelect('pucch_fmt', t('sb_pucch_fmt'), String(pf),
          [['0', 'Fmt 0 (1-2b)'], ['1', 'Fmt 1 (1-2b)'], ['2', 'Fmt 2 (Polar)'], ['3', 'Fmt 3 (Polar)'], ['4', 'Fmt 4 (Polar)']]) +
        renderNum('uci_bits', `${t('sb_uci_bits')} (${minU}..${maxU})`, uVal, minU, maxU) +
        renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) +
        renderNum('rb_num', `${t('sb_rblen')} (≤${maxPucchRb})`, pRb, 1, maxPucchRb) + `</div>`;
    }
    if (ch === 'PRACH') {
      const pFmts = ['0', '1', '2', '3', 'A1', 'A2', 'A3', 'B1', 'B4', 'C0', 'C2'];
      return head + row1 + `<div class="grid-form-2">` +
        renderSelect('prach_fmt', t('sb_prach_fmt'), val1cc(pm, 'prach_fmt', 'A1'), pFmts.map((f) => [f, `Format ${f}`])) +
        renderNum('prach_idx', t('sb_prach_idx'), val1cc(pm, 'prach_idx', '23'), 0, 63) + `</div>`;
    }
    const maxSrsRb = Math.max(4, Math.floor(rem / 4) * 4);
    const rawSrs = parseInt(val1cc(pm, 'rb_num', String(maxSrsRb)), 10) || maxSrsRb;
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
        ? (isTx ? renderSelect('dir', t('sb_dir'), pm.dir || 'UL', [['UL', 'UL (UE→gNB)'], ['DL', 'DL (gNB→UE)']]) : `<div></div>`)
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
      renderSelect('ch', t('sb_ch'), ch, chOpts) +
      renderSelect('scs', t('sb_scs'), scs, [['15', '15 kHz (μ=0)'], ['30', '30 kHz (μ=1)'], ['60', '60 kHz (μ=2)']]) +
      renderSelect('bw', t('sb_bw'), String(g[0]), gList.map((r) => [String(r[0]), `${r[0]} MHz (${r[1]} RB)`])) +
      `</div>`;

    if (ch === 'PUCCH' || ch === 'PRACH' || ch === 'SRS') {
      return buildNrSubchannelHtml(head, row1, ch, pm, rb0, maxRb, rem);
    }
    const isDfts = ['1', 'ON', 'TRUE', 'DFTSOFDM', 'DFTS'].includes(String(val1cc(pm, 'tp', val1cc(pm, 'waveform', ''))).toUpperCase());
    const modOpts = dir === 'DL'
      ? [['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']]
      : [['PI2BPSK', 'π/2-BPSK'], ['QPSK', 'QPSK'], ['16QAM', '16QAM'], ['64QAM', '64QAM'], ['256QAM', '256QAM']];
    const rbN = Math.max(1, Math.min(rem, parseInt(val1cc(pm, 'rb_num', val1cc(pm, 'rb_len', String(rem))), 10) || rem));
    return head + row1 + `<div class="${dir === 'DL' ? 'grid-form-4' : 'grid-form-5'}">` +
      (dir === 'DL' ? '' : renderSelect('tp', t('sb_wf'), isDfts ? '1' : '0', [['0', 'CP-OFDM'], ['1', 'DFT-s-OFDM']])) +
      renderSelect('mod', t('sb_mod'), val1cc(pm, 'mod', '64QAM'), modOpts) +
      renderNum('mcs', `${t('sb_mcs')} (0..27)`, val1cc(pm, 'mcs', '17'), 0, 27) +
      renderNum('rb_start', t('sb_rb0'), rb0, 0, maxRb - 1) +
      renderNum('rb_num', `${t('sb_rblen')} (≤${rem})`, rbN, 1, rem) + `</div>` +
      renderDlNoteHtml(dl);
  }

  function stripCcPrefixes(obj) {
    Object.keys(obj).forEach((k) => { if (/^cc[0-7]\./i.test(k)) delete obj[k]; });
  }

  function stripSubchannelKeys(obj) {
    ['pucch_fmt', 'uci_bits', 'prach_fmt', 'prach_idx', 'srs_comb', 'mux_uci', 'waveform'].forEach((k) => delete obj[k]);
  }

  function applyPresetOrCaChange(u, next, key, val) {
    if (key === 'preset') {
      stripCcPrefixes(next);
      stripSubchannelKeys(next);
      next.preset = val;
      const list = u === 'LTE' ? [...LTE_UL_PRESETS, ...LTE_DL_PRESETS] : [...NR_UL_PRESETS, ...NR_DL_PRESETS];
      const hit = list.find((p) => p[0] === val);
      if (hit && hit[2]) {
        Object.assign(next, hit[2]);
        if (hit[2].dir === 'DL') delete next.tp;
      }
      return next;
    }
    if (val === '1CC') {
      ['bw', 'scs', 'mod', 'mcs', 'rb_start', 'rb_num'].forEach((k) => {
        if (!next[k] && next[`cc0.${k}`]) next[k] = next[`cc0.${k}`];
      });
      stripCcPrefixes(next);
      next.ca = '1CC';
    } else {
      stripSubchannelKeys(next);
      ['preset', 'ch', 'bw', 'scs', 'mod', 'mcs', 'tp', 'rb_start', 'rb_num'].forEach((k) => delete next[k]);
      next.ca = '2CC';
      if (u === 'LTE') {
        next['cc0.bw'] = next['cc0.bw'] || '20'; next['cc0.mod'] = next['cc0.mod'] || '64QAM';
        next['cc1.bw'] = next['cc1.bw'] || '20'; next['cc1.mod'] = next['cc1.mod'] || '64QAM';
      } else {
        next['cc0.scs'] = next['cc0.scs'] || '30'; next['cc0.bw'] = next['cc0.bw'] || '100'; next['cc0.mod'] = next['cc0.mod'] || '64QAM';
        next['cc1.scs'] = next['cc1.scs'] || '30'; next['cc1.bw'] = next['cc1.bw'] || '100'; next['cc1.mod'] = next['cc1.mod'] || '64QAM';
      }
    }
    return next;
  }

  function applyChannelChange(u, next, val, isTx) {
    stripSubchannelKeys(next);
    const chMaxRb = u === 'LTE'
      ? lteMaxRb(next.bw || '20')
      : nrGridInfo(next.bw || 20, next.scs || '30')[1];
    if (isTx && val === 'PDSCH') {
      next.dir = 'DL'; next.ch = 'PDSCH'; delete next.tp;
      if (next.mod === 'PI2BPSK') { next.mod = 'QPSK'; next.mcs = nrModToMcs('QPSK'); }
      next.rb_start = '0'; next.rb_num = String(chMaxRb);
    } else {
      if (isTx) next.dir = 'UL';
      next.ch = val;
      if (val === 'PUCCH') {
        next.rb_start = '0';
        if (u === 'NR5G') { next.pucch_fmt = '2'; next.rb_num = '4'; next.uci_bits = '16'; }
        else { next.pucch_fmt = '1A'; next.rb_num = '1'; }
      } else if (val === 'PRACH') {
        delete next.rb_start; delete next.rb_num;
      } else if (val === 'SRS' && u === 'NR5G') {
        next.rb_start = '0'; next.rb_num = String(Math.max(4, Math.floor(chMaxRb / 4) * 4));
      } else {
        next.rb_start = '0'; next.rb_num = String(chMaxRb);
      }
    }
    if (next.preset && next.preset !== 'NONE') next.preset = 'NONE';
    return next;
  }

  const FIELD_MUTATORS = {
    bw: (u, next, key, _val, pfx, maxRb) => {
      if (u === 'LTE') {
        next[`${pfx}rb_start`] = '0';
        next[`${pfx}rb_num`] = (!pfx && next.ch === 'PUCCH')
          ? (String(next.pucch_fmt || '').toUpperCase() === '4' ? String(Math.min(2, maxRb)) : '1')
          : String(maxRb);
      } else if (u === 'NR5G') {
        const g = nrGridInfo(next[`${pfx}bw`] || 20, next[`${pfx}scs`] || '30');
        next[`${pfx}bw`] = String(g[0]);
        next[`${pfx}rb_start`] = '0';
        next[`${pfx}rb_num`] = String(next.ch === 'SRS' ? Math.max(4, Math.floor(g[1] / 4) * 4) : g[1]);
      }
    },
    scs: (u, next, _key, _val, pfx) => {
      if (u !== 'NR5G') return;
      const g = nrGridInfo(next[`${pfx}bw`] || 20, next[`${pfx}scs`] || '30');
      next[`${pfx}bw`] = String(g[0]);
      next[`${pfx}rb_start`] = '0';
      next[`${pfx}rb_num`] = String(next.ch === 'SRS' ? Math.max(4, Math.floor(g[1] / 4) * 4) : g[1]);
    },
    rb_start: (u, next, key, val, pfx, maxRb) => {
      const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(val, 10) || 0));
      next[key] = String(rb0);
      const rem = (!pfx && u === 'LTE' && next.ch === 'PUCCH')
        ? (String(next.pucch_fmt || '').toUpperCase() === '4' ? Math.min(4, Math.max(1, maxRb - rb0)) : 1)
        : Math.max(1, maxRb - rb0);
      const curN = parseInt(next[`${pfx}rb_num`] ?? String(rem), 10) || rem;
      next[`${pfx}rb_num`] = String(Math.max(1, Math.min(rem, curN)));
    },
    mcs: (u, next, _key, val, pfx) => {
      next[`${pfx}mod`] = u === 'LTE' ? lteMcsToMod(val) : nrMcsToMod(val);
    },
    mod: (u, next, key, val, pfx) => {
      next[`${pfx}mcs`] = u === 'LTE' ? lteModToMcs(val) : nrModToMcs(val);
      if (key === 'mod' && val === 'PI2BPSK') next.tp = '1';
    },
    pucch_fmt: (u, next, _key, val, _pfx, maxRb) => {
      if (u === 'NR5G') {
        const pf = parseInt(val, 10) || 0;
        next.uci_bits = pf <= 1 ? '2' : '16';
        next.rb_num = (pf === 2 || pf === 3) ? '4' : '1';
      } else if (u === 'LTE') {
        const pfU = String(val).toUpperCase();
        if (['1', '1A', '1B'].includes(pfU)) delete next.uci_bits;
        else next.uci_bits = ['2', '2A', '2B'].includes(pfU) ? '4' : '16';
        const rem = Math.max(1, maxRb - (parseInt(next.rb_start || '0', 10) || 0));
        next.rb_num = pfU === '4' ? String(Math.min(2, rem)) : '1';
      }
    }
  };

  function applyControlChange(std, pm, key, val, isTx) {
    const u = String(std || '').toUpperCase();
    const next = Object.assign({}, pm);
    delete next.rb_len;
    if (!key.startsWith('cc')) delete next[`cc0.${key}`];

    if (key === 'preset' || key === 'ca') return applyPresetOrCaChange(u, next, key, val);
    if (key === 'ch') return applyChannelChange(u, next, val, isTx);

    next[key] = val;
    if (next.preset && next.preset !== 'NONE' && ['bw', 'scs', 'mod', 'mcs', 'tp', 'rb_start', 'rb_num'].includes(key)) {
      next.preset = 'NONE';
    }
    const pfx = key.startsWith('cc') ? key.slice(0, 4) : '';
    const baseKey = pfx ? key.slice(4) : key;
    const maxRb = u === 'LTE'
      ? lteMaxRb(next[`${pfx}bw`] || '20')
      : nrGridInfo(next[`${pfx}bw`] || 20, next[`${pfx}scs`] || '30')[1];

    if (FIELD_MUTATORS[baseKey]) FIELD_MUTATORS[baseKey](u, next, key, val, pfx, maxRb);
    if (key === 'tp' && val === '0' && next.mod === 'PI2BPSK') {
      next.mod = 'QPSK';
      next.mcs = nrModToMcs('QPSK');
    }
    return next;
  }

  async function handleSyncTxToRx(std, inp) {
    const cur = expandPresetFields(std, parseKvString(inp.value));
    const dl = isDlConfig(cur);
    state.std = std;
    if ($('in-rx-std')) $('in-rx-std').value = std;
    const rxCopy = Object.assign({}, cur);
    delete rxCopy.srate; delete rxCopy.idle_us;
    if (dl) {
      const maskOnly = {};
      if (rxCopy.ca) maskOnly.ca = rxCopy.ca;
      if (rxCopy.bw) maskOnly.bw = rxCopy.bw;
      if (rxCopy.scs) maskOnly.scs = rxCopy.scs;
      ['cc0.bw', 'cc0.scs', 'cc1.bw', 'cc1.scs'].forEach((k) => { if (rxCopy[k]) maskOnly[k] = rxCopy[k]; });
      $('in-rx-params').value = serializeKvMap(maskOnly);
    } else {
      delete rxCopy.dir;
      $('in-rx-params').value = serializeKvMap(rxCopy);
    }
    $('in-vsa-f').value = $('in-vsg-f').value;
    const rec = recommendedVsaSettings(std, rxCopy);
    if (rec) {
      $('in-vsa-srate').value = String(rec.srMhz);
      $('in-vsa-bw').value = String(rec.bwMhz);
      $('in-vsa-time').value = rec.timeMs.toFixed(1);
    }
    state.vsaDirty = true; state.rxParamsDirty = true;
    A.updateGuardrailPreview();
    A.syncStandardTabs();
    renderStandardBuilder('rx', true);
    if (state.unlocked && A.persistVsaAndRxParams) {
      try { await A.persistVsaAndRxParams(); } catch (err) { toast(err.message, true); return; }
    }
    toast(dl ? t('sb_dl_mask_synced') : t('sb_synced_ok'));
  }

  function renderStandardBuilder(kind, force = false) {
    const isTx = (kind === 'tx');
    const box = $(isTx ? 'wf-std-builder' : 'rx-std-builder');
    const inp = $(isTx ? 'in-wf-params' : 'in-rx-params');
    const sel = $(isTx ? 'in-wf-std' : 'in-rx-std');
    if (!box || !inp || !sel) return;

    const std = String(sel.value || state.std || 'GPRF').toUpperCase();
    inp.placeholder = stdPlaceholder(std, isTx);
    if (isTx && $('wf-file-btn') && $('wf-file-btn').dataset.active === 'true') {
      box.classList.add('hidden'); return;
    }
    if (std !== 'LTE' && std !== 'NR5G') {
      box.classList.add('hidden'); box.innerHTML = ''; return;
    }
    if (!force && box.contains(document.activeElement)) return;

    const pm = parseKvString(inp.value);
    const rec = !isTx ? recommendedVsaSettings(std, pm) : null;
    const actionBtn = isTx
      ? `<button type="button" data-bact="sync-to-rx" class="ctrl-write btn-chip mono">${escHtml(t('sb_sync_rx'))}</button>`
      : `<button type="button" data-bact="auto-srbw" class="ctrl-write btn-chip mono">${escHtml(t('sb_auto_srbw'))}${rec ? ` (${rec.srMhz}M)` : ''}</button>`;

    const bodyHtml = std === 'LTE' ? buildLteFieldsHtml(pm, isTx) : buildNrFieldsHtml(pm, isTx);
    box.classList.remove('hidden');
    box.innerHTML = `<div class="sb-head"><span class="mono faint">${escHtml(std)} · 3GPP ${std === 'LTE' ? 'TS 36.521-1' : 'TS 38.521-1 FR1'}</span>${actionBtn}</div>${bodyHtml}`;

    box.querySelectorAll('.ctrl-write').forEach((el) => { el.disabled = !state.unlocked; });
    box.querySelectorAll('[data-bkey]').forEach((el) => {
      el.addEventListener('change', () => {
        const bkey = el.dataset.bkey;
        inp.value = serializeKvMap(applyControlChange(std, parseKvString(inp.value), bkey, el.value, isTx));
        if (!isTx) { state.rxParamsDirty = true; A.updateGuardrailPreview(); }
        renderStandardBuilder(kind, true);
        const restored = box.querySelector(`[data-bkey="${CSS.escape(bkey)}"]`);
        if (restored) restored.focus();
      });
    });

    const autoBtn = box.querySelector('[data-bact="auto-srbw"]');
    if (autoBtn && rec) {
      autoBtn.addEventListener('click', () => {
        $('in-vsa-srate').value = String(rec.srMhz);
        $('in-vsa-bw').value = String(rec.bwMhz);
        $('in-vsa-time').value = rec.timeMs.toFixed(1);
        state.vsaDirty = true;
        A.updateGuardrailPreview();
        toast(`${std}: SR ${rec.srMhz} MS/s · BW ${rec.bwMhz} MHz · ${rec.timeMs.toFixed(1)} ms`);
      });
    }
    const syncRxBtn = box.querySelector('[data-bact="sync-to-rx"]');
    if (syncRxBtn) syncRxBtn.addEventListener('click', () => handleSyncTxToRx(std, inp));
  }

  function renderAllStandardBuilders(force = false) {
    renderStandardBuilder('rx', force);
    renderStandardBuilder('tx', force);
  }

  Object.assign(A, { applyControlChange, renderStandardBuilder, renderAllStandardBuilders });
})();
