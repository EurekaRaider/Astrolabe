(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state } = A;

  const LTE_BWS = [
    { bw: '1.4', nrb: 6, srMhz: 1.92 }, { bw: '3', nrb: 15, srMhz: 3.84 },
    { bw: '5', nrb: 25, srMhz: 7.68 }, { bw: '10', nrb: 50, srMhz: 15.36 },
    { bw: '15', nrb: 75, srMhz: 23.04 }, { bw: '20', nrb: 100, srMhz: 30.72 }
  ];

  // Exact 3GPP TS 38.101-1 Table 5.3.2-1 FR1 N_RB map keyed by SCS (kHz).
  const NR_FR1_GRIDS = {
    '15': [[5, 25, 7.68], [10, 52, 15.36], [15, 79, 23.04], [20, 106, 30.72], [25, 133, 30.72], [30, 160, 61.44], [35, 188, 61.44], [40, 216, 61.44], [45, 242, 61.44], [50, 270, 61.44]],
    '30': [[5, 11, 7.68], [10, 24, 15.36], [15, 38, 30.72], [20, 51, 30.72], [25, 65, 30.72], [30, 78, 61.44], [35, 92, 61.44], [40, 106, 61.44], [45, 119, 61.44], [50, 133, 61.44], [60, 162, 122.88], [70, 189, 122.88], [80, 217, 122.88], [90, 245, 122.88], [100, 273, 122.88]],
    '60': [[10, 11, 15.36], [15, 18, 30.72], [20, 24, 30.72], [25, 31, 30.72], [30, 38, 61.44], [35, 44, 61.44], [40, 51, 61.44], [45, 58, 61.44], [50, 65, 61.44], [60, 79, 122.88], [70, 93, 122.88], [80, 107, 122.88], [90, 121, 122.88], [100, 135, 122.88]]
  };

  const LTE_UL_PRESETS = [
    ['NONE', null, null],
    ['RMC_A3-2', 'RMC A3-2 (1.4M QPSK)', { dir: 'UL', ch: 'PUSCH', bw: '1.4', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '6' }],
    ['RMC_A3-4', 'RMC A3-4 (5M QPSK)', { dir: 'UL', ch: 'PUSCH', bw: '5', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '25' }],
    ['RMC_A3-5', 'RMC A3-5 (10M QPSK)', { dir: 'UL', ch: 'PUSCH', bw: '10', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '50' }],
    ['RMC_A3-7', 'RMC A3-7 (20M QPSK)', { dir: 'UL', ch: 'PUSCH', bw: '20', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '100' }],
    ['RMC_A4-5', 'RMC A4-5 (10M 16QAM)', { dir: 'UL', ch: 'PUSCH', bw: '10', mod: '16QAM', mcs: '12', rb_start: '0', rb_num: '50' }],
    ['RMC_A4-7', 'RMC A4-7 (20M 16QAM)', { dir: 'UL', ch: 'PUSCH', bw: '20', mod: '16QAM', mcs: '12', rb_start: '0', rb_num: '100' }],
    ['RMC_A5-7', 'RMC A5-7 (20M 64QAM)', { dir: 'UL', ch: 'PUSCH', bw: '20', mod: '64QAM', mcs: '21', rb_start: '0', rb_num: '100' }],
    ['RMC_A7-7', 'RMC A7-7 (20M 256QAM)', { dir: 'UL', ch: 'PUSCH', bw: '20', mod: '256QAM', mcs: '26', rb_start: '0', rb_num: '100' }]
  ];

  const LTE_DL_PRESETS = [
    ['DL_RMC_10M', 'DL RMC 10M (QPSK)', { dir: 'DL', ch: 'PDSCH', bw: '10', mod: 'QPSK', mcs: '6', rb_start: '0', rb_num: '50' }],
    ['DL_RMC_20M', 'DL RMC 20M (64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '100' }],
    ['R.4', 'R.4 (DL 10M QPSK)', { dir: 'DL', ch: 'PDSCH', bw: '10', mod: 'QPSK', mcs: '6', rb_start: '0', rb_num: '50' }],
    ['R.7', 'R.7 (DL 10M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '10', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '50' }],
    ['R.8', 'R.8 (DL 15M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '15', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '75' }],
    ['R.9', 'R.9 (DL 20M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '100' }],
    ['ETM_1.1', 'E-TM 1.1 (20M QPSK)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '100' }],
    ['ETM_1.2', 'E-TM 1.2 (20M QPSK Boost)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '100' }],
    ['ETM_2', 'E-TM 2 (20M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: '64QAM', mcs: '20', rb_start: '0', rb_num: '1' }],
    ['ETM_3.1', 'E-TM 3.1 (20M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: '64QAM', mcs: '20', rb_start: '0', rb_num: '100' }],
    ['ETM_3.2', 'E-TM 3.2 (20M 16QAM)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: '16QAM', mcs: '12', rb_start: '0', rb_num: '100' }],
    ['ETM_3.3', 'E-TM 3.3 (20M QPSK)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: 'QPSK', mcs: '6', rb_start: '0', rb_num: '100' }]
  ];

  const NR_UL_PRESETS = [
    ['NONE', null, null],
    ['G-FR1-A1-1', 'G-FR1-A1-1 (20M/15k QPSK)', { dir: 'UL', ch: 'PUSCH', bw: '20', scs: '15', tp: '0', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '106' }],
    ['G-FR1-A1-2', 'G-FR1-A1-2 (20M/30k QPSK)', { dir: 'UL', ch: 'PUSCH', bw: '20', scs: '30', tp: '0', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '51' }],
    ['G-FR1-A1-5', 'G-FR1-A1-5 (100M/30k QPSK)', { dir: 'UL', ch: 'PUSCH', bw: '100', scs: '30', tp: '0', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '273' }],
    ['REDCAP_20M', 'RedCap 20M/30k 64QAM', { dir: 'UL', ch: 'PUSCH', bw: '20', scs: '30', tp: '0', mod: '64QAM', mcs: '17', rb_start: '0', rb_num: '51' }],
    ['UL_DFT_PI2BPSK', 'DFT-s-OFDM 20M π/2-BPSK', { dir: 'UL', ch: 'PUSCH', bw: '20', scs: '30', tp: '1', mod: 'PI2BPSK', mcs: '2', rb_start: '0', rb_num: '50' }],
    ['UL_DFT_64QAM', 'DFT-s-OFDM 50M 64QAM', { dir: 'UL', ch: 'PUSCH', bw: '50', scs: '30', tp: '1', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '128' }],
    ['UL_CP_256QAM', 'CP-OFDM 100M/30k 256QAM', { dir: 'UL', ch: 'PUSCH', bw: '100', scs: '30', tp: '0', mod: '256QAM', mcs: '25', rb_start: '0', rb_num: '273' }]
  ];

  const NR_DL_PRESETS = [
    ['DL_RMC_20M', 'DL RMC 20M/30k 64QAM', { dir: 'DL', ch: 'PDSCH', bw: '20', scs: '30', mod: '64QAM', mcs: '17', rb_start: '0', rb_num: '51' }],
    ['DL_RMC_100M', 'DL RMC 100M/30k 256QAM', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '256QAM', mcs: '24', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM1.1', 'NR-FR1-TM1.1 (100M QPSK)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM1.2', 'NR-FR1-TM1.2 (100M QPSK Boost)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM2', 'NR-FR1-TM2 (100M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '1' }],
    ['NR-FR1-TM2A', 'NR-FR1-TM2a (100M 256QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '256QAM', mcs: '25', rb_start: '0', rb_num: '1' }],
    ['NR-FR1-TM3.1', 'NR-FR1-TM3.1 (100M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM3.1A', 'NR-FR1-TM3.1a (100M 256QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '256QAM', mcs: '25', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM3.2', 'NR-FR1-TM3.2 (100M 16QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '16QAM', mcs: '10', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM3.3', 'NR-FR1-TM3.3 (100M QPSK)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '273' }]
  ];

  function parseKvString(raw) {
    const out = {}, s = (raw || '').trim();
    if (!s) return out;
    s.split(';').forEach((part) => {
      const eq = part.indexOf('=');
      if (eq > 0) { const k = part.slice(0, eq).trim().toLowerCase(); if (k) out[k] = part.slice(eq + 1).trim(); }
    });
    return out;
  }

  const serializeKvMap = (mapObj) => Object.entries(mapObj)
    .filter(([k, v]) => k && v !== undefined && v !== null && String(v).trim() !== '')
    .map(([k, v]) => `${k}=${v}`).join(';');

  function lteMaxRb(bwStr) {
    const row = LTE_BWS.find((x) => Math.abs(Number(x.bw) - Number(bwStr)) < 0.15);
    return row ? row.nrb : 100;
  }

  function nrGridInfo(bwVal, scsStr) {
    const list = NR_FR1_GRIDS[String(scsStr)] || NR_FR1_GRIDS['30'];
    const numBw = Number(bwVal);
    return list.find((r) => r[0] === numBw) || list.find((r) => r[0] === 20) || list[0];
  }

  function lteMcsToMod(mcsVal, dir = 'UL') {
    const m = Math.max(0, Math.min(28, parseInt(mcsVal, 10) || 0));
    if (String(dir || 'UL').toUpperCase() === 'DL') {
      return m <= 9 ? 'QPSK' : (m <= 16 ? '16QAM' : (m <= 24 ? '64QAM' : '256QAM'));
    }
    return m <= 10 ? 'QPSK' : (m <= 20 ? '16QAM' : (m <= 24 ? '64QAM' : '256QAM'));
  }

  function nrMcsToMod(mcsVal) {
    const m = Math.max(0, Math.min(27, parseInt(mcsVal, 10) || 0));
    return m <= 4 ? 'QPSK' : (m <= 10 ? '16QAM' : (m <= 19 ? '64QAM' : '256QAM'));
  }

  function lteModToMcs(modStr) {
    const u = String(modStr || '').toUpperCase();
    return u === 'QPSK' ? '4' : (u === '16QAM' ? '12' : (u === '256QAM' ? '26' : '21'));
  }

  function nrModToMcs(modStr) {
    const u = String(modStr || '').toUpperCase();
    return u === 'PI2BPSK' ? '2' : (u === 'QPSK' ? '4' : (u === '16QAM' ? '8' : (u === '256QAM' ? '25' : '17')));
  }

  function stdPlaceholder(std, isTx) {
    const u = String(std || '').toUpperCase();
    if (u === 'LTE') return isTx ? 'preset=RMC_A5-7;duplex=FDD;bw=20;mod=64QAM' : 'ch=PUSCH;bw=20;mod=64QAM;rb_start=0;rb_num=100';
    if (u === 'NR5G') return isTx ? 'dir=UL;ch=PUSCH;bw=20;scs=30;mod=64QAM;rb_num=51' : 'ch=PUSCH;bw=20;scs=30;mod=64QAM;rb_start=0;rb_num=51';
    if (u === 'BT') return isTx ? 'mode=LE1M;payload=PRBS9' : 'mode=LE1M';
    if (u === 'GPRF') return isTx ? 'offset_hz=0' : 'mode=CONT';
    if (u === 'ZIGB') return 'max_evm_pct=35;max_freq_err_hz=98000';
    return isTx ? 'std=11ax;bw=20;mcs=7' : 'mode=AUTO;bw=20';
  }

  function stdSupportsMaskStitch(std) {
    const u = String(std || '').toUpperCase();
    if (state.info && Array.isArray(state.info.standards)) {
      const found = state.info.standards.find((s) => s.prefix === u);
      if (found && found.has_stitched_mask !== undefined) return Boolean(found.has_stitched_mask);
    }
    return u === 'WIFI' || u === 'LTE' || u === 'NR5G';
  }

  function snapStandardBw(std, approxMhz, scsStr) {
    const u = String(std || '').toUpperCase();
    if (u === 'LTE') {
      return LTE_BWS.reduce((best, r) =>
        Math.abs(Number(r.bw) - approxMhz) < Math.abs(Number(best.bw) - approxMhz) ? r : best
      ).bw;
    }
    if (u === 'NR5G') {
      const list = NR_FR1_GRIDS[String(scsStr || '30')] || NR_FR1_GRIDS['30'];
      const best = list.reduce((acc, r) => Math.abs(r[0] - approxMhz) < Math.abs(acc[0] - approxMhz) ? r : acc);
      return String(best[0]);
    }
    const wBws = [20, 40, 80, 160, 320];
    return String(wBws.reduce((acc, b) => Math.abs(b - approxMhz) < Math.abs(acc - approxMhz) ? b : acc));
  }

  const UL_CH_ALIASES = new Set(['PUSCH', 'ULSCH', 'PUCCH', 'PRACH', 'RACH', 'SRS']);
  const isPuschCh = (ch) => !ch || ch === 'PUSCH' || ch === 'ULSCH';
  const isPrachCh = (ch) => ch === 'PRACH' || ch === 'RACH';
  const isDlCh = (ch) => ch === 'PDSCH' || ch === 'DL' || ch.startsWith('ETM') || ch.startsWith('NR-FR1-TM');
  const isDlPreset = (pr) => /^(?:ETM|NR-FR1-TM|DL_|R\.)/.test(pr);

  function val1cc(pm, key, fallback) {
    if (pm && pm[key] !== undefined && pm[key] !== '') return pm[key];
    const is1cc = ['1CC', 'OFF', '0', 'FALSE'].includes(String((pm && pm.ca) || '').trim().toUpperCase());
    if (pm && !is1cc && pm[`cc0.${key}`] !== undefined && pm[`cc0.${key}`] !== '') return pm[`cc0.${key}`];
    return fallback;
  }

  const is2ccMode = (obj) => ['2CC', 'ON', '2', '1', 'TRUE'].includes(String((obj && obj.ca) || '').trim().toUpperCase());
  const stripCcPrefixes = (obj) => { Object.keys(obj).forEach((k) => { if (/^cc[0-7]\./i.test(k)) delete obj[k]; }); };

  function canonicalize1ccKeys(obj) {
    const isExp1cc = ['1CC', 'OFF', '0', 'FALSE'].includes(String(obj.ca || '').trim().toUpperCase());
    if (!isExp1cc) {
      Object.keys(obj).forEach((k) => {
        if (/^cc0\./i.test(k)) {
          const base = k.slice(4);
          if (obj[base] === undefined || obj[base] === '') obj[base] = obj[k];
        }
      });
    }
    stripCcPrefixes(obj);
  }

  function isDlComponent(pm, pfx, isExp1cc) {
    const pick = (k) => {
      if (pfx) return (pm[`${pfx}${k}`] !== undefined && pm[`${pfx}${k}`] !== '') ? pm[`${pfx}${k}`] : (pm[k] ?? '');
      return (pm[k] !== undefined && pm[k] !== '') ? pm[k] : (!isExp1cc ? (pm[`cc0.${k}`] ?? '') : '');
    };
    const dir = String(pick('dir') || '').trim().toUpperCase();
    const ch = String(pick('ch') || '').trim().toUpperCase();
    const pr = String(pick('preset') || '').trim().toUpperCase();
    if (dir === 'DL' || dir === 'DOWNLINK' || isDlCh(ch)) return true;
    if (dir === 'UL' || dir === 'UPLINK' || UL_CH_ALIASES.has(ch)) return false;
    return isDlPreset(pr);
  }

  function isDlConfig(pm) {
    if (!pm) return false;
    const caU = String(pm.ca || '').trim().toUpperCase();
    if (['2CC', 'ON', '2', '1', 'TRUE'].includes(caU)) {
      return isDlComponent(pm, 'cc0.', false) || isDlComponent(pm, 'cc1.', false);
    }
    return isDlComponent(pm, '', ['1CC', 'OFF', '0', 'FALSE'].includes(caU));
  }

  const isDlForPrefix = (pm, pfx) => pfx ? isDlComponent(pm, pfx, false) : isDlConfig(pm);

  function presetField(std, pm, pfx, key) {
    const pr = String((pfx ? (pm[`${pfx}preset`] || pm.preset) : val1cc(pm, 'preset', '')) || '').trim().toUpperCase();
    if (!pr || pr === 'NONE' || pr === 'CUSTOM') return undefined;
    const list = String(std || '').toUpperCase() === 'LTE' ? [...LTE_UL_PRESETS, ...LTE_DL_PRESETS] : [...NR_UL_PRESETS, ...NR_DL_PRESETS];
    const hit = list.find((x) => x[0] === pr);
    return hit && hit[2] ? hit[2][key] : undefined;
  }

  function materialize2ccPresetGrids(u, next, allocMode = '') {
    ['cc0.', 'cc1.'].forEach((p) => {
      ['bw', ...(u === 'NR5G' ? ['scs'] : [])].forEach((k) => {
        if (!next[`${p}${k}`] && !next[k]) { const pv = presetField(u, next, p, k); if (pv) next[`${p}${k}`] = pv; }
      });
      const pr = String(next[`${p}preset`] || next.preset || '').trim().toUpperCase();
      const wantAlloc = allocMode === 'DL' ? isDlPreset(pr) : (allocMode === 'UL' && Boolean(pr && pr !== 'NONE' && pr !== 'CUSTOM' && !isDlPreset(pr)));
      if (!wantAlloc) return;
      if (!next[`${p}mod`] && !next.mod && !next[`${p}mcs`] && !next.mcs) {
        const pm = presetField(u, next, p, 'mod'), pc = presetField(u, next, p, 'mcs');
        if (pm) next[`${p}mod`] = pm; if (pc) next[`${p}mcs`] = pc;
      }
      if (u === 'LTE' && !next[`${p}rb_num`] && !next.rb_num && !next[`${p}rb_len`] && !next.rb_len) {
        const prb = presetField('LTE', next, p, 'rb_num');
        if (prb) {
          const maxRb = lteMaxRb(next[`${p}bw`] || next.bw || '20'), rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(next[`${p}rb_start`] ?? next.rb_start ?? '0', 10) || 0));
          next[`${p}rb_num`] = String(Math.max(1, Math.min(Math.max(1, maxRb - rb0), parseInt(prb, 10) || 1)));
        }
      }
    });
  }

  function expandPresetFields(std, pm) {
    if (!pm || is2ccMode(pm)) return Object.assign({}, pm || {});
    const isExp1cc = ['1CC', 'OFF', '0', 'FALSE'].includes(String(pm.ca || '').trim().toUpperCase());
    const pick = (k) => (pm[k] !== undefined && pm[k] !== '') ? pm[k] : (!isExp1cc ? pm[`cc0.${k}`] : undefined);
    const pr = String(pick('preset') || '').toUpperCase();
    if (!pr || pr === 'NONE' || pr === 'CUSTOM') return Object.assign({}, pm);
    const u = String(std || '').toUpperCase();
    const hit = (u === 'LTE' ? [...LTE_UL_PRESETS, ...LTE_DL_PRESETS] : [...NR_UL_PRESETS, ...NR_DL_PRESETS]).find((x) => x[0] === pr);
    if (!hit || !hit[2]) return Object.assign({}, pm);
    const base = Object.assign({}, hit[2]);
    Object.keys(base).forEach((k) => { const v = pick(k); if (v !== undefined && v !== '') base[k] = v; });
    if (!pick('rb_num') && pick('rb_len')) base.rb_num = pick('rb_len');
    const merged = Object.assign(base, pm);
    if (!pick('rb_num') && pick('rb_len')) { delete merged.rb_len; delete merged['cc0.rb_len']; }
    const rawDirU = String(pick('dir') || '').trim().toUpperCase(), rawCh = String(pick('ch') || '').trim().toUpperCase();
    if (!rawDirU && UL_CH_ALIASES.has(rawCh)) merged.dir = 'UL';
    else if ((rawDirU === 'UL' || rawDirU === 'UPLINK') && !rawCh && isDlCh(String(merged.ch || '').toUpperCase())) merged.ch = 'PUSCH';
    else if (rawDirU === 'DL' || rawDirU === 'DOWNLINK' || isDlCh(rawCh)) {
      merged.dir = 'DL'; if (!rawCh || UL_CH_ALIASES.has(rawCh)) merged.ch = 'PDSCH'; delete merged.tp;
    }
    if (isDlConfig(merged)) { delete merged.tp; delete merged['cc0.tp']; }
    const effMcs = pick('mcs');
    if (effMcs !== undefined && effMcs !== '' && !pick('mod')) {
      merged.mod = u === 'LTE' ? lteMcsToMod(effMcs, isDlConfig(merged) ? 'DL' : 'UL') : nrMcsToMod(effMcs);
    }
    const chU = String(val1cc(merged, 'ch', 'PUSCH')).trim().toUpperCase();
    if (isPrachCh(chU)) {
      ['rb_start', 'rb_num', 'rb_len', 'cc0.rb_start', 'cc0.rb_num', 'cc0.rb_len'].forEach((k) => delete merged[k]);
    } else if (!pick('rb_num') && !pick('rb_len')) {
      const maxRb = u === 'LTE' ? lteMaxRb(val1cc(merged, 'bw', '20')) : nrGridInfo(val1cc(merged, 'bw', 20), val1cc(merged, 'scs', '30'))[1];
      const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(val1cc(merged, 'rb_start', '0'), 10) || 0)), rem = Math.max(1, maxRb - rb0);
      if (chU === 'PUCCH') merged.rb_num = '1';
      else if (chU === 'SRS') merged.rb_num = u === 'NR5G' ? String(Math.max(4, Math.floor(rem / 4) * 4)) : String(Math.min(rem, parseInt(merged.rb_num, 10) || rem));
      else {
        const keepNrTm1Rb = u === 'NR5G' && isDlConfig(merged) && (pr === 'NR-FR1-TM2' || pr === 'NR-FR1-TM2A') && !pick('bw') && !pick('scs') && !pick('rb_start');
        let n = u === 'NR5G' ? (keepNrTm1Rb ? (parseInt(merged.rb_num, 10) || 1) : rem) : Math.min(rem, parseInt(merged.rb_num, 10) || rem);
        if (!isDlConfig(merged) && (u === 'LTE' || isNrDftsOfdm(merged))) n = largest235SmoothLe(n);
        merged.rb_num = String(n);
      }
    }
    return merged;
  }

  function sanitizeSavedMaskParams(rawSaved, ui) {
    const cleaned = Object.assign({}, rawSaved || {});
    const uiPreset = String(ui.preset || '').toUpperCase();
    const has1ccPreset = Boolean(uiPreset && uiPreset !== 'NONE' && uiPreset !== 'CUSTOM');
    const explicit1cc = ['1CC', 'OFF', '0', 'FALSE'].includes(String(ui.ca || '').toUpperCase());
    if (has1ccPreset || explicit1cc) {
      if (['2CC', 'ON', '2', '1', 'TRUE'].includes(String(cleaned.ca || '').toUpperCase())) {
        delete cleaned.ca;
      }
      Object.keys(cleaned).forEach((k) => {
        if (/^cc[0-7]\./i.test(k)) delete cleaned[k];
      });
    }
    return { cleaned, has1ccPreset };
  }

  function resolveMaskStitchPlan(std, uiParams, instState) {
    const u = String(std || '').toUpperCase();
    const rawSaved = (instState && instState.standard_params && instState.standard_params[u]) || {};
    const ui = Object.assign({}, uiParams || {});
    const { cleaned: saved, has1ccPreset } = sanitizeSavedMaskParams(rawSaved, ui);
    const merged = expandPresetFields(u, Object.assign({}, saved, ui));
    const params = Object.assign({}, ui);
    if (has1ccPreset && !params.ca &&
        ['2CC', 'ON', '2', '1', 'TRUE'].includes(String(rawSaved.ca || '').toUpperCase())) {
      params.ca = '1CC';
    }

    const is2cc = is2ccMode(merged);
    const effBwKey = val1cc(merged, 'bw', ''), effPreset = val1cc(merged, 'preset', ''), effScs = val1cc(merged, 'scs', '30');

    let hintMhz = instState && instState.vsa ? instState.vsa.bandwidth_hz / 1e6 : 20;
    const wf = instState && instState.loaded_waveform;
    if (wf && wf.occupied_bw_hz > 0 && String(wf.standard || '').toUpperCase().startsWith(u)) {
      hintMhz = wf.occupied_bw_hz / 0.92e6;
    }
    if (!is2cc && !effBwKey && (!effPreset || String(effPreset).toUpperCase() === 'NONE')) {
      params.bw = snapStandardBw(u, hintMhz, effScs);
    }

    let carrierBwMhz = Number(params.bw || effBwKey || 0);
    if (is2cc) {
      carrierBwMhz = Number(merged['cc0.bw'] || merged.bw || presetField(u, merged, 'cc0.', 'bw') || 20) +
        Number(merged['cc1.bw'] || merged.bw || presetField(u, merged, 'cc1.', 'bw') || 20);
    } else if (!(carrierBwMhz > 0)) {
      carrierBwMhz = Number(snapStandardBw(u, hintMhz, effScs));
    }

    let spanHz = Math.max(80e6, carrierBwMhz * 4.0e6);
    if (u === 'LTE') spanHz = Math.max(70e6, carrierBwMhz * 3.5e6);
    if (u === 'NR5G') spanHz = Math.max(80e6, carrierBwMhz * 3.6e6);
    return { params, spanHz: Math.min(1.2e9, spanHz), rbwHz: carrierBwMhz <= 3 ? 30e3 : 100e3 };
  }

  function recommendedVsaSettings(std, rawPm) {
    const u = String(std || '').toUpperCase(), pm = expandPresetFields(u, rawPm), is2cc = is2ccMode(pm);
    if (u === 'LTE') {
      if (is2cc) return { srMhz: 61.44, bwMhz: 50, timeMs: 2.0 };
      const bw = Number(val1cc(pm, 'bw', 20));
      const isLong = isPrachCh(String(val1cc(pm, 'ch', 'PUSCH')).toUpperCase()) || String(val1cc(pm, 'duplex', '')).toUpperCase() === 'TDD';
      return { srMhz: 30.72, bwMhz: Math.max(20, bw), timeMs: isLong ? 2.5 : 2.0 };
    }
    if (u === 'NR5G') {
      if (is2cc) {
        const agg = Number(pm['cc0.bw'] || pm.bw || presetField('NR5G', pm, 'cc0.', 'bw') || 20) +
          Number(pm['cc1.bw'] || pm.bw || presetField('NR5G', pm, 'cc1.', 'bw') || 20);
        const sr = agg <= 55 ? 61.44 : agg <= 110 ? 122.88 : 245.76;
        return { srMhz: sr, bwMhz: Math.min(sr, Math.max(25, Math.round(agg * 1.1))), timeMs: 1.5 };
      }
      const g = nrGridInfo(val1cc(pm, 'bw', 20), val1cc(pm, 'scs', '30'));
      return { srMhz: Math.max(30.72, g[2]), bwMhz: Math.max(20, g[0]), timeMs: isPrachCh(String(val1cc(pm, 'ch', 'PUSCH')).toUpperCase()) ? 2.2 : 1.5 };
    }
    return null;
  }

  function largest235SmoothLe(n) {
    for (let v = Math.max(1, Math.floor(n)); v >= 1; --v) {
      let x = v;
      while (x % 2 === 0) x /= 2; while (x % 3 === 0) x /= 3; while (x % 5 === 0) x /= 5;
      if (x === 1) return v;
    }
    return 1;
  }

  function nrValidPrachFormats(scsStr, maxRb) {
    const rbBwKhz = Math.max(15, Number(scsStr) || 30) * 12;
    const all = ['0', '1', '2', '3', 'A1', 'A2', 'A3', 'B1', 'B4', 'C0', 'C2'];
    return all.filter((f) => {
      if (f === '0' || f === '1' || f === '2') return Math.ceil(1080 / rbBwKhz) <= maxRb;
      if (f === '3') return Math.ceil(4320 / rbBwKhz) <= maxRb;
      return 12 <= maxRb;
    });
  }

  function isNrDftsOfdm(pm, pfx = '') {
    if (!pm || isDlForPrefix(pm, pfx)) return false;
    const pick = (k) => pfx ? ((pm[`${pfx}${k}`] !== undefined && pm[`${pfx}${k}`] !== '') ? pm[`${pfx}${k}`] : (pm[k] ?? '')) : val1cc(pm, k, '');
    const prU = String(pick('preset') || '').trim().toUpperCase();
    const prHit = prU ? NR_UL_PRESETS.find((x) => x[0] === prU) : null;
    let dfts = Boolean(prHit && prHit[2] && prHit[2].tp === '1');
    const tp = String(pick('tp') || '').trim().toUpperCase();
    if (['1', 'ON', 'TRUE', 'DFTSOFDM'].includes(tp)) dfts = true;
    else if (['0', 'OFF', 'FALSE', 'CPOFDM'].includes(tp)) dfts = false;
    const wf = String(pick('waveform') || '').trim().toUpperCase();
    if (['DFTS', 'DFT-S-OFDM', 'DFTSOFDM'].includes(wf)) dfts = true;
    else if (['CP', 'CPOFDM', 'CP-OFDM'].includes(wf)) dfts = false;
    if (String(pick('mod') || '').trim().toUpperCase().replace(/[^A-Z0-9]/g, '') === 'PI2BPSK') dfts = true;
    else if (prHit && prHit[2] && prHit[2].mod === 'PI2BPSK' && !pick('mod') && !pick('mcs')) dfts = true;
    return dfts;
  }

  function clampNrSubchannelRb(next, maxRb, isDl) {
    const p1 = (k) => val1cc(next, k, undefined);
    const ch = String(p1('ch') || 'PUSCH').toUpperCase();
    const rawStart = p1('rb_start');
    const rawNum = p1('rb_num');
    const rawPf = p1('pucch_fmt');
    delete next['cc0.rb_start'];
    delete next['cc0.rb_num'];
    if (ch === 'SRS') {
      const rb0 = Math.max(0, Math.min(Math.max(0, maxRb - 4), parseInt(rawStart || '0', 10) || 0));
      next.rb_start = String(rb0);
      const maxSrs = Math.max(4, Math.floor((maxRb - rb0) / 4) * 4);
      const raw = parseInt(rawNum ?? String(maxSrs), 10) || maxSrs;
      next.rb_num = String(Math.max(4, Math.min(maxSrs, Math.floor(raw / 4) * 4)));
      return;
    }
    const rb0 = Math.max(0, Math.min(maxRb - 1, parseInt(rawStart || '0', 10) || 0));
    next.rb_start = String(rb0);
    const rem = Math.max(1, maxRb - rb0);
    if (ch === 'PUCCH') {
      const pf = parseInt(rawPf ?? '2', 10) || 0;
      const cap = (pf === 2 || pf === 3) ? Math.min(16, rem) : 1;
      const cur = Math.max(1, Math.min(cap, parseInt(rawNum ?? String(cap), 10) || 1));
      next.rb_num = String(pf === 3 ? largest235SmoothLe(cur) : cur);
      return;
    }
    const cur = Math.max(1, Math.min(rem, parseInt(rawNum ?? String(rem), 10) || rem));
    const isDfts = !isDl && isNrDftsOfdm(next);
    next.rb_num = String(isDfts ? largest235SmoothLe(cur) : cur);
  }

  function applyNrGridResize(next, pfx, isDl) {
    const p1 = (k) => pfx ? ((next[`${pfx}${k}`] !== undefined && next[`${pfx}${k}`] !== '') ? next[`${pfx}${k}`] : (next[k] || presetField('NR5G', next, pfx, k))) : val1cc(next, k, undefined);
    const scs = p1('scs') || '30';
    const g = nrGridInfo(p1('bw') || 20, scs);
    const chU = String(p1('ch') || '').toUpperCase();
    next[`${pfx}bw`] = String(g[0]);
    delete next[`${pfx}prach_rb_offset`];
    if (pfx && next.prach_rb_offset !== undefined && (parseInt(next.prach_rb_offset, 10) || 0) >= g[1]) delete next.prach_rb_offset;
    if (!pfx) { delete next['cc0.rb_start']; delete next['cc0.rb_num']; }
    if (!pfx && isPrachCh(chU)) {
      delete next.rb_start; delete next.rb_num;
      const valid = nrValidPrachFormats(scs, g[1]);
      if (valid.length && !valid.includes(String(p1('prach_fmt') || 'A1').toUpperCase())) {
        next.prach_fmt = valid.includes('A1') ? 'A1' : valid[0];
        delete next.prach_root; delete next.prach_ncs;
      }
      return;
    }
    next[`${pfx}rb_start`] = '0';
    if (!pfx && chU === 'PUCCH') {
      const pf = parseInt(p1('pucch_fmt') || '2', 10) || 0;
      const rawN = (pf === 2 || pf === 3) ? Math.min(4, g[1]) : 1;
      next.rb_num = String(pf === 3 ? largest235SmoothLe(rawN) : rawN);
    } else if (!pfx && chU === 'SRS') {
      next.rb_num = String(Math.max(4, Math.floor(g[1] / 4) * 4));
    } else {
      const wantSmooth = !isDl && isNrDftsOfdm(next, pfx);
      next[`${pfx}rb_num`] = String(wantSmooth ? largest235SmoothLe(g[1]) : g[1]);
    }
  }

  function snapUlSmoothRbs(u, next) {
    const is2cc = is2ccMode(next);
    const isExp1cc = ['1CC', 'OFF', '0', 'FALSE'].includes(String(next.ca || '').trim().toUpperCase());
    const chU = String(val1cc(next, 'ch', 'PUSCH') || 'PUSCH').trim().toUpperCase();
    const rbKey = (next.rb_num !== undefined && next.rb_num !== '') ? 'rb_num'
      : (!isExp1cc && next['cc0.rb_num'] !== undefined && next['cc0.rb_num'] !== '' ? 'cc0.rb_num' : '');
    const snapKey = (k) => { if (next[k]) next[k] = String(largest235SmoothLe(parseInt(next[k], 10) || 1)); };
    if (u === 'LTE') {
      if (is2cc) {
        const ul0 = !isDlComponent(next, 'cc0.', false), ul1 = !isDlComponent(next, 'cc1.', false);
        if (ul0) snapKey('cc0.rb_num');
        if (ul1) snapKey('cc1.rb_num');
        if ((ul0 && !next['cc0.rb_num']) || (ul1 && !next['cc1.rb_num'])) snapKey('rb_num');
      } else if (!isDlConfig(next) && isPuschCh(chU) && rbKey) snapKey(rbKey);
    } else if (u === 'NR5G') {
      if (is2cc) {
        const d0 = isNrDftsOfdm(next, 'cc0.'), d1 = isNrDftsOfdm(next, 'cc1.');
        if (d0) { snapKey('cc0.rb_num'); if (String(next['cc0.dmrs_type'] || '') === '2') delete next['cc0.dmrs_type']; }
        if (d1) { snapKey('cc1.rb_num'); if (String(next['cc1.dmrs_type'] || '') === '2') delete next['cc1.dmrs_type']; }
        if ((d0 && !next['cc0.rb_num']) || (d1 && !next['cc1.rb_num'])) snapKey('rb_num');
        if ((d0 || d1) && String(next.dmrs_type || '') === '2') delete next.dmrs_type;
      } else if (!isDlConfig(next) && isPuschCh(chU) && isNrDftsOfdm(next)) {
        if (rbKey) snapKey(rbKey);
        if (String(next.dmrs_type || '') === '2') delete next.dmrs_type;
        if (String(next['cc0.dmrs_type'] || '') === '2') delete next['cc0.dmrs_type'];
      }
    }
  }

  function clearRxDlFields(u, next) {
    if (!isDlConfig(next)) return;
    const is2cc = is2ccMode(next);
    if (is2cc) materialize2ccPresetGrids(u, next, 'DL');
    ['dir', 'cc0.dir', 'cc1.dir'].forEach((k) => delete next[k]);
    if (isDlCh(String(next.ch || '').trim().toUpperCase())) { if (is2cc) delete next.ch; else next.ch = 'PUSCH'; }
    ['cc0.ch', 'cc1.ch'].forEach((k) => { if (isDlCh(String(next[k] || '').trim().toUpperCase())) delete next[k]; });
    if (isDlPreset(String(next.preset || '').trim().toUpperCase())) { if (is2cc) delete next.preset; else next.preset = 'NONE'; }
    ['cc0.preset', 'cc1.preset'].forEach((k) => { if (isDlPreset(String(next[k] || '').trim().toUpperCase())) delete next[k]; });
    snapUlSmoothRbs(u, next);
  }

  Object.assign(A, {
    LTE_BWS, NR_FR1_GRIDS, LTE_UL_PRESETS, LTE_DL_PRESETS, NR_UL_PRESETS, NR_DL_PRESETS, parseKvString, serializeKvMap,
    lteMaxRb, nrGridInfo, lteMcsToMod, nrMcsToMod, lteModToMcs, nrModToMcs, stdPlaceholder, stdSupportsMaskStitch, val1cc,
    is2ccMode, stripCcPrefixes, canonicalize1ccKeys, isPuschCh, isPrachCh, isDlCh, isDlPreset, isDlComponent, isDlConfig,
    isDlForPrefix, presetField, materialize2ccPresetGrids, expandPresetFields, resolveMaskStitchPlan, recommendedVsaSettings,
    largest235SmoothLe, isNrDftsOfdm, snapUlSmoothRbs, clearRxDlFields, nrValidPrachFormats, clampNrSubchannelRb, applyNrGridResize
  });
})();
