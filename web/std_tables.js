(() => {
  'use strict';
  const A = window.AstrolabeApp;
  const { state } = A;

  const LTE_BWS = [
    { bw: '1.4', nrb: 6, srMhz: 1.92 },
    { bw: '3', nrb: 15, srMhz: 3.84 },
    { bw: '5', nrb: 25, srMhz: 7.68 },
    { bw: '10', nrb: 50, srMhz: 15.36 },
    { bw: '15', nrb: 75, srMhz: 30.72 },
    { bw: '20', nrb: 100, srMhz: 30.72 }
  ];

  // Exact 3GPP TS 38.101-1 Table 5.3.2-1 FR1 N_RB map keyed by SCS (kHz).
  const NR_FR1_GRIDS = {
    '15': [
      [5, 25, 7.68], [10, 52, 15.36], [15, 79, 23.04], [20, 106, 30.72],
      [25, 133, 30.72], [30, 160, 30.72], [40, 216, 61.44], [50, 270, 61.44]
    ],
    '30': [
      [5, 11, 7.68], [10, 24, 15.36], [15, 38, 30.72], [20, 51, 30.72],
      [25, 65, 30.72], [30, 78, 30.72], [35, 92, 61.44], [40, 106, 61.44],
      [50, 133, 61.44], [60, 162, 61.44], [70, 189, 122.88], [80, 217, 122.88],
      [90, 245, 122.88], [100, 273, 122.88]
    ],
    '60': [
      [10, 11, 15.36], [15, 18, 30.72], [20, 24, 30.72], [25, 31, 30.72],
      [30, 38, 61.44], [40, 51, 61.44], [50, 65, 61.44], [60, 79, 61.44],
      [70, 93, 122.88], [80, 107, 122.88], [90, 121, 122.88], [100, 135, 122.88]
    ]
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
    ['ETM_2', 'E-TM 2 (20M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '20', mod: '64QAM', mcs: '20', rb_start: '0', rb_num: '100' }],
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
    ['UL_DFT_PI2BPSK', 'DFT-s-OFDM 20M π/2-BPSK', { dir: 'UL', ch: 'PUSCH', bw: '20', scs: '30', tp: '1', mod: 'PI2BPSK', mcs: '2', rb_start: '0', rb_num: '51' }],
    ['UL_DFT_64QAM', 'DFT-s-OFDM 50M 64QAM', { dir: 'UL', ch: 'PUSCH', bw: '50', scs: '30', tp: '1', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '133' }],
    ['UL_CP_256QAM', 'CP-OFDM 100M/30k 256QAM', { dir: 'UL', ch: 'PUSCH', bw: '100', scs: '30', tp: '0', mod: '256QAM', mcs: '25', rb_start: '0', rb_num: '273' }]
  ];

  const NR_DL_PRESETS = [
    ['DL_RMC_20M', 'DL RMC 20M/30k 64QAM', { dir: 'DL', ch: 'PDSCH', bw: '20', scs: '30', mod: '64QAM', mcs: '17', rb_start: '0', rb_num: '51' }],
    ['DL_RMC_100M', 'DL RMC 100M/30k 256QAM', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '256QAM', mcs: '24', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM1.1', 'NR-FR1-TM1.1 (100M QPSK)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM1.2', 'NR-FR1-TM1.2 (100M QPSK Boost)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: 'QPSK', mcs: '4', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM2', 'NR-FR1-TM2 (100M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM2A', 'NR-FR1-TM2a (100M 256QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '256QAM', mcs: '25', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM3.1', 'NR-FR1-TM3.1 (100M 64QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '64QAM', mcs: '18', rb_start: '0', rb_num: '273' }],
    ['NR-FR1-TM3.1A', 'NR-FR1-TM3.1a (100M 256QAM)', { dir: 'DL', ch: 'PDSCH', bw: '100', scs: '30', mod: '256QAM', mcs: '25', rb_start: '0', rb_num: '273' }]
  ];

  function parseKvString(raw) {
    const out = {};
    const s = (raw || '').trim();
    if (!s) return out;
    s.split(';').forEach((part) => {
      const eq = part.indexOf('=');
      if (eq > 0) {
        const k = part.slice(0, eq).trim();
        const v = part.slice(eq + 1).trim();
        if (k) out[k] = v;
      }
    });
    return out;
  }

  function serializeKvMap(mapObj) {
    return Object.entries(mapObj)
      .filter(([k, v]) => k && v !== undefined && v !== null && String(v).trim() !== '')
      .map(([k, v]) => `${k}=${v}`)
      .join(';');
  }

  function lteMaxRb(bwStr) {
    const row = LTE_BWS.find((x) => Math.abs(Number(x.bw) - Number(bwStr)) < 0.15);
    return row ? row.nrb : 100;
  }

  function nrGridInfo(bwVal, scsStr) {
    const list = NR_FR1_GRIDS[String(scsStr)] || NR_FR1_GRIDS['30'];
    const numBw = Number(bwVal);
    return list.find((r) => r[0] === numBw) || list.find((r) => r[0] === 20) || list[0];
  }

  function lteMcsToMod(mcsVal) {
    const m = Math.max(0, Math.min(28, parseInt(mcsVal, 10) || 0));
    return m <= 9 ? 'QPSK' : (m <= 16 ? '16QAM' : (m <= 24 ? '64QAM' : '256QAM'));
  }

  function nrMcsToMod(mcsVal) {
    const m = Math.max(0, Math.min(27, parseInt(mcsVal, 10) || 0));
    return m <= 4 ? 'QPSK' : (m <= 10 ? '16QAM' : (m <= 19 ? '64QAM' : '256QAM'));
  }

  function lteModToMcs(modStr) {
    const u = String(modStr || '').toUpperCase();
    if (u === 'QPSK') return '4';
    if (u === '16QAM') return '12';
    if (u === '256QAM') return '26';
    return '20';
  }

  function nrModToMcs(modStr) {
    const u = String(modStr || '').toUpperCase();
    if (u === 'PI2BPSK') return '2';
    if (u === 'QPSK') return '4';
    if (u === '16QAM') return '8';
    if (u === '256QAM') return '25';
    return '17';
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

  function expandPresetFields(std, pm) {
    if (!pm) return {};
    const is2cc = ['2CC', 'ON', '2', '1', 'TRUE'].includes(String(pm.ca || '').toUpperCase());
    const pr = String(pm.preset || pm['cc0.preset'] || '').toUpperCase();
    if (is2cc || !pr || pr === 'NONE' || pr === 'CUSTOM') return Object.assign({}, pm);
    const u = String(std || '').toUpperCase();
    const list = u === 'LTE' ? [...LTE_UL_PRESETS, ...LTE_DL_PRESETS] : [...NR_UL_PRESETS, ...NR_DL_PRESETS];
    const hit = list.find((x) => x[0] === pr);
    return (hit && hit[2]) ? Object.assign({}, hit[2], pm) : Object.assign({}, pm);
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

    const is2cc = ['2CC', 'ON', '2', '1', 'TRUE'].includes(String(merged.ca || '').toUpperCase());
    const effBwKey = merged.bw || merged['cc0.bw'];
    const effPreset = merged.preset || merged['cc0.preset'];
    const effScs = merged.scs || merged['cc0.scs'] || '30';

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
      carrierBwMhz = Number(merged['cc0.bw'] || merged.bw || 20) + Number(merged['cc1.bw'] || merged.bw || 20);
    } else if (!(carrierBwMhz > 0)) {
      carrierBwMhz = Number(snapStandardBw(u, hintMhz, effScs));
    }

    let spanHz = Math.max(80e6, carrierBwMhz * 4.0e6);
    if (u === 'LTE') spanHz = Math.max(70e6, carrierBwMhz * 3.5e6);
    if (u === 'NR5G') spanHz = Math.max(80e6, carrierBwMhz * 3.6e6);
    return { params, spanHz: Math.min(1.2e9, spanHz), rbwHz: carrierBwMhz <= 3 ? 30e3 : 100e3 };
  }

  function recommendedVsaSettings(std, rawPm) {
    const u = String(std || '').toUpperCase();
    const pm = expandPresetFields(u, rawPm);
    const is2cc = ['2CC', 'ON', '2', '1', 'TRUE'].includes(String(pm.ca || '').toUpperCase());
    if (u === 'LTE') {
      if (is2cc) return { srMhz: 61.44, bwMhz: 50, timeMs: 2.0 };
      const bw = Number(pm.bw || pm['cc0.bw'] || 20);
      const isLong = String(pm.ch || 'PUSCH').toUpperCase() === 'PRACH' || String(pm.duplex || '').toUpperCase() === 'TDD';
      return { srMhz: 30.72, bwMhz: Math.max(20, bw), timeMs: isLong ? 2.5 : 2.0 };
    }
    if (u === 'NR5G') {
      if (is2cc) {
        const agg = Number(pm['cc0.bw'] || pm.bw || 20) + Number(pm['cc1.bw'] || pm.bw || 20);
        const sr = agg <= 55 ? 61.44 : agg <= 110 ? 122.88 : 245.76;
        return { srMhz: sr, bwMhz: Math.min(sr, Math.max(25, Math.round(agg * 1.1))), timeMs: 1.5 };
      }
      const g = nrGridInfo(pm.bw || pm['cc0.bw'] || 20, pm.scs || pm['cc0.scs'] || '30');
      const isPrach = String(pm.ch || 'PUSCH').toUpperCase() === 'PRACH';
      return { srMhz: Math.max(30.72, g[2]), bwMhz: Math.max(20, g[0]), timeMs: isPrach ? 2.2 : 1.5 };
    }
    return null;
  }

  Object.assign(A, {
    LTE_BWS, NR_FR1_GRIDS, LTE_UL_PRESETS, LTE_DL_PRESETS, NR_UL_PRESETS, NR_DL_PRESETS,
    parseKvString, serializeKvMap, lteMaxRb, nrGridInfo, lteMcsToMod, nrMcsToMod,
    lteModToMcs, nrModToMcs, stdPlaceholder, stdSupportsMaskStitch, expandPresetFields,
    resolveMaskStitchPlan, recommendedVsaSettings
  });
})();
