#!/usr/bin/env python3
"""Independent zero-dependency pure-Python 3GPP TS 36.211 / TS 38.211 reference models."""

from __future__ import annotations

import cmath
import math
from typing import Sequence


def fft_radix2_3gpp(buf: Sequence[complex], inverse: bool = False) -> list[complex]:
    n = len(buf)
    if n <= 1:
        return list(buf)
    if n & (n - 1):
        raise ValueError(f"fft_radix2_3gpp requires power-of-2 length, got {n}")
    out = list(buf)
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            out[i], out[j] = out[j], out[i]
    length = 2
    sign = 1.0 if inverse else -1.0
    while length <= n:
        half = length >> 1
        ang = sign * 2.0 * math.pi / length
        w_step = complex(math.cos(ang), math.sin(ang))
        for start in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(half):
                u = out[start + k]
                v = out[start + k + half] * w
                out[start + k] = u + v
                out[start + k + half] = u - v
                w *= w_step
        length <<= 1
    if inverse:
        inv_n = 1.0 / n
        out = [z * inv_n for z in out]
    return out


def gold_sequence_3gpp(c_init: int, length: int, skip: int = 0) -> list[int]:
    n_c = 1600
    tot = n_c + skip + length
    x1 = [0] * (tot + 31)
    x2 = [0] * (tot + 31)
    x1[0] = 1
    for i in range(31):
        x2[i] = (c_init >> i) & 1
    for n in range(tot):
        x1[n + 31] = (x1[n + 3] + x1[n]) & 1
        x2[n + 31] = (x2[n + 3] + x2[n + 2] + x2[n + 1] + x2[n]) & 1
    return [(x1[n + n_c + skip] ^ x2[n + n_c + skip]) for n in range(length)]


def gold_qpsk_3gpp(c_init: int, sym_offset: int, sym_count: int) -> list[complex]:
    bits = gold_sequence_3gpp(c_init, 2 * sym_count, skip=2 * sym_offset)
    inv_s2 = 1.0 / math.sqrt(2.0)
    return [
        complex((1.0 - 2.0 * bits[2 * i]) * inv_s2, (1.0 - 2.0 * bits[2 * i + 1]) * inv_s2)
        for i in range(sym_count)
    ]


# TS 36.211 Table 5.5.1.2-1 / TS 38.211 Table 5.2.2.2-2 phi(n) for M_ZC = 12, u = 0, 1
PHI12_U = {
    0: [-1, 1, 3, -3, 3, 3, 1, 1, 3, 1, -3, 3],
    1: [1, 1, 3, 3, 3, -1, 1, -3, -3, 1, -3, 3],
}


def low_papr_seq_3gpp(m_sc: int, u: int, alpha_rad: float = 0.0) -> list[complex]:
    if m_sc == 12:
        phi = PHI12_U[u]
        return [cmath.exp(1j * (phi[n] * math.pi / 4.0 + alpha_rad * n)) for n in range(12)]

    def is_p(v: int) -> bool:
        return v >= 2 and all(v % d != 0 for d in range(2, int(math.isqrt(v)) + 1))

    n_zc = next(v for v in range(m_sc - 1, 1, -1) if is_p(v))
    q_bar = n_zc * (u + 1) / 31.0
    q = int(math.floor(q_bar + 0.5))  # v = 0 -> v * (-1)^floor(2*q_bar) == 0
    base = [cmath.exp(-1j * math.pi * q * m * (m + 1) / n_zc) for m in range(n_zc)]
    return [base[n % n_zc] * cmath.exp(1j * alpha_rad * n) for n in range(m_sc)]


# TS 36.212 Table 5.2.3.1-1 (20, A) Reed-Muller first 4 columns (A <= 4)
LTE_RM20_COLS4 = [
    (1, 1, 0, 0), (1, 1, 1, 0), (1, 0, 0, 1), (1, 0, 1, 1), (1, 1, 1, 1),
    (1, 1, 0, 0), (1, 0, 1, 0), (1, 0, 0, 1), (1, 1, 0, 1), (1, 0, 1, 1),
    (1, 0, 1, 0), (1, 1, 1, 0), (1, 0, 0, 1), (1, 1, 0, 1), (1, 0, 0, 0),
    (1, 1, 0, 0), (1, 1, 1, 0), (1, 0, 0, 1), (1, 1, 0, 1), (1, 0, 0, 0),
]


def synth_lte_pucch_f2_1p4m(
    cell_id: int = 1, rnti: int = 61, sf_idx: int = 2, uci4: int = 0b1011
) -> list[complex]:
    n_fft = 128
    cps = [10, 9, 9, 9, 9, 9, 9, 10, 9, 9, 9, 9, 9, 9]
    u = cell_id % 30
    cs_bits = gold_sequence_3gpp(cell_id, 112, skip=112 * (sf_idx % 10))
    alphas = [
        2.0 * math.pi * (sum(cs_bits[8 * l + i] << i for i in range(8)) % 12) / 12.0
        for l in range(14)
    ]
    o_bits = [(uci4 >> k) & 1 for k in range(4)]
    coded20 = [sum(o_bits[n] * LTE_RM20_COLS4[i][n] for n in range(4)) & 1 for i in range(20)]
    c_init = (((sf_idx % 10) + 1) * (2 * cell_id + 1) << 16) + rnti
    scr = [b ^ g for b, g in zip(coded20, gold_sequence_3gpp(c_init, 20))]
    inv_s2 = 1.0 / math.sqrt(2.0)
    d_syms = [
        complex((1 - 2 * scr[2 * m]) * inv_s2, (1 - 2 * scr[2 * m + 1]) * inv_s2)
        for m in range(10)
    ]

    dmrs_l = {1, 5, 8, 12}
    d_pos = 0
    out: list[complex] = []
    for l in range(14):
        seq = low_papr_seq_3gpp(12, u, alphas[l])
        scale = 1.0 + 0.0j if l in dmrs_l else d_syms[d_pos]
        if l not in dmrs_l:
            d_pos += 1
        bins = [0.0 + 0.0j] * n_fft
        sc_base = -36 + (60 if l >= 7 else 0)  # TS 36.211 §5.4.3 slot-1 PRB mirroring (PRB 0 -> PRB 5)
        for k in range(12):
            bins[(sc_base + k) % n_fft] = scale * seq[k]
        td = [z * math.sqrt(n_fft) for z in fft_radix2_3gpp(bins, inverse=True)]
        sym_raw = td[-cps[l]:] + td
        for idx, z in enumerate(sym_raw):
            ang = math.pi * (idx - cps[l]) / n_fft
            out.append(z * complex(math.cos(ang), math.sin(ang)))
    return out


def synth_nr_pucch_f1_20m(cell_id: int = 1, slot_idx: int = 0, ack2: int = 0b10) -> list[complex]:
    # 3GPP TS 38.211 §5.3.1 (mu=1: extra 16*kappa CP only at 0.5 ms boundary -> l=0 of every slot!),
    # §6.3.2.4 & §6.4.1.3.1 PUCCH Format 1 (14 symbols, RB 0, 30 kHz SCS @ 30.72 MSps, 15,360 samples/slot).
    n_fft = 1024
    cps = [88 if l == 0 else 72 for l in range(14)]
    u = cell_id % 30
    cs_bits = gold_sequence_3gpp(cell_id, 112, skip=112 * (slot_idx % 20))
    alphas = [
        2.0 * math.pi * (sum(cs_bits[8 * l + i] << i for i in range(8)) % 12) / 12.0
        for l in range(14)
    ]
    b0, b1 = ack2 & 1, (ack2 >> 1) & 1
    d0 = complex(1.0 - 2.0 * b0, 1.0 - 2.0 * b1) / math.sqrt(2.0)
    total_sc = 51 * 12
    out: list[complex] = []
    for l in range(14):
        seq = low_papr_seq_3gpp(12, u, alphas[l])
        mod = 1.0 + 0.0j if (l % 2 == 0) else d0
        bins = [0.0 + 0.0j] * n_fft
        for k in range(12):
            signed_k = k - (total_sc // 2)
            bins[signed_k % n_fft] = mod * seq[k]
        td = [z * math.sqrt(n_fft) for z in fft_radix2_3gpp(bins, inverse=True)]
        out.extend(td[-cps[l]:] + td)
    return out
