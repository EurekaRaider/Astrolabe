#!/usr/bin/env python3
"""Independent zero-dependency pure-Python RF PHY reference models (IEEE / 3GPP / BT / ZigBee).

Written strictly from official standards specifications (zero shared code with Astrolabe C++)
to break TX->RX self-loopback symmetry and cross-verify Astrolabe VSA and VSG independently.
"""

from __future__ import annotations

import json
import math
import struct
from typing import Sequence

from golden_3gpp_ref import (
    fft_radix2_3gpp as fft_radix2,
    gold_qpsk_3gpp,
    gold_sequence_3gpp,
    low_papr_seq_3gpp,
    synth_lte_pucch_f2_1p4m,
    synth_nr_pucch_f1_20m,
)


# ---- 1. Pure-Python DFT & SigMF v1.2 cf32_le Codec ----


def fft_direct_or_dft(buf: Sequence[complex], inverse: bool = False) -> list[complex]:
    n = len(buf)
    sign, scale = (1.0, 1.0 / n) if inverse else (-1.0, 1.0)
    out: list[complex] = []
    for k in range(n):
        base = sign * 2.0 * math.pi * k / n
        acc = sum(val * complex(math.cos(base * m), math.sin(base * m)) for m, val in enumerate(buf))
        out.append(acc * scale)
    return out


dft_direct = fft_direct_or_dft


def normalize_unit_rms(iq: Sequence[complex]) -> tuple[list[complex], float]:
    if not iq:
        return [], 0.0
    mean_p = sum(z.real * z.real + z.imag * z.imag for z in iq) / len(iq)
    scale = (1.0 / math.sqrt(mean_p)) if mean_p > 1e-20 else 1.0
    normed = [z * scale for z in iq]
    papr_db = 10.0 * math.log10(max(1.0, max(z.real * z.real + z.imag * z.imag for z in normed)))
    return normed, papr_db


def save_sigmf_cf32(
    stem: str,
    active_iq: Sequence[complex],
    fs_hz: float,
    standard: str,
    bw_hz: float,
    idle_samples: int = 0,
) -> None:
    norm_iq, papr_db = normalize_unit_rms(active_iq)
    pkt_samples = len(norm_iq)
    full_iq = norm_iq + [0.0 + 0.0j] * idle_samples
    with open(stem + ".sigmf-data", "wb") as f:
        raw = bytearray()
        for z in full_iq:
            raw += struct.pack("<ff", float(z.real), float(z.imag))
        f.write(raw)
    meta = {
        "global": {
            "core:datatype": "cf32_le",
            "core:sample_rate": float(fs_hz),
            "core:num_channels": 1,
            "core:version": "1.2.0",
            "core:description": f"Independent Python golden {standard}",
            "astrolabe:standard": standard,
            "astrolabe:occupied_bw_hz": float(bw_hz),
            "astrolabe:papr_db": float(papr_db),
            "astrolabe:num_channels": 1,
            "astrolabe:channel_layout": "interleaved",
            "astrolabe:packet_samples": pkt_samples,
            "astrolabe:idle_samples": int(idle_samples),
            "astrolabe:ci16_scale": 1.0,
        },
        "captures": [{"core:sample_start": 0}],
        "annotations": [
            {"core:sample_start": 0, "core:sample_count": pkt_samples, "core:label": "active_packet"}
        ],
    }
    with open(stem + ".sigmf-meta", "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)


def load_sigmf_cf32(stem: str) -> tuple[dict, list[complex]]:
    with open(stem + ".sigmf-meta", "r", encoding="utf-8") as f:
        meta = json.load(f)
    with open(stem + ".sigmf-data", "rb") as f:
        data = f.read()
    n_floats = len(data) // 4
    vals = struct.unpack(f"<{n_floats}f", data)
    iq = [complex(vals[2 * i], vals[2 * i + 1]) for i in range(n_floats // 2)]
    return meta, iq


def convolve_same_real(iq: Sequence[complex], taps: Sequence[float]) -> list[complex]:
    n = len(iq)
    m = len(taps)
    half = m // 2
    out = [0.0 + 0.0j] * n
    for i in range(n):
        acc = 0.0 + 0.0j
        for k, h in enumerate(taps):
            idx = i + k - half
            if 0 <= idx < n:
                acc += iq[idx] * h
        out[i] = acc
    return out


def build_rrc_taps(sps: int, alpha: float, span_syms: int) -> list[float]:
    half = (sps * span_syms) // 2
    taps: list[float] = []
    for i in range(-half, half + 1):
        t = i / float(sps)
        if abs(t) < 1e-12:
            val = 1.0 - alpha + 4.0 * alpha / math.pi
        elif alpha > 0 and abs(abs(t) - 1.0 / (4.0 * alpha)) < 1e-9:
            val = (alpha / math.sqrt(2.0)) * (
                (1.0 + 2.0 / math.pi) * math.sin(math.pi / (4.0 * alpha))
                + (1.0 - 2.0 / math.pi) * math.cos(math.pi / (4.0 * alpha))
            )
        else:
            num = math.sin(math.pi * t * (1.0 - alpha)) + 4.0 * alpha * t * math.cos(
                math.pi * t * (1.0 + alpha)
            )
            den = math.pi * t * (1.0 - (4.0 * alpha * t) ** 2)
            val = num / den
        taps.append(val)
    e = math.sqrt(sum(v * v for v in taps))
    return [v / e for v in taps]


# ---- 2. IEEE 802.15.4 ZigBee (2.4 GHz O-QPSK) & GPRF ----

ZIGBEE_PN32_TABLE = [
    "11011001110000110101001000101110",
    "11101101100111000011010100100010",
    "00101110110110011100001101010010",
    "00100010111011011001110000110101",
]


def synth_zigbee_oqpsk_16msps(num_syms: int = 28) -> list[complex]:
    sps_2tc = 16  # 16 MSps -> Tc = 0.5 us = 8 samples, 2*Tc = 16 samples
    iq = [0.0 + 0.0j] * (num_syms * 16 * sps_2tc + 48)
    # 8-symbol preamble of symbol 0 + payload symbols 1,2,3,0...
    seq_syms = [0] * 8 + [1, 2, 3, 0] * ((num_syms - 8) // 4 + 1)
    for sym_i in range(num_syms):
        chips = [1.0 if c == "1" else -1.0 for c in ZIGBEE_PN32_TABLE[seq_syms[sym_i] % 4]]
        for m in range(16):
            a, b = chips[2 * m], chips[2 * m + 1]
            i0 = 16 + (sym_i * 16 + m) * sps_2tc
            q0 = i0 + sps_2tc // 2
            for k in range(sps_2tc):
                hs = math.sin(math.pi * (k + 0.5) / sps_2tc)
                iq[i0 + k] += complex(a * hs, 0.0)
                iq[q0 + k] += complex(0.0, b * hs)
    return iq


def synth_gprf_gated_cw(fs_hz: float = 10.0e6, offset_hz: float = 180.0e3) -> list[complex]:
    iq = [0.0 + 0.0j] * 4096
    for n in range(800, 3200):
        ph = 2.0 * math.pi * offset_hz * n / fs_hz
        iq[n] = complex(math.cos(ph), math.sin(ph))
    return iq


# ---- 3. Bluetooth Core v5.4 (BLE 1M/2M, Classic BR, EDR2/EDR3) ----

def _bits_lsb(val: int, n_bits: int) -> list[int]:
    return [(val >> i) & 1 for i in range(n_bits)]

def _bits_msb(val: int, n_bits: int) -> list[int]:
    return [(val >> (n_bits - 1 - i)) & 1 for i in range(n_bits)]

def bt_ble_crc24(bits: Sequence[int]) -> int:
    reg = 0x555555
    for b in bits:
        fb = ((reg >> 23) & 1) ^ (b & 1)
        reg = ((reg << 1) & 0xFFFFFF) ^ (0x00065B if fb else 0)
    return reg

def bt_classic_crc16(bits: Sequence[int], uap: int = 0x47) -> int:
    reg = uap & 0xFF
    for b in bits:
        fb = ((reg >> 15) & 1) ^ (b & 1)
        reg = ((reg << 1) & 0xFFFF) ^ (0x1021 if fb else 0)
    return reg

def bt_hec8(hdr10: Sequence[int], uap: int = 0x47) -> int:
    # Core v5.4 Vol 2 Part B §7.1.1 Fig 7.1: g(D) = D^8+D^7+D^5+D^2+D+1, UAP0 -> pos 0, UAP7 -> pos 7
    reg = uap & 0xFF
    for b in hdr10:
        fb = ((reg >> 7) & 1) ^ (b & 1)
        reg = ((reg << 1) & 0xFF) ^ (0xA7 if fb else 0)
    return sum(((reg >> (7 - i)) & 1) << i for i in range(8))


def modulate_gfsk_ref(bits: Sequence[int], sym_rate_hz: float, fs_hz: float, h: float) -> list[complex]:
    sps = int(round(fs_hz / sym_rate_hz))
    half = (3 * sps) // 2
    alpha = math.pi * 0.5 * math.sqrt(2.0 / math.log(2.0))
    pulse = []
    for i in range(-half, half + 1):
        t = i / float(sps)
        pulse.append(0.5 * (math.erf(alpha * (t + 0.5)) - math.erf(alpha * (t - 0.5))))
    s_p = sum(pulse)
    pulse = [v / s_p for v in pulse]

    n_tot = len(bits) * sps
    f_hz = [0.0] * n_tot
    peak_dev = 0.5 * h * sym_rate_hz
    for bi, bit in enumerate(bits):
        sym = 1.0 if bit else -1.0
        center = bi * sps + sps // 2
        for k, pk in enumerate(pulse):
            idx = center + k - half
            if 0 <= idx < n_tot:
                f_hz[idx] += sym * peak_dev * pk * sps
    out: list[complex] = []
    ph = 0.0
    sc = 2.0 * math.pi / fs_hz
    for fn in f_hz:
        ph += sc * fn
        out.append(complex(math.cos(ph), math.sin(ph)))
    return out


def synth_bt_ble_gfsk(is_2m: bool = False, alt_pattern: bool = False) -> list[complex]:
    sym_rate = 2.0e6 if is_2m else 1.0e6
    fs_hz = 16.0e6 if is_2m else 8.0e6
    aa = 0x71764129
    pre = _bits_lsb(0x55, 8) * (2 if is_2m else 1)
    pay_len = 32
    pdu = _bits_lsb(0x02 if alt_pattern else 0x01, 8) + _bits_lsb(pay_len, 8)
    byte_val = 0x55 if alt_pattern else 0x0F
    for _ in range(pay_len):
        pdu += _bits_lsb(byte_val, 8)
    pdu += _bits_msb(bt_ble_crc24(pdu), 24)
    return modulate_gfsk_ref(pre + _bits_lsb(aa, 32) + pdu, sym_rate, fs_hz, 0.50)

def _bt_derive_syncword(lap: int = 0x9E8B33) -> int:
    # Core v5.4 Vol 2 Part B §6.3.3.1 algebraic (64,30) expurgated BCH + Barker + PN overlay
    g, p = 0o260534236651, 0x83848D96BBCC54FC
    barker = 0x13 if ((lap >> 23) & 1) else 0x2C
    rem = (((barker << 24) | lap) ^ ((p >> 34) & 0x3FFFFFFF)) << 34
    c_hi = rem
    for bit in range(63, 33, -1):
        if (rem >> bit) & 1:
            rem ^= g << (bit - 34)
    return (c_hi | rem) ^ p

def _bt_classic_header_bits(pkt_type: int) -> list[int]:
    giac = _bt_derive_syncword(0x9E8B33)
    ac = _bits_lsb(0xA, 4) + _bits_lsb(giac, 64) + _bits_lsb(0x5, 4)
    hdr10 = _bits_lsb(0x001 | ((pkt_type & 0xF) << 3) | (0x7 << 7), 10)
    raw18 = hdr10 + _bits_lsb(bt_hec8(hdr10, 0x47), 8)
    fec54: list[int] = []
    for b in raw18:
        fec54.extend([b, b, b])
    return ac + fec54

def synth_bt_br_gfsk() -> list[complex]:
    hdr = _bt_classic_header_bits(0x04)
    pay_len = 24
    body = _bits_lsb(0x06 | (pay_len << 3), 8)
    for k in range(pay_len):
        body += _bits_lsb(0x0F if (k % 2 == 0) else 0x55, 8)
    body += _bits_msb(bt_classic_crc16(body), 16)
    return modulate_gfsk_ref(hdr + body, 1.0e6, 8.0e6, 0.32)

def synth_bt_edr(is_edr3: bool = False) -> list[complex]:
    sps = 8
    fs_hz = 8.0e6
    gfsk_hdr = modulate_gfsk_ref(_bt_classic_header_bits(0x08 if is_edr3 else 0x0A), 1.0e6, fs_hz, 0.32)
    pay_len = 60
    d_bits = _bits_lsb(0x0006 | (pay_len << 3), 16)
    lfsr = 0x1FF
    for _ in range(pay_len * 8):
        b = lfsr & 1
        d_bits.append(b)
        lfsr = (lfsr >> 1) | (((b ^ ((lfsr >> 4) & 1)) & 1) << 8)
    d_bits += _bits_msb(bt_classic_crc16(d_bits), 16)

    # Core v5.4 Vol 2 Part B §6.6.1 11-symbol EDR sync
    edr_sync_steps = [3, -3, 3, -3, 3, -3, -3, 3, 3, 3]
    syms = [1.0 + 0.0j]
    ph = 0.0
    for st in edr_sync_steps:
        ph += st * 0.25 * math.pi
        syms.append(complex(math.cos(ph), math.sin(ph)))

    edr2_map = {0: 0.25 * math.pi, 1: 0.75 * math.pi, 3: -0.75 * math.pi, 2: -0.25 * math.pi}
    edr3_map = [0.0, 0.25 * math.pi, 0.75 * math.pi, 0.5 * math.pi,
                -0.25 * math.pi, -0.5 * math.pi, math.pi, -0.75 * math.pi]
    bps = 3 if is_edr3 else 2
    for i in range(0, len(d_bits), bps):
        b0 = d_bits[i]
        b1 = d_bits[i + 1] if i + 1 < len(d_bits) else 0
        b2 = d_bits[i + 2] if i + 2 < len(d_bits) else 0
        dphi = edr3_map[(b0 << 2) | (b1 << 1) | b2] if is_edr3 else edr2_map[(b0 << 1) | b1]
        ph += dphi
        syms.append(complex(math.cos(ph), math.sin(ph)))
    trailer_dphi = 0.0 if is_edr3 else 0.25 * math.pi
    for _ in range(2):
        ph += trailer_dphi
        syms.append(complex(math.cos(ph), math.sin(ph)))

    up = [0.0 + 0.0j] * (len(syms) * sps)
    g = math.sqrt(float(sps))
    for k, z in enumerate(syms):
        up[k * sps] = z * g
    dpsk = convolve_same_real(up, build_rrc_taps(sps, 0.4, 8))
    dpsk_norm, _ = normalize_unit_rms(dpsk)
    return gfsk_hdr + [0.0 + 0.0j] * (5 * sps) + dpsk_norm


# ---- 4. IEEE 802.11b & 802.11a/g Wi-Fi Reference Synthesizers ----

def ieee_fcs32(data: bytes) -> int:
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if (crc & 1) else 0)
    return crc ^ 0xFFFFFFFF

def synth_wifi_11b_1m_or_2m(rate_mbps: int = 1, psdu_len: int = 64) -> list[complex]:
    # IEEE Std 802.11-2020 Clause 16 Long PLCP
    bits = [1] * 128 + _bits_lsb(0xF3A0, 16)
    sig = 10 if rate_mbps == 1 else 20
    len_us = ((psdu_len + 4) * 8 + rate_mbps - 1) // rate_mbps
    hdr = _bits_lsb(sig, 8) + _bits_lsb(0x04, 8) + _bits_lsb(len_us, 16)
    reg16 = 0xFFFF
    for b in hdr:
        fb = ((reg16 >> 15) & 1) ^ (b & 1)
        reg16 = ((reg16 << 1) & 0xFFFF) ^ (0x1021 if fb else 0)
    crc16 = (~reg16) & 0xFFFF
    hdr += _bits_msb(crc16, 16)
    bits += hdr

    body = bytes(((k * 37 + 0x5A) & 0xFF) for k in range(psdu_len))
    fcs = ieee_fcs32(body)
    psdu = body + struct.pack("<I", fcs)
    for byte in psdu:
        bits += _bits_lsb(byte, 8)

    # IEEE 802.11 §16.2.4 Fig 16-7 scrambler x^7 + x^4 + 1 (initial state 0x6C loaded [Z1..Z7] = 0x1B)
    scr_reg = 0x1B
    scr_bits: list[int] = []
    for b in bits:
        out_b = (b ^ ((scr_reg >> 3) & 1) ^ ((scr_reg >> 6) & 1)) & 1
        scr_reg = ((scr_reg << 1) | out_b) & 0x7F
        scr_bits.append(out_b)

    barker = [1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1]
    dqpsk = {(0, 0): 0.0, (0, 1): 0.5 * math.pi, (1, 1): math.pi, (1, 0): -0.5 * math.pi}
    chips: list[complex] = []
    ph = 0.0
    for b in scr_bits[:192]:
        if b:
            ph += math.pi
        sym = complex(math.cos(ph), math.sin(ph))
        chips.extend(sym * c for c in barker)
    data_b = scr_bits[192:]
    if rate_mbps == 1:
        for b in data_b:
            if b:
                ph += math.pi
            sym = complex(math.cos(ph), math.sin(ph))
            chips.extend(sym * c for c in barker)
    else:
        for i in range(0, len(data_b), 2):
            ph += dqpsk[(data_b[i], data_b[i + 1])]
            sym = complex(math.cos(ph), math.sin(ph))
            chips.extend(sym * c for c in barker)

    sps = 2  # 22 MSps
    up = [0.0 + 0.0j] * (len(chips) * sps)
    for k, z in enumerate(chips):
        up[k * sps] = z * math.sqrt(float(sps))
    return convolve_same_real(up, build_rrc_taps(sps, 0.35, 12))


def _wifi_bcc_encode_r12(bits: Sequence[int]) -> list[int]:
    reg = 0
    out: list[int] = []
    for b in bits:
        inp = b & 1
        s = (inp << 6) | reg
        # IEEE 802.11 g0 = 133_8 (1011011_2), g1 = 171_8 (1111001_2) with newest bit at bit 6
        g0 = ((s >> 6) ^ (s >> 4) ^ (s >> 3) ^ (s >> 1) ^ s) & 1
        g1 = ((s >> 6) ^ (s >> 5) ^ (s >> 4) ^ (s >> 3) ^ s) & 1
        out.extend([g0, g1])
        reg = s >> 1
    return out

def _wifi_interleave_48(bits: Sequence[int]) -> list[int]:
    out = [0] * 48
    for k, b in enumerate(bits):
        i = (48 // 16) * (k % 16) + (k // 16)
        out[i] = b
    return out

def _wifi_11ag_preamble() -> list[complex]:
    n_fft, s_sc = 64, math.sqrt(13.0 / 6.0)
    lstf_map = {-24: 1 + 1j, -20: -1 - 1j, -16: 1 + 1j, -12: -1 - 1j, -8: -1 - 1j, -4: 1 + 1j,
                4: -1 - 1j, 8: -1 - 1j, 12: 1 + 1j, 16: 1 + 1j, 20: 1 + 1j, 24: 1 + 1j}
    lltf_seq = [1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
                1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1]
    bins_stf = [0.0 + 0.0j] * n_fft
    for k, v in lstf_map.items():
        bins_stf[k % n_fft] = v * s_sc
    td_stf = [z * (n_fft / math.sqrt(52.0)) for z in fft_radix2(bins_stf, inverse=True)]
    bins_ltf = [0.0 + 0.0j] * n_fft
    for idx, k in enumerate(range(-26, 27)):
        if k != 0:
            bins_ltf[k % n_fft] = complex(float(lltf_seq[idx]), 0.0)
    td_ltf = [z * (n_fft / math.sqrt(52.0)) for z in fft_radix2(bins_ltf, inverse=True)]
    return [td_stf[i % n_fft] for i in range(160)] + td_ltf[-32:] + td_ltf + td_ltf

def synth_wifi_11ag_6mbps(psdu_len: int = 48) -> list[complex]:
    n_fft = 64
    out = _wifi_11ag_preamble()
    p_reg, p_seq = [1] * 7, []
    for _ in range(127):
        fb = p_reg[6] ^ p_reg[3]
        p_seq.append(-1.0 if fb else 1.0)
        p_reg = [fb] + p_reg[:6]
    data_k = [k for k in range(-26, 27) if k not in (0, -21, -7, 7, 21)]
    pilots_k = [(-21, 1.0), (-7, 1.0), (7, 1.0), (21, -1.0)]

    def build_bpsk_sym(coded48: Sequence[int], p_idx: int) -> list[complex]:
        intl, b = _wifi_interleave_48(coded48), [0.0 + 0.0j] * n_fft
        for i, k in enumerate(data_k):
            b[k % n_fft] = complex(1.0 if intl[i] else -1.0, 0.0)
        for pk, base_s in pilots_k:
            b[pk % n_fft] = complex(p_seq[p_idx % 127] * base_s, 0.0)
        td = [z * (n_fft / math.sqrt(52.0)) for z in fft_radix2(b, inverse=True)]
        return td[-16:] + td

    lsig = [1, 1, 0, 1, 0] + _bits_lsb(psdu_len + 4, 12)
    lsig += [sum(lsig) & 1] + [0] * 6
    out += build_bpsk_sym(_wifi_bcc_encode_r12(lsig), 0)

    body = bytes(((k * 53 + 0x31) & 0xFF) for k in range(psdu_len))
    info = [0] * 16
    for byte in body + struct.pack("<I", ieee_fcs32(body)):
        info += _bits_lsb(byte, 8)
    n_sym = (len(info) + 6 + 23) // 24
    raw = info + [0] * (n_sym * 24 - len(info))
    s_reg, scr = [1, 0, 1, 1, 1, 0, 1], []
    for idx, b in enumerate(raw):
        fb = s_reg[6] ^ s_reg[3]
        s_reg = [fb] + s_reg[:6]
        scr.append(0 if (len(info) <= idx < len(info) + 6) else (b ^ fb))
    coded = _wifi_bcc_encode_r12(scr)
    for m in range(n_sym):
        out += build_bpsk_sym(coded[m * 48 : (m + 1) * 48], m + 1)
    return out

__all__ = [
    "fft_radix2", "dft_direct", "normalize_unit_rms", "save_sigmf_cf32", "load_sigmf_cf32",
    "convolve_same_real", "build_rrc_taps", "synth_zigbee_oqpsk_16msps", "synth_gprf_gated_cw",
    "synth_bt_ble_gfsk", "synth_bt_br_gfsk", "synth_bt_edr", "bt_hec8",
    "synth_wifi_11b_1m_or_2m", "synth_wifi_11ag_6mbps",
    "gold_sequence_3gpp", "gold_qpsk_3gpp", "low_papr_seq_3gpp",
    "synth_lte_pucch_f2_1p4m", "synth_nr_pucch_f1_20m",
]
