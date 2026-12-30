#!/usr/bin/env python3
"""Independent External Golden-Vector Cross-Verification Suite for Astrolabe.

Breaks TX<->RX self-loopback symmetry in three independent directions:
  A. Pure-Python spec-built SigMF waveforms -> live astrolabe-host C++ VSA demodulators.
  B. astrolabe-wavegen C++ SigMF waveforms  -> pure-Python independent PHY/FFT inspectors.
  C. Raw IVI-6.1 HiSLIP 1.1 Table 6-1/6-2 & IEEE 488.2 wire-level protocol conformance.
"""

from __future__ import annotations

import cmath
import math
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import golden_phy_ref as ref  # noqa: E402


def alloc_free_ports(count: int) -> list[int]:
    socks, ports = [], []
    try:
        for _ in range(count):
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.bind(("127.0.0.1", 0))
            socks.append(s)
            ports.append(int(s.getsockname()[1]))
    finally:
        for s in socks:
            s.close()
    return ports


def wait_connect(port: int, proc: subprocess.Popen) -> socket.socket:
    for _ in range(200):
        if proc.poll() is not None:
            raise RuntimeError(f"astrolabe-host exited early (rc={proc.returncode})")
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=3.0)
        except OSError:
            time.sleep(0.05)
    raise RuntimeError(f"Timed out connecting to port {port}")


def send_scpi(sock: socket.socket, cmd: str) -> None:
    sock.sendall((cmd + "\n").encode("utf-8"))


def query_scpi(sock: socket.socket, cmd: str) -> str:
    send_scpi(sock, cmd)
    buf = b""
    while not buf.endswith(b"\n"):
        chunk = sock.recv(65536)
        if not chunk:
            raise RuntimeError(f"Socket closed waiting for {cmd}")
        buf += chunk
    return buf.decode("utf-8").strip()


def assert_no_scpi_err(sock: socket.socket, ctx: str) -> None:
    err = query_scpi(sock, "SYST:ERR?")
    assert err.startswith("0,"), f"Unexpected SCPI error after {ctx}: {err}"


def fetch_std_result(sock: socket.socket, std_name: str) -> tuple[bool, dict[str, float]]:
    passed = query_scpi(sock, f"FETC:{std_name}:PASS?") == "1"
    all_line = query_scpi(sock, f"FETC:{std_name}:ALL?")
    metrics: dict[str, float] = {}
    for entry in all_line.split(","):
        if "=" not in entry:
            continue
        k, rhs = entry.split("=", 1)
        val_tok = rhs.strip().split()[0]
        metrics[k.strip()] = float(val_tok)
    return passed, metrics


# ---- Direction A: Independent Python TX -> Astrolabe C++ VSA RX ----

def _run_dir_a_wifi_and_3gpp(sock: socket.socket, tmpdir: str) -> None:
    for rate_mbps in (1, 2):
        stem = os.path.join(tmpdir, f"py_11b_{rate_mbps}m")
        ref.save_sigmf_cf32(stem, ref.synth_wifi_11b_1m_or_2m(rate_mbps, 64), 22e6, "WIFI_11B", 20e6, 880)
        send_scpi(sock, f'VSG:FREQ 2.412e9; :VSG:POW -10.0; :VSG:WAVE:LOAD "{stem}"; :VSG:PLAY:STAT ON')
        send_scpi(sock, "VSA:FREQ 2.412e9; :VSA:SRAT 22e6; :VSA:BW 22e6; :VSA:TIME 0.0015; :WIFI:MODE 11B; :WIFI:INIT")
        assert_no_scpi_err(sock, f"Wi-Fi 11b {rate_mbps}M")
        ok, m = fetch_std_result(sock, "WIFI")
        assert ok and m["SIG_CRC_PASS"] == 1.0 and m["PAYLOAD_CRC_PASS"] == 1.0, f"11b {rate_mbps}M: {m}"

    ag_stem = os.path.join(tmpdir, "py_11ag_6m")
    ref.save_sigmf_cf32(ag_stem, ref.synth_wifi_11ag_6mbps(48), 20e6, "WIFI_11AG", 20e6, 600)
    send_scpi(sock, f'VSG:FREQ 5.18e9; :VSG:POW -10.0; :VSG:WAVE:LOAD "{ag_stem}"; :VSG:PLAY:STAT ON')
    send_scpi(sock, "VSA:FREQ 5.18e9; :VSA:SRAT 20e6; :VSA:BW 20e6; :VSA:TIME 0.0008; :WIFI:MODE AUTO; :WIFI:INIT")
    assert_no_scpi_err(sock, "Wi-Fi 11ag 6M")
    ok, m = fetch_std_result(sock, "WIFI")
    assert ok and m["SIG_CRC_PASS"] == 1.0 and m["PAYLOAD_CRC_PASS"] == 1.0 and m["EVM_RMS_DB"] < -38.0, m

    lte_stem = os.path.join(tmpdir, "py_lte_pucch_f2")
    ref.save_sigmf_cf32(lte_stem, ref.synth_lte_pucch_f2_1p4m(1, 61, 2, 0b1011), 1.92e6, "LTE", 1.4e6, 400)
    send_scpi(sock, f'VSG:FREQ 1.95e9; :VSG:POW -10.0; :VSG:WAVE:LOAD "{lte_stem}"; :VSG:PLAY:STAT ON')
    send_scpi(sock, "VSA:FREQ 1.95e9; :VSA:SRAT 1.92e6; :VSA:BW 1.4e6; :VSA:TIME 0.003")
    send_scpi(sock, 'LTE:INIT "dir=UL;bw=1.4;ch=PUCCH;pucch_fmt=2;cell_id=1;rnti=61;subframe_idx=2;rb_start=0;uci_bits=4;uci_payload=11"')
    assert_no_scpi_err(sock, "LTE PUCCH F2 golden")
    ok, m = fetch_std_result(sock, "LTE")
    assert ok and m["UCI_PASS"] == 1.0 and m["EVM_RMS_PCT"] < 2.5, f"LTE PUCCH F2 failed: ok={ok}, m={m}"

    nr_stem = os.path.join(tmpdir, "py_nr_pucch_f1")
    ref.save_sigmf_cf32(nr_stem, ref.synth_nr_pucch_f1_20m(1, 0, 0b10), 30.72e6, "NR5G", 20e6, 4096)
    send_scpi(sock, f'VSG:FREQ 3.5e9; :VSG:POW -10.0; :VSG:WAVE:LOAD "{nr_stem}"; :VSG:PLAY:STAT ON')
    send_scpi(sock, "VSA:FREQ 3.5e9; :VSA:SRAT 30.72e6; :VSA:BW 20e6; :VSA:TIME 0.0018")
    send_scpi(sock, 'NR5G:INIT "dir=UL;bw=20;scs=30;ch=PUCCH;pucch_fmt=1;cell_id=1;slot_idx=0;rb_start=0;uci_bits=2;uci_payload=2"')
    assert_no_scpi_err(sock, "NR5G PUCCH F1 golden")
    ok, m = fetch_std_result(sock, "NR5G")
    assert ok and m["UCI_PASS"] == 1.0 and m["EVM_RMS_PCT"] < 2.5, f"NR5G PUCCH F1 failed: ok={ok}, m={m}"
    send_scpi(sock, "VSG:PLAY:STAT OFF")


def run_direction_a_python_tx_to_vsa(sock: socket.socket, tmpdir: str, has_zigbee: bool) -> None:
    print("[Golden-A] Verifying independent Python spec waveforms -> Astrolabe VSA...")
    send_scpi(
        sock,
        "*RST; *CLS; :CAL:VSA:OFFS 1.95e9,25.0,3.25; :CAL:VSA:OFFS 2.45e9,25.0,3.25; "
        ":CAL:VSA:OFFS 3.5e9,25.0,3.25; :CAL:VSA:OFFS 5.18e9,25.0,3.25; "
        ":CAL:FREQ:PPM 2.0; :CAL:COMM; :VSA:CHAN 0; :VSA:REFL 0",
    )

    gprf_stem = os.path.join(tmpdir, "py_gprf")
    ref.save_sigmf_cf32(gprf_stem, ref.synth_gprf_gated_cw(10e6, 180e3), 10e6, "GPRF", 1e6, 512)
    send_scpi(sock, f'VSG:FREQ 2.45e9; :VSG:POW -10.0; :VSG:WAVE:LOAD "{gprf_stem}"; :VSG:PLAY:STAT ON')
    send_scpi(sock, 'VSA:FREQ 2.45e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:TIME 0.001; :GPRF:INIT "mode=gated;gate_dbm=-25.0"')
    assert_no_scpi_err(sock, "GPRF golden")
    ok, m = fetch_std_result(sock, "GPRF")
    assert ok and abs(m["FREQ_ERROR"] - 180e3) < 1500.0, f"GPRF mismatch: ok={ok}, m={m}"

    if has_zigbee:
        zigb_stem = os.path.join(tmpdir, "py_zigbee")
        ref.save_sigmf_cf32(zigb_stem, ref.synth_zigbee_oqpsk_16msps(28), 16e6, "ZIGBEE", 4e6, 800)
        send_scpi(sock, f'VSG:FREQ 2.405e9; :VSG:POW -10.0; :VSG:WAVE:LOAD "{zigb_stem}"; :VSG:PLAY:STAT ON')
        send_scpi(sock, 'VSA:FREQ 2.405e9; :VSA:SRAT 16e6; :VSA:BW 16e6; :VSA:TIME 0.0015; :ZIGB:INIT "chan=11;require_mod=1"')
        assert_no_scpi_err(sock, "ZigBee golden")
        ok, m = fetch_std_result(sock, "ZIGB")
        assert ok and m["EVM_RMS_PCT"] < 5.0, f"ZigBee golden failed: ok={ok}, m={m}"

    bt_cases = [
        ("BLE1M_F1", ref.synth_bt_ble_gfsk(False, False), 8e6, "BLE1M", "DELTA_F1_AVG", 225e3, 275e3),
        ("BLE1M_F2", ref.synth_bt_ble_gfsk(False, True), 8e6, "BLE1M", "DELTA_F2_AVG", 185e3, 260e3),
        ("BLE2M_F1", ref.synth_bt_ble_gfsk(True, False), 16e6, "BLE2M", "DELTA_F1_AVG", 450e3, 550e3),
        ("BR_DH1", ref.synth_bt_br_gfsk(), 8e6, "BR", "DELTA_F1_AVG", 140e3, 175e3),
        ("EDR2_DQPSK", ref.synth_bt_edr(False), 8e6, "EDR2", "DEVM_RMS_PCT", 0.0, 3.5),
        ("EDR3_8DPSK", ref.synth_bt_edr(True), 8e6, "EDR3", "DEVM_RMS_PCT", 0.0, 3.5),
    ]
    for label, iq, fs_hz, mode, key, lo, hi in bt_cases:
        stem = os.path.join(tmpdir, f"py_bt_{label}")
        ref.save_sigmf_cf32(stem, iq, fs_hz, "BLUETOOTH", 2e6 if mode == "BLE2M" else 1e6, int(0.00015 * fs_hz))
        send_scpi(sock, f'VSG:FREQ 2.402e9; :VSG:POW -10.0; :VSG:WAVE:LOAD "{stem}"; :VSG:PLAY:STAT ON')
        send_scpi(sock, f"VSA:FREQ 2.402e9; :VSA:SRAT {fs_hz}; :VSA:BW {fs_hz}; :VSA:TIME 0.0012; :BT:MODE {mode}; :BT:INIT")
        assert_no_scpi_err(sock, f"BT {label}")
        ok, m = fetch_std_result(sock, "BT")
        assert ok and lo <= m[key] <= hi, f"BT {label} failed: ok={ok}, {key}={m.get(key)}, m={m}"

    _run_dir_a_wifi_and_3gpp(sock, tmpdir)


# ---- Direction B: Astrolabe wavegen C++ TX -> Independent Python Inspector ----

def _gen_wave(wavegen_bin: str, tmpdir: str, name: str, std: str, params: str) -> tuple[dict, list[complex]]:
    stem = os.path.join(tmpdir, name)
    subprocess.run(
        [wavegen_bin, "--standard", std, "--params", params, "--out", stem],
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    meta, iq = ref.load_sigmf_cf32(stem)
    pkt = int(meta["global"]["astrolabe:packet_samples"])
    assert pkt > 0 and all(math.isfinite(z.real) and math.isfinite(z.imag) for z in iq), name
    rms = math.sqrt(sum(z.real * z.real + z.imag * z.imag for z in iq[:pkt]) / pkt)
    assert abs(rms - 1.0) < 1.5e-3, f"Sacred Baseband unit-RMS violated in {name}: rms={rms}"
    return meta, iq


def _run_dir_b_bt_and_3gpp_dmrs(wavegen_bin: str, tmpdir: str) -> None:
    _, bt_iq = _gen_wave(wavegen_bin, tmpdir, "wg_bt_edr3", "bt", "mode=edr3;len=40;srate=8e6;whiten=0;idle_us=0")
    f_mid = [cmath.phase(bt_iq[b * 8 + 4] * bt_iq[b * 8 + 3].conjugate()) for b in range(126)]
    hdr_bits = [1 if v >= 0.0 else 0 for v in f_mid]
    sync64 = sum(hdr_bits[4 + i] << i for i in range(64))
    sync64_on_air_msb = sum(hdr_bits[4 + i] << (63 - i) for i in range(64))
    assert sync64 == 0x4E7A2CCE331A3AE2 and sync64_on_air_msb == 0x475C58CC73345E72, f"0x{sync64:016X}"
    dec18 = [1 if (hdr_bits[72 + 3 * i] + hdr_bits[72 + 3 * i + 1] + hdr_bits[72 + 3 * i + 2]) >= 2 else 0 for i in range(18)]
    assert sum(dec18[10 + i] << i for i in range(8)) == ref.bt_hec8(dec18[:10], 0x47)

    _, lte_iq = _gen_wave(wavegen_bin, tmpdir, "wg_lte_pusch", "lte",
                          "dir=UL;bw=1.4;ch=PUSCH;cell_id=7;subframe_idx=3;rb_start=0;rb_num=6;subframes=1;idle_us=0")
    sym3_unshift = [z * complex(math.cos(-math.pi * n / 128.0), math.sin(-math.pi * n / 128.0))
                    for n, z in enumerate(lte_iq[421 : 421 + 128])]
    sp_lte = ref.fft_radix2(sym3_unshift, inverse=False)
    rx_dmrs = [sp_lte[(-36 + k) % 128] for k in range(72)]
    cs_b = ref.gold_sequence_3gpp(32 * (7 // 30) + (7 % 30), 8, skip=8 * 7 * (2 * 3))
    exp_lte = ref.low_papr_seq_3gpp(72, 7 % 30, 2.0 * math.pi * (sum(cs_b[i] << i for i in range(8)) % 12) / 12.0)
    corr_lte = abs(sum(a * b.conjugate() for a, b in zip(rx_dmrs, exp_lte))) / math.sqrt(
        sum(abs(a) ** 2 for a in rx_dmrs) * sum(abs(b) ** 2 for b in exp_lte))
    assert corr_lte > 0.998, f"LTE PUSCH Zadoff-Chu DMRS correlation too low: {corr_lte}"

    _, nr_iq = _gen_wave(wavegen_bin, tmpdir, "wg_nr_cp", "nr5g",
                         "dir=UL;bw=20;scs=30;ch=PUSCH;tp=0;cell_id=19;slot_idx=2;rb_start=4;rb_num=16;slots=1;idle_us=0")
    sp_nr = ref.fft_radix2(nr_iq[2280 : 2280 + 1024], inverse=False)
    rx_nr_dmrs = [sp_nr[(-306 + 48 + 2 * m) % 1024] for m in range(6 * 16)]
    c_init_nr = ((1 << 17) * (14 * 2 + 2 + 1) * (2 * 19 + 1) + 2 * 19) & 0x7FFFFFFF
    exp_nr = ref.gold_qpsk_3gpp(c_init_nr, 6 * 4, 6 * 16)
    corr_nr = abs(sum(a * b.conjugate() for a, b in zip(rx_nr_dmrs, exp_nr))) / math.sqrt(
        sum(abs(a) ** 2 for a in rx_nr_dmrs) * sum(abs(b) ** 2 for b in exp_nr))
    assert corr_nr > 0.998, f"5G NR CP-OFDM Type-1 Gold DMRS correlation too low: {corr_nr}"


def run_direction_b_wavegen_to_python_rx(wavegen_bin: str, tmpdir: str) -> None:
    print("[Golden-B] Inspecting astrolabe-wavegen C++ waveforms in independent Python RX...")
    lltf_vals = [1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1,
                 1, 1, 1, 1, 0, 1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1,
                 -1, -1, 1, -1, 1, -1, 1, 1, 1, 1]
    lltf20 = {k: v for k, v in zip(range(-26, 27), lltf_vals) if k != 0}
    gamma160 = [1.0, -1.0, -1.0, -1.0, 1.0, -1.0, -1.0, -1.0]
    for bw, std, n_fft, expected_g in [(160, "11ac", 512, gamma160), (320, "11be", 1024, gamma160 + [-g for g in gamma160])]:
        _, iq = _gen_wave(wavegen_bin, tmpdir, f"wg_{std}_{bw}", "wifi", f"std={std};bw={bw};mcs=0;len=64;idle_us=0")
        spec = ref.fft_radix2(iq[3 * n_fft : 4 * n_fft], inverse=False)
        n_sb = len(expected_g)
        sb_signs = [1.0 if sum(spec[((2 * sb - (n_sb - 1)) * 32 + k) % n_fft] * lltf20[k] for k in lltf20).real >= 0.0 else -1.0
                    for sb in range(n_sb)]
        assert sb_signs == expected_g, f"Wi-Fi {bw}MHz subband gamma mismatch: {sb_signs} != {expected_g}"

    _, iq80 = _gen_wave(wavegen_bin, tmpdir, "wg_11be_80_ru", "wifi", "std=11be;bw=80;mcs=7;ru=106;ru_idx=1;len=128;idle_us=0")
    n_fft80, sym_len80, lsig_s = 256, 320, 1280
    pilots_seen: list[float] = []
    for m in range(5):
        st = lsig_s + m * sym_len80 + 64
        sp = ref.fft_radix2(iq80[st : st + n_fft80], inverse=False)
        p_acc = sp[(-96 - 21) % 256] + sp[(-96 - 7) % 256] + sp[(-96 + 7) % 256] - sp[(-96 + 21) % 256]
        pilots_seen.append(1.0 if p_acc.real >= 0.0 else -1.0)
    assert pilots_seen == [1.0, 1.0, 1.0, 1.0, -1.0], f"11be pilot polarities p0..p4 mismatch: {pilots_seen}"

    sp_eht = ref.fft_radix2(iq80[lsig_s + 4 * sym_len80 + 64 : lsig_s + 4 * sym_len80 + 320], inverse=False)
    g80 = [1.0, -1.0, -1.0, -1.0]
    data_k = [k for k in range(-28, 29) if k not in (0, -21, -7, 7, 21)]
    cc_vecs = [[1 if (sp_eht[((2 * sb - 3) * 32 + k) % 256].real * g80[sb]) >= 0 else 0 for k in data_k] for sb in range(4)]
    assert cc_vecs[0] == cc_vecs[2] and cc_vecs[1] == cc_vecs[3] and cc_vecs[0] != cc_vecs[1]

    _run_dir_b_bt_and_3gpp_dmrs(wavegen_bin, tmpdir)


# ---- Direction C: IVI-6.1 HiSLIP 1.1 & IEEE 488.2 Wire Conformance ----

def _hs_send(sock: socket.socket, mtype: int, ctrl: int, param: int, payload: bytes = b"") -> None:
    sock.sendall(struct.pack(">2sBBIQ", b"HS", mtype, ctrl, param, len(payload)) + payload)


def _hs_recv(sock: socket.socket) -> tuple[int, int, int, bytes]:
    buf = b""
    while len(buf) < 16:
        c = sock.recv(16 - len(buf))
        if not c:
            raise EOFError("HiSLIP header EOF")
        buf += c
    pro, mtype, ctrl, param, plen = struct.unpack(">2sBBIQ", buf)
    assert pro == b"HS", f"Invalid HiSLIP prologue {pro!r}"
    body = b""
    while len(body) < plen:
        c = sock.recv(plen - len(body))
        if not c:
            raise EOFError("HiSLIP payload EOF")
        body += c
    return mtype, ctrl, param, body


def run_direction_c_hislip_wire_conformance(hislip_port: int) -> None:
    print("[Golden-C] Verifying IVI-6.1 HiSLIP 1.1 Table 6-1/6-2 & IEEE 488.2 wire conformance...")
    # Official IVI-6.1 HiSLIP 1.1 Table 6-1 message type codes
    INITIALIZE, INITIALIZE_RESP = 0, 1
    ASYNC_LOCK, ASYNC_LOCK_RESP = 4, 5
    DATA_END = 7
    DEV_CLEAR_COMPLETE, DEV_CLEAR_ACK = 8, 9
    ASYNC_MAX_MSG, ASYNC_MAX_MSG_RESP = 15, 16
    ASYNC_INIT, ASYNC_INIT_RESP = 17, 18
    ASYNC_DEV_CLEAR, ASYNC_DEV_CLEAR_ACK = 19, 23
    ASYNC_STATUS_Q, ASYNC_STATUS_RESP = 21, 22
    ASYNC_LOCK_INFO, ASYNC_LOCK_INFO_RESP = 24, 25

    with socket.create_connection(("127.0.0.1", hislip_port), timeout=3.0) as sync_s, \
         socket.create_connection(("127.0.0.1", hislip_port), timeout=3.0) as async_s:
        _hs_send(sync_s, INITIALIZE, 0, (0x0101 << 16) | 0x4153, b"hislip0")
        mt, ov, param, _ = _hs_recv(sync_s)
        assert mt == INITIALIZE_RESP and ov in (0, 1), f"InitResp mismatch: mt={mt}"
        sid = param & 0xFFFF

        _hs_send(async_s, ASYNC_INIT, 0, sid)
        mt, _, _, _ = _hs_recv(async_s)
        assert mt == ASYNC_INIT_RESP, f"Expected AsyncInitializeResponse(18), got {mt}"

        _hs_send(async_s, ASYNC_MAX_MSG, 0, 0, struct.pack(">Q", 1048576))
        mt, _, _, pl = _hs_recv(async_s)
        assert mt == ASYNC_MAX_MSG_RESP and len(pl) == 8, f"MaxMsgResp mismatch: {mt}"

        _hs_send(async_s, ASYNC_LOCK_INFO, 0, 0)
        mt, excl, shared, _ = _hs_recv(async_s)
        assert mt == ASYNC_LOCK_INFO_RESP and excl == 0 and shared == 0

        # Request & release exclusive lock (Table 6-1 AsyncLock=4, AsyncLockResponse=5)
        _hs_send(async_s, ASYNC_LOCK, 1, 1000)
        mt, res_c, _, _ = _hs_recv(async_s)
        assert mt == ASYNC_LOCK_RESP and res_c == 1
        _hs_send(async_s, ASYNC_LOCK, 0, 0)
        mt, res_c, _, _ = _hs_recv(async_s)
        assert mt == ASYNC_LOCK_RESP and res_c == 1

        # IEEE 488.2 §11.3.2 *SRE bit 6 (0x40) masking & AsyncStatusQuery(21 -> 22)
        _hs_send(sync_s, DATA_END, 0, 1, b"*CLS; *SRE 255; *SRE?\n")
        mt, _, _, pl = _hs_recv(sync_s)
        assert mt == DATA_END and pl.decode().strip() == "191", f"*SRE bit-6 mask failed: {pl!r}"

        _hs_send(async_s, ASYNC_STATUS_Q, 0, 1)
        mt, stb, _, _ = _hs_recv(async_s)
        assert mt == ASYNC_STATUS_RESP, f"Expected AsyncStatusResponse(22), got {mt}"
        _hs_send(sync_s, DATA_END, 0, 2, b"*STB?\n")
        _, _, _, stb_pl = _hs_recv(sync_s)
        assert (stb & 0xBF) == (int(stb_pl.decode().strip()) & 0xBF)

        # AsyncDeviceClear(19) -> AsyncDeviceClearAcknowledge(23) on async + DeviceClearComplete(8)->Ack(9) on sync
        _hs_send(async_s, ASYNC_DEV_CLEAR, 0, 0)
        mt_a, _, _, _ = _hs_recv(async_s)
        assert mt_a == ASYNC_DEV_CLEAR_ACK, f"Expected AsyncDeviceClearAcknowledge(23) on async, got {mt_a}"
        _hs_send(sync_s, DEV_CLEAR_COMPLETE, 0, 0)
        mt_s, _, _, _ = _hs_recv(sync_s)
        assert mt_s == DEV_CLEAR_ACK, f"Expected DeviceClearAcknowledge(9) on sync, got {mt_s}"


def main() -> int:
    if len(sys.argv) < 3:
        print("Usage: test_golden_vectors.py <astrolabe-host> <astrolabe-wavegen> [plugins-dir]")
        return 1
    host_bin = sys.argv[1]
    wavegen_bin = sys.argv[2]
    plugins_dir = sys.argv[3] if len(sys.argv) >= 4 else ""

    scpi_port, hislip_port = alloc_free_ports(2)
    with tempfile.TemporaryDirectory(prefix="astrolabe_golden_") as tmpdir:
        cmd = [
            host_bin,
            "--device", "virtual:x410",
            "--port", str(scpi_port),
            "--hislip-port", str(hislip_port),
            "--web-port", "0",
            "--cal-db", os.path.join(tmpdir, "golden_cal.db"),
            "--loopback",
        ]
        has_plugins = bool(plugins_dir and os.path.isdir(plugins_dir))
        if has_plugins:
            cmd += ["--plugins-dir", plugins_dir]
        stderr_path = os.path.join(tmpdir, "host_stderr.log")
        with open(stderr_path, "wb") as err_f:
            proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=err_f)
            try:
                with wait_connect(scpi_port, proc) as sock:
                    run_direction_a_python_tx_to_vsa(sock, tmpdir, has_plugins)
                run_direction_b_wavegen_to_python_rx(wavegen_bin, tmpdir)
                with wait_connect(hislip_port, proc):
                    pass
                run_direction_c_hislip_wire_conformance(hislip_port)
            except BaseException:
                err_f.flush()
                if os.path.exists(stderr_path):
                    with open(stderr_path, "r", encoding="utf-8", errors="replace") as rf:
                        log_txt = rf.read().strip()
                        if log_txt:
                            print("[HOST STDERR]\n" + log_txt, file=sys.stderr)
                raise
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=3)

    print("[PASS] All bidirectional external golden-vector & HiSLIP wire checks passed!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
