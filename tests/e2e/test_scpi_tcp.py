#!/usr/bin/env python3
"""End-to-end live TCP Raw Socket, VISA HiSLIP 1.1, C-ABI Plugin & wavegen verification."""

from __future__ import annotations

import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time


def send_cmd(sock: socket.socket, cmd: str) -> None:
    sock.sendall((cmd + "\n").encode("utf-8"))


def query(sock: socket.socket, cmd: str) -> str:
    send_cmd(sock, cmd)
    buf = b""
    while not buf.endswith(b"\n"):
        chunk = sock.recv(65536)
        if not chunk:
            raise RuntimeError(f"Connection closed while waiting for response to {cmd}")
        buf += chunk
    return buf.decode("utf-8").strip()


def recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = b""
    while len(buf) < n:
        c = sock.recv(n - len(buf))
        if not c:
            raise EOFError("Socket connection closed before receiving expected bytes")
        buf += c
    return buf


def query_binary_block(sock: socket.socket, cmd: str) -> bytes:
    send_cmd(sock, cmd)
    hdr = recv_exact(sock, 2)
    assert hdr[0:1] == b"#", f"Expected IEEE 488.2 block, got {hdr!r}"
    n_digits = int(chr(hdr[1]))
    payload_len = int(recv_exact(sock, n_digits).decode("ascii"))
    body = recv_exact(sock, payload_len + 1)
    return body[:payload_len]


def hislip_send(sock: socket.socket, msg_type: int, ctrl: int, param: int, payload: bytes = b"") -> None:
    hdr = struct.pack(">2sBBIQ", b"HS", msg_type, ctrl, param, len(payload))
    sock.sendall(hdr + payload)


def hislip_recv(sock: socket.socket):
    hdr = recv_exact(sock, 16)
    prologue, msg_type, ctrl, param, plen = struct.unpack(">2sBBIQ", hdr)
    assert prologue == b"HS"
    payload = recv_exact(sock, plen) if plen > 0 else b""
    return msg_type, ctrl, param, payload


def alloc_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def alloc_free_ports(count: int) -> list[int]:
    socks = []
    ports = []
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


def stop_proc(proc: subprocess.Popen) -> None:
    proc.terminate()
    try:
        proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=3)


def dump_log_tail(path: str) -> str:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return f.read()[-2000:]
    except OSError:
        return ""


def wait_connect(port: int, proc: subprocess.Popen | None = None, stderr_path: str = "") -> socket.socket:
    for _ in range(200):
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(
                f"astrolabe-host exited early (rc={proc.returncode}): {dump_log_tail(stderr_path)}"
            )
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=2.0)
        except OSError:
            time.sleep(0.05)
    raise RuntimeError(f"Failed to connect to port {port}: {dump_log_tail(stderr_path)}")


def _verify_wavegen_cli(wavegen_bin: str, tmpdir: str) -> None:
    wf_stem = os.path.join(tmpdir, "cli_wifi7_320m")
    subprocess.run([wavegen_bin, "--standard", "wifi", "--params", "std=11be;bw=320;mcs=13;len=4096;idle_us=20", "--out", wf_stem], check=True)
    insp = subprocess.run([wavegen_bin, "--inspect", wf_stem], check=True, capture_output=True, text=True)
    assert "WIFI_11BE" in insp.stdout and "320.000 MSps" in insp.stdout

    mimo_stem = os.path.join(tmpdir, "cli_wifi_2x2")
    subprocess.run([wavegen_bin, "--standard", "wifi", "--params", "std=11ac;bw=20;mcs=7;nss=2;len=256;srate=20e6;idle_us=20", "--out", mimo_stem], check=True)
    insp_mimo = subprocess.run([wavegen_bin, "--inspect", mimo_stem], check=True, capture_output=True, text=True)
    found_dur = False
    for line in insp_mimo.stdout.splitlines():
        if "Samples/Ch" in line and " us)" in line:
            dur_us = float(line.split("(")[1].split(" us)")[0])
            assert 50.0 < dur_us < 250.0, f"Unexpected 2x2 MIMO duration {dur_us} us"
            found_dur = True
    assert found_dur, f"Missing Samples/Ch duration line in --inspect output:\n{insp_mimo.stdout}"

    lte_stem = os.path.join(tmpdir, "cli_lte_rmc")
    subprocess.run([wavegen_bin, "--standard", "lte", "--params", "preset=R.9;bw=20", "--out", lte_stem], check=True)
    insp_lte = subprocess.run([wavegen_bin, "--inspect", lte_stem], check=True, capture_output=True, text=True)
    assert "LTE" in insp_lte.stdout and "30.720 MSps" in insp_lte.stdout

    nr_stem = os.path.join(tmpdir, "cli_nr5g_100m")
    subprocess.run([wavegen_bin, "--standard", "nr5g", "--params", "dir=UL;ch=PUSCH;bw=100;scs=30;mcs=20;rb_start=0;rb_len=273", "--out", nr_stem], check=True)
    insp_nr = subprocess.run([wavegen_bin, "--inspect", nr_stem], check=True, capture_output=True, text=True)
    assert "NR5G" in insp_nr.stdout and "122.880 MSps" in insp_nr.stdout


def _verify_b200_tcp_cal_and_stitch(sock: socket.socket, log_dir: str, plugins_dir: str | None) -> None:
    stds = query(sock, "HW:STAN?")
    for req_std in ("GPRF", "BT", "WIFI", "LTE", "NR5G"):
        assert req_std in stds, f"Missing {req_std} in HW:STAN?: {stds}"
    if plugins_dir:
        assert "ZIGB" in stds
        send_cmd(sock, "VSA:FREQ 5.18e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL -10; :VSA:TIME 0.001; :ZIGB:INIT")
        zigb_all = query(sock, "FETC:ZIGB:ALL?")
        assert "POWER_RMS" in zigb_all and "EVM_RMS_PCT" in zigb_all, f"Unexpected ZIGB metrics: {zigb_all}"
        assert query(sock, "SYST:ERR?").startswith("0,")

    assert query(sock, "SYST:LOG:STAT?") == "0"
    send_cmd(sock, f'SYST:LOG:DIR "{log_dir}"; :SYST:LOG:STAT ON')
    assert query(sock, "SYST:LOG:STAT?") == "1"

    send_cmd(sock, "VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL -10; :VSA:TIME 0.002; :GPRF:INIT")
    assert abs(float(query(sock, "FETC:GPRF:POW?").split(",")[0]) - (-10.0)) > 2.5

    send_cmd(sock, "ROUT:FIXT CAL_CABLE; :ROUT:VSA1:LOSS:TABL 5.18e9,10.0; :ROUT:VSG1:LOSS:TABL 5.18e9,8.0")
    assert abs(float(query(sock, "CAL:VSA:MEAS? 0.0").split(",")[0]) - 3.25) < 0.1
    assert abs(float(query(sock, "CAL:FREQ:MEAS? 1250.0").split(",")[0]) - 2.0) < 0.05
    send_cmd(sock, "VSG:FREQ 5.18e9; :VSG:POW -10.0; :CAL:VSG:CW ON")
    assert query(sock, "CAL:VSG:CW?") == "1"
    assert abs(float(query(sock, "CAL:VSG:MEAS? -19.5").split(",")[0]) - 1.5) < 1e-3
    send_cmd(sock, "CAL:VSG:CW OFF")
    assert query(sock, "CAL:COMM?") == "1"

    send_cmd(sock, "ROUT:FIXT DEFAULT; :GPRF:INIT")
    assert abs(float(query(sock, "FETC:GPRF:POW?").split(",")[0]) - (-10.0)) < 0.1
    assert abs(float(query(sock, "FETC:GPRF:FERR?")) - 1250.0) < 0.5

    send_cmd(sock, "ROUT:FIXT JIG_A; :ROUT:PORT1:LOSS:TABL 2.4e9,1.0,5.18e9,2.5,6.0e9,4.0; :GPRF:INIT")
    assert abs(float(query(sock, "FETC:GPRF:POW?").split(",")[0]) - (-7.5)) < 0.1
    send_cmd(sock, "GPRF:INIT vsa_loss_db=5.0")
    assert abs(float(query(sock, "FETC:GPRF:POW?").split(",")[0]) - (-5.0)) < 0.1
    send_cmd(sock, "VSG:FREQ 5.18e9; :VSG:LOSS AUTO")
    assert abs(float(query(sock, "VSG:LOSS:EFF?")) - 2.5) < 1e-3
    send_cmd(sock, "ROUT:FIXT DEFAULT")

    n_segs, n_bins, _ = query(sock, "VSA:SPEC:STIT? 80e6,100e3").split(",")
    assert int(n_segs) == 2 and len(query_binary_block(sock, "FETC:SPEC:BIN?")) == int(n_bins) * 4
    send_cmd(sock, "GPRF:INIT req_evm_db=-45.0")
    assert query(sock, "SYST:ERR?").startswith("-222,")
    send_cmd(sock, "SYST:LOG:STAT OFF")
    assert query(sock, "SYST:LOG:STAT?") == "0"
    assert os.path.isdir(log_dir) and len(os.listdir(log_dir)) >= 1


def _run_stage1_b200_hislip_and_cal(host_bin: str, tmpdir: str, plugins_dir: str | None) -> None:
    cal_db, log_dir = os.path.join(tmpdir, "e2e_cal.db"), os.path.join(tmpdir, "logs")
    tcp_port1, hislip_port1 = alloc_free_ports(2)
    cmd1 = [host_bin, "--bind", "127.0.0.1", "--port", str(tcp_port1), "--hislip-port", str(hislip_port1),
            "--web-port", "0", "--device", "virtual:b200", "--cal-db", cal_db]
    if plugins_dir:
        cmd1 += ["--plugins-dir", plugins_dir]
    out1, err1 = os.path.join(tmpdir, "host1.out"), os.path.join(tmpdir, "host1.err")
    with open(out1, "w", encoding="utf-8") as f_out1, open(err1, "w", encoding="utf-8") as f_err1:
        proc = subprocess.Popen(cmd1, stdout=f_out1, stderr=f_err1)
        try:
            with wait_connect(hislip_port1, proc, err1) as hsock, wait_connect(hislip_port1, proc, err1) as hasync:
                hislip_send(hsock, 0, 0, (0x0101 << 16) | 0x4153, b"hislip0")
                mtype, _, param, _ = hislip_recv(hsock)
                assert mtype == 1 and (param >> 16) == 0x0101
                hislip_send(hasync, 17, 0, param & 0xFFFF)
                assert hislip_recv(hasync)[0] == 18
                hislip_send(hasync, 21, 0, 0)
                assert hislip_recv(hasync)[0] == 22
                hislip_send(hsock, 7, 0, 0xFFFFFF00, b"*IDN?\n")
                mtype, _, _, payload = hislip_recv(hsock)
                assert mtype == 7 and b"Astrolabe,Virtual USRP B200" in payload
            with wait_connect(tcp_port1, proc, err1) as sock:
                _verify_b200_tcp_cal_and_stitch(sock, log_dir, plugins_dir)
        except Exception:
            print("host1 stderr:\n" + dump_log_tail(err1), file=sys.stderr)
            raise
        finally:
            stop_proc(proc)


def _run_stage2_x410_loopback(host_bin: str, tmpdir: str) -> None:
    tcp_port2 = alloc_free_port()
    out2, err2 = os.path.join(tmpdir, "host2.out"), os.path.join(tmpdir, "host2.err")
    with open(out2, "w", encoding="utf-8") as f_out2, open(err2, "w", encoding="utf-8") as f_err2:
        proc2 = subprocess.Popen(
            [host_bin, "--bind", "127.0.0.1", "--port", str(tcp_port2), "--hislip-port", "0", "--web-port", "0",
             "--device", "virtual:x410", "--loopback", "--cal-db", os.path.join(tmpdir, "x410.db")],
            stdout=f_out2, stderr=f_err2)
        try:
            with wait_connect(tcp_port2, proc2, err2) as sock:
                send_cmd(sock, "CAL:VSA:OFFS 2.441e9,30.0,3.25; :CAL:VSA:OFFS 6.265e9,25.0,3.25; :CAL:FREQ:PPM 2.0; :CAL:COMM")
                send_cmd(sock, "VSA:FREQ 2.441e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL 0; :VSA:TIME 0.0012; :VSG:FREQ 2.441e9; :VSG:POW -10.0; :VSG:PLAY:COUN 100")
                query(sock, f'VSG:WAVE:GEN? "{os.path.join(tmpdir, "tcp_edr3")}",BT,"mode=edr3;payload=prbs9;len=120;srate=8e6;idle_us=100"')
                send_cmd(sock, "VSG:PLAY:STAT ON; :BT:MODE EDR3; :BT:INIT")
                assert float(query(sock, "FETC:BT:DEVM?").split(",")[0]) < 3.0 and query(sock, "FETC:BT:PASS?") == "1"

                send_cmd(sock, "VSA:FREQ 6.265e9; :VSA:SRAT 320e6; :VSA:BW 320e6; :VSA:REFL 5; :VSA:TIME 0.00025; :VSA:CHAN 0,1; :VSG:FREQ 6.265e9; :VSG:POW -10.0")
                query(sock, f'VSG:WAVE:GEN? "{os.path.join(tmpdir, "tcp_eht320_2x2")}",WIFI,"std=11be;bw=320;mcs=13;nss=2;gi=0.8;len=8192;srate=320e6;idle_us=30"')
                send_cmd(sock, "VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT mcs=13")
                assert float(query(sock, "FETC:WIFI:EVM?").split(",")[0]) < -42.0 and query(sock, "FETC:WIFI:PASS?") == "1"
                assert float(query(sock, "FETC:WIFI:PAYLOAD_CRC_PASS?")) > 0.5 and len(query_binary_block(sock, "FETC:WIFI:TRAC:CONS?")) > 100

                send_cmd(sock, "CAL:VSA:OFFS 1.95e9,25.0,3.25; :CAL:VSA:OFFS 3.5e9,25.0,3.25; :CAL:COMM")
                send_cmd(sock, "VSA:CHAN 0; :VSA:FREQ 1.95e9; :VSA:SRAT 30.72e6; :VSA:BW 30.72e6; :VSA:REFL 0; :VSA:TIME 0.0022")
                send_cmd(sock, 'VSG:FREQ 1.95e9; :VSG:POW -10.0; :VSG:PLAY:STAT ON,LTE,"dir=UL;ch=PUSCH;bw=20;mcs=24;rb_start=0;rb_len=100"')
                send_cmd(sock, "LTE:CC0:BW 20; :LTE:CC0:PUSCh:RB 0,100; :LTE:CC0:PUSCh:MCS 24; :LTE:INIT")
                assert float(query(sock, "FETC:LTE:EVM_RMS_PCT?")) < 1.5 and query(sock, "FETC:LTE:PASS?") == "1" and float(query(sock, "FETC:LTE:CRC_PASS?")) > 0.5

                send_cmd(sock, "VSA:FREQ 3.5e9; :VSA:SRAT 122.88e6; :VSA:BW 122.88e6; :VSA:REFL 0; :VSA:TIME 0.0012")
                send_cmd(sock, 'VSG:FREQ 3.5e9; :VSG:POW -10.0; :VSG:PLAY:STAT ON,NR5G,"dir=UL;ch=PUSCH;bw=100;scs=30;mcs=20;rb_start=0;rb_len=273"')
                send_cmd(sock, "NR5G:CC0:BW 100; :NR5G:CC0:SCS 30; :NR5G:CC0:PUSCh:RB 0,273; :NR5G:CC0:PUSCh:MCS 20; :NR5G:INIT")
                assert float(query(sock, "FETC:NR5G:EVM_RMS_PCT?")) < 1.5 and query(sock, "FETC:NR5G:PASS?") == "1" and float(query(sock, "FETC:NR5G:CRC_PASS?")) > 0.5
        except Exception:
            print("host2 stderr:\n" + dump_log_tail(err2), file=sys.stderr)
            raise
        finally:
            stop_proc(proc2)


def _run_inst_port_client(proc3: subprocess.Popen, err3: str, spec: tuple, thread_errors: list[str]) -> None:
    p, inst_name, ch, freq, pwr, rx_loss = spec
    try:
        with wait_connect(p, proc3, err3) as s:
            assert f"{inst_name},ch={ch},port={p}" in query(s, "SYST:INST?")
            send_cmd(s, f"VSA:FREQ {freq}; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.0005; "
                        f":VSA:LOSS {rx_loss}; :VSG:FREQ {freq}; :VSG:POW {pwr}; :VSG:PLAY:STAT ON,GPRF")
            for _ in range(8):
                send_cmd(s, "GPRF:INIT")
                meas_pow = float(query(s, "FETC:GPRF:POW?").split(",")[0])
                assert abs(float(query(s, "VSA:FREQ?")) - freq) < 1.0
                assert abs(meas_pow - (pwr + rx_loss)) < 0.25
                assert query(s, "SYST:ERR?").startswith("0,")
            send_cmd(s, "VSG:PLAY:STAT OFF")
            assert query(s, "VSG:PLAY:STAT?") == "0"
    except Exception as exc:  # noqa: BLE001
        thread_errors.append(f"{inst_name}: {exc}")


def _run_stage3_multi_inst_ports(host_bin: str, tmpdir: str) -> None:
    tcp_port3, hislip_port3, ip1, ip2, ip3, ip4 = alloc_free_ports(6)
    out3, err3 = os.path.join(tmpdir, "host3.out"), os.path.join(tmpdir, "host3.err")
    with open(out3, "w", encoding="utf-8") as f_out3, open(err3, "w", encoding="utf-8") as f_err3:
        proc3 = subprocess.Popen(
            [host_bin, "--bind", "127.0.0.1", "--port", str(tcp_port3), "--inst-ports", f"{ip1},{ip2},{ip3},{ip4}",
             "--hislip-port", str(hislip_port3), "--web-port", "0", "--device", "virtual:x410", "--loopback",
             "--cal-db", os.path.join(tmpdir, "x410_inst.db")],
            stdout=f_out3, stderr=f_err3)
        try:
            with wait_connect(hislip_port3, proc3, err3) as hs1, wait_connect(hislip_port3, proc3, err3) as hs2:
                hislip_send(hs1, 0, 0, (0x0101 << 16) | 0x4153, b"inst1")
                hislip_send(hs2, 0, 0, (0x0101 << 16) | 0x4153, b"inst2")
                assert hislip_recv(hs1)[0] == 1 and hislip_recv(hs2)[0] == 1
                hislip_send(hs1, 7, 0, 0xFFFFFF00, b"SYST:INST?\n")
                hislip_send(hs2, 7, 0, 0xFFFFFF00, b"SYST:INST?\n")
                assert b"INST1,ch=0" in hislip_recv(hs1)[3] and b"INST2,ch=1" in hislip_recv(hs2)[3]

            with wait_connect(tcp_port3, proc3, err3) as gsock:
                send_cmd(gsock, "CAL:VSA:OFFS 2.412e9,30.0,3.25; :CAL:VSA:OFFS 5.18e9,30.0,3.25; "
                                ":CAL:VSA:OFFS 5.24e9,30.0,3.25; :CAL:VSA:OFFS 6.105e9,30.0,3.25; :CAL:FREQ:PPM 2.0; :CAL:COMM")
                assert query(gsock, "CAL:COMM?") != "0"

            inst_specs = [(ip1, "INST1", 0, 5.18e9, -20.0, 1.5), (ip2, "INST2", 1, 2.412e9, -18.0, 2.5),
                          (ip3, "INST3", 2, 5.24e9, -15.0, 3.0), (ip4, "INST4", 3, 6.105e9, -22.0, 0.5)]
            thread_errors: list[str] = []
            threads = [threading.Thread(target=_run_inst_port_client, args=(proc3, err3, sp, thread_errors)) for sp in inst_specs]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
            assert not thread_errors, f"Multi-INST TCP errors: {thread_errors}"
        except Exception:
            print("host3 stderr:\n" + dump_log_tail(err3), file=sys.stderr)
            raise
        finally:
            stop_proc(proc3)


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: test_scpi_tcp.py <astrolabe-host> [astrolabe-wavegen] [plugins-dir]")
        return 1
    host_bin = sys.argv[1]
    wavegen_bin = sys.argv[2] if len(sys.argv) >= 3 else None
    plugins_dir = sys.argv[3] if len(sys.argv) >= 4 else None
    with tempfile.TemporaryDirectory(prefix="astrolabe_e2e_") as tmpdir:
        if wavegen_bin:
            _verify_wavegen_cli(wavegen_bin, tmpdir)
        _run_stage1_b200_hislip_and_cal(host_bin, tmpdir, plugins_dir)
        _run_stage2_x410_loopback(host_bin, tmpdir)
        _run_stage3_multi_inst_ports(host_bin, tmpdir)
    print("[PASS] All live TCP, HiSLIP 1.1, C-ABI Plugin & Wi-Fi 7 end-to-end checks succeeded!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
