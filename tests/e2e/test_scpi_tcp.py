#!/usr/bin/env python3
"""End-to-end live TCP Raw Socket, VISA HiSLIP 1.1, C-ABI Plugin & wavegen verification."""

import os
import socket
import struct
import subprocess
import sys
import tempfile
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


def query_binary_block(sock: socket.socket, cmd: str) -> bytes:
    send_cmd(sock, cmd)
    buf = b""
    while len(buf) < 2:
        buf += sock.recv(4096)
    assert buf[0:1] == b"#", f"Expected IEEE 488.2 block, got {buf[:16]!r}"
    n_digits = int(chr(buf[1]))
    while len(buf) < 2 + n_digits:
        buf += sock.recv(4096)
    payload_len = int(buf[2 : 2 + n_digits].decode("ascii"))
    total_len = 2 + n_digits + payload_len + 1
    while len(buf) < total_len:
        buf += sock.recv(65536)
    return buf[2 + n_digits : 2 + n_digits + payload_len]


def recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = b""
    while len(buf) < n:
        c = sock.recv(n - len(buf))
        if not c:
            raise RuntimeError("HiSLIP connection closed")
        buf += c
    return buf


def hislip_send(sock: socket.socket, msg_type: int, ctrl: int, param: int, payload: bytes = b"") -> None:
    hdr = struct.pack(">2sBBIQ", b"HS", msg_type, ctrl, param, len(payload))
    sock.sendall(hdr + payload)


def hislip_recv(sock: socket.socket):
    hdr = recv_exact(sock, 16)
    prologue, msg_type, ctrl, param, plen = struct.unpack(">2sBBIQ", hdr)
    assert prologue == b"HS"
    payload = recv_exact(sock, plen) if plen > 0 else b""
    return msg_type, ctrl, param, payload


def wait_connect(port: int) -> socket.socket:
    for _ in range(40):
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=2.0)
        except OSError:
            time.sleep(0.05)
    raise RuntimeError(f"Failed to connect to port {port}")


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: test_scpi_tcp.py <astrolabe-host> [astrolabe-wavegen] [plugins-dir]")
        return 1

    host_bin = sys.argv[1]
    wavegen_bin = sys.argv[2] if len(sys.argv) >= 3 else None
    plugins_dir = sys.argv[3] if len(sys.argv) >= 4 else None

    with tempfile.TemporaryDirectory(prefix="astrolabe_e2e_") as tmpdir:
        # 1. Verify standalone astrolabe-wavegen CLI (BT BLE2M + Wi-Fi 7 320M MCS13)
        if wavegen_bin:
            wf_stem = os.path.join(tmpdir, "cli_wifi7_320m")
            subprocess.run(
                [wavegen_bin, "--standard", "wifi",
                 "--params", "std=11be;bw=320;mcs=13;len=4096;idle_us=20",
                 "--out", wf_stem],
                check=True,
            )
            insp = subprocess.run(
                [wavegen_bin, "--inspect", wf_stem],
                check=True, capture_output=True, text=True,
            )
            print(insp.stdout.strip())
            assert "WIFI_11BE" in insp.stdout and "320.000 MSps" in insp.stdout

        # 2. Verify B200 GPRF, Zero-Restart Hot-Cal, Segmented 80MHz Stitching, Dynamic Range, Log, & External C-ABI Plugin
        cal_db = os.path.join(tmpdir, "e2e_cal.db")
        log_dir = os.path.join(tmpdir, "logs")
        cmd1 = [host_bin, "--bind", "127.0.0.1", "--port", "15025", "--hislip-port", "14880",
                "--device", "virtual:b200", "--cal-db", cal_db]
        if plugins_dir:
            cmd1 += ["--plugins-dir", plugins_dir]
        proc = subprocess.Popen(cmd1, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            # A. Verify live VISA HiSLIP 1.1 IVI-6.1 binary protocol handshake & query!
            with wait_connect(14880) as hsock:
                hislip_send(hsock, 0, 0, (0x0101 << 16) | 0x4153, b"hislip0")  # Initialize
                mtype, ctrl, param, _ = hislip_recv(hsock)
                assert mtype == 1 and (param >> 16) == 0x0101
                hislip_send(hsock, 7, 0, 0xFFFFFF00, b"*IDN?\n")  # DataEnd
                mtype, _, _, payload = hislip_recv(hsock)
                assert mtype == 7 and b"Astrolabe,Virtual USRP B200" in payload
                print("Live HiSLIP 1.1 *IDN?:", payload.decode().strip())

            # B. Verify Raw TCP Socket SCPI + C-ABI Zigbee plugin + Hot-Cal + Stitched Spectrum + Log
            with wait_connect(15025) as sock:
                stds = query(sock, "HW:STAN?")
                print("Registered standards:", stds)
                assert "GPRF" in stds and "BT" in stds and "WIFI" in stds
                if plugins_dir:
                    assert "ZIGB" in stds
                    send_cmd(sock, "VSA:FREQ 5.18e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL -10; :VSA:TIME 0.001")
                    send_cmd(sock, "ZIGB:INIT")
                    print("Live TCP External Zigbee Plugin:", query(sock, "FETC:ZIGB:ALL?"))

                assert query(sock, "SYST:LOG:STAT?") == "0"
                send_cmd(sock, f'SYST:LOG:DIR "{log_dir}"')
                send_cmd(sock, "SYST:LOG:STAT ON")
                assert query(sock, "SYST:LOG:STAT?") == "1"

                send_cmd(sock, "VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL -10; :VSA:TIME 0.002")
                send_cmd(sock, "GPRF:INIT")
                pre_pow = float(query(sock, "FETC:GPRF:POW?").split(",")[0])
                assert abs(pre_pow - (-10.0)) > 2.5

                send_cmd(sock, "CAL:RX:OFFS 5.18e9,40.0,3.25; :CAL:FREQ:PPM 2.0")
                assert query(sock, "CAL:COMM?") == "1"
                send_cmd(sock, "GPRF:INIT")
                post_pow = float(query(sock, "FETC:GPRF:POW?").split(",")[0])
                post_ferr = float(query(sock, "FETC:GPRF:FERR?"))
                print(f"Post-cal GPRF: power={post_pow:.3f} dBm, ferr={post_ferr:.2f} Hz")
                assert abs(post_pow - (-10.0)) < 0.1 and abs(post_ferr - 1250.0) < 0.5

                stitch_info = query(sock, "VSA:SPEC:STIT? 80e6,100e3")
                n_segs, n_bins, _ = stitch_info.split(",")
                assert int(n_segs) == 2
                raw_bytes = query_binary_block(sock, "FETC:SPEC:BIN?")
                assert len(raw_bytes) == int(n_bins) * 4

                send_cmd(sock, "GPRF:INIT req_evm_db=-45.0")
                assert query(sock, "SYST:ERR?").startswith("-222,")

                send_cmd(sock, "SYST:LOG:STAT OFF")
                assert os.path.isdir(log_dir) and len(os.listdir(log_dir)) >= 1
        finally:
            proc.terminate()
            proc.wait(timeout=3)

        # 3. Verify live TCP Bluetooth EDR3 + Wi-Fi 7 11be 320MHz 4096-QAM 2x2 MIMO loopback!
        proc2 = subprocess.Popen(
            [host_bin, "--bind", "127.0.0.1", "--port", "15026", "--hislip-port", "0",
             "--device", "virtual:x410", "--loopback", "--cal-db", os.path.join(tmpdir, "x410.db")],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        try:
            with wait_connect(15026) as sock:
                send_cmd(sock, "CAL:RX:OFFS 2.441e9,30.0,3.25; :CAL:RX:OFFS 6.265e9,25.0,3.25; :CAL:FREQ:PPM 2.0; :CAL:COMM")
                send_cmd(sock, "VSA:FREQ 2.441e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL 0; :VSA:TIME 0.0012")
                send_cmd(sock, "VSG:FREQ 2.441e9; :VSG:POW -10.0; :VSG:PLAY:COUN 100")
                wf_stem = os.path.join(tmpdir, "tcp_edr3")
                query(sock, f'VSG:WAVE:GEN? "{wf_stem}",BT,"mode=edr3;payload=prbs9;len=120;srate=8e6;idle_us=100"')
                send_cmd(sock, "VSG:PLAY:STAT ON; :BT:MODE EDR3; :BT:INIT")
                devm = query(sock, "FETC:BT:DEVM?")
                print(f"Live TCP BT EDR3 DEVM: {devm}")
                assert float(devm.split(",")[0]) < 3.0 and query(sock, "FETC:BT:PASS?") == "1"

                # Wi-Fi 7 11be 320 MHz 4096-QAM 2x2 MIMO over live TCP!
                send_cmd(sock, "VSA:FREQ 6.265e9; :VSA:SRAT 320e6; :VSA:BW 320e6; :VSA:REFL 5; :VSA:TIME 0.00025; :VSA:CHAN 0,1")
                send_cmd(sock, "VSG:FREQ 6.265e9; :VSG:POW -10.0")
                w7_stem = os.path.join(tmpdir, "tcp_eht320_2x2")
                query(sock, f'VSG:WAVE:GEN? "{w7_stem}",WIFI,"std=11be;bw=320;mcs=13;nss=2;gi=0.8;len=8192;srate=320e6;idle_us=30"')
                send_cmd(sock, "VSG:PLAY:STAT ON; :WIFI:MODE AUTO; :WIFI:INIT mcs=13")
                evm7 = query(sock, "FETC:WIFI:EVM?")
                p7 = query(sock, "FETC:WIFI:PASS?")
                cons7 = query_binary_block(sock, "FETC:WIFI:TRAC:CONS?")
                print(f"Live TCP Wi-Fi 7 320M 4096-QAM 2x2 MIMO EVM: {evm7}, pass={p7}, cons_bytes={len(cons7)}")
                assert float(evm7.split(",")[0]) < -42.0 and p7 == "1" and len(cons7) > 100
        finally:
            proc2.terminate()
            proc2.wait(timeout=3)

    print("[PASS] All live TCP, HiSLIP 1.1, C-ABI Plugin & Wi-Fi 7 end-to-end checks succeeded!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
