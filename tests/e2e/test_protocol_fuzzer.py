#!/usr/bin/env python3
"""Concurrent live network protocol fuzzer for Astrolabe Raw SCPI TCP, HiSLIP 1.1 & HTTP/SSE."""

from __future__ import annotations

import json
import os
import random
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time


def alloc_free_ports(count: int) -> list[int]:
    socks = [socket.socket(socket.AF_INET, socket.SOCK_STREAM) for _ in range(count)]
    ports: list[int] = []
    try:
        for s in socks:
            s.bind(("127.0.0.1", 0))
            ports.append(s.getsockname()[1])
    finally:
        for s in socks:
            s.close()
    return ports


def wait_connect(port: int, proc: subprocess.Popen, stderr_path: str = "", timeout_s: float = 8.0) -> socket.socket:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            err = open(stderr_path, "r", encoding="utf-8", errors="replace").read() if stderr_path and os.path.exists(stderr_path) else ""
            raise RuntimeError(f"astrolabe-host exited early ({proc.returncode}): {err}")
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=1.5)
        except OSError:
            time.sleep(0.03)
    raise TimeoutError(f"Timed out connecting to 127.0.0.1:{port}")


def recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise EOFError("Unexpected EOF")
        buf += chunk
    return bytes(buf)


def hs_frame(msg_type: int, ctrl: int, param: int, payload: bytes = b"") -> bytes:
    return struct.pack(">2sBBIQ", b"HS", msg_type & 0xFF, ctrl & 0xFF, param & 0xFFFFFFFF, len(payload)) + payload


def fuzz_scpi_worker(port: int, seed: int, iters: int, errors: list[str]) -> None:
    rng = random.Random(seed)
    payloads = [
        b"",
        b"\x00\xff\xfe*IDN?\r\n",
        b"VSG:WAVE:DATA #9999999999abc",
        b"VSG:WAVE:DATA #0\n*IDN?\n",
        b":" * 2048 + b"\n",
        b";" * 1024 + b"\n",
        b'VSA:FREQ 1e309; VSA:SRAT -1; WIFI:INIT "unterminated\n',
        b"*SRE 9999999999999999; *ESE -50; SYST:ERR?\n" * 20,
    ]
    try:
        for i in range(iters):
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=1.5) as s:
                    s.settimeout(0.15)
                    mode = i % 5
                    if mode == 0:
                        continue  # Half-open immediate close
                    if mode == 1:
                        blob = bytes(rng.getrandbits(8) for _ in range(rng.randint(1, 512)))
                        s.sendall(blob)
                    elif mode == 2:
                        msg = payloads[rng.randrange(len(payloads))]
                        for b in msg[:24]:
                            s.sendall(bytes([b]))
                    else:
                        s.sendall(payloads[rng.randrange(len(payloads))])
                    try:
                        _ = s.recv(1024)
                    except OSError:
                        pass
            except (OSError, EOFError):
                pass
    except Exception as exc:  # noqa: BLE001
        errors.append(f"scpi_worker: {exc}")


def _drop_exclusive_hislip_lock(port: int) -> None:
    with socket.create_connection(("127.0.0.1", port), timeout=1.5) as ss, \
         socket.create_connection(("127.0.0.1", port), timeout=1.5) as as_:
        ss.settimeout(0.5)
        as_.settimeout(0.5)
        ss.sendall(hs_frame(0, 0, (0x0101 << 16) | 0x4153, b"hislip0"))
        _, mt, _, param, plen = struct.unpack(">2sBBIQ", recv_exact(ss, 16))
        if plen:
            _ = recv_exact(ss, plen)
        if mt == 1:
            as_.sendall(hs_frame(17, 0, param & 0xFFFF))
            _ = recv_exact(as_, 16)
            as_.sendall(hs_frame(4, 1, 50))
            _ = recv_exact(as_, 16)


def fuzz_hislip_worker(port: int, seed: int, iters: int, errors: list[str]) -> None:
    rng = random.Random(seed)
    try:
        for i in range(iters):
            try:
                mode = i % 7
                if mode == 0:
                    bad_len = 0xFFFFFFFFFFFFFFFF if (i & 1) else (128 * 1024 * 1024)
                    with socket.create_connection(("127.0.0.1", port), timeout=1.5) as s:
                        s.settimeout(0.2)
                        s.sendall(struct.pack(">2sBBIQ", b"HS", 7, 0, 1, bad_len) + b"ABCD")
                        _ = s.recv(64)
                elif mode == 1:
                    with socket.create_connection(("127.0.0.1", port), timeout=1.5) as s:
                        s.sendall(b"XX\x00\x00" if (i & 1) else b"HS\x00\x00\x00")
                elif mode == 2:
                    pl = bytes(rng.getrandbits(8) for _ in range(rng.randint(0, 64)))
                    with socket.create_connection(("127.0.0.1", port), timeout=1.5) as s:
                        s.settimeout(0.15)
                        s.sendall(hs_frame(rng.randint(0, 255), rng.randint(0, 255), rng.getrandbits(32), pl))
                        _ = s.recv(128)
                elif mode == 3:
                    _drop_exclusive_hislip_lock(port)
                else:
                    with socket.create_connection(("127.0.0.1", port), timeout=1.5) as ss:
                        ss.settimeout(0.25)
                        ss.sendall(hs_frame(0, 0, (0x0101 << 16) | 0x4153, b"hislip0"))
                        _ = ss.recv(64)
                        ss.sendall(hs_frame(6, 0, 1, b"*IDN?; "))
                        ss.sendall(hs_frame(rng.choice([6, 7, 8, 19, 21, 99, 250]), 0, 2, b"\xff\x00\n"))
                        _ = ss.recv(256)
            except (OSError, EOFError):
                pass
    except Exception as exc:  # noqa: BLE001
        errors.append(f"hislip_worker: {exc}")


def fuzz_http_worker(port: int, seed: int, iters: int, errors: list[str]) -> None:
    rng = random.Random(seed)
    reqs = [
        b"GET /../../../etc/passwd HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n",
        b"GET /%2e%2e/%2e%2e/CMakeLists.txt%00.js HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n",
        b"POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 99999999999999999999\r\n\r\n{}",
        b"POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: -10\r\n\r\n{}",
        b"POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: 2\r\nContent-Length: 4\r\n\r\n{}",
        b"POST /api/v1/scpi HTTP/1.1\r\nHost: 127.0.0.1\r\nTransfer-Encoding: chunked\r\n\r\n0\r\n\r\n",
        b"PATCH /api/v1/inst/GLOBAL/vsa HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Astrolabe-Control: UNLOCK\r\nContent-Length: 38\r\n\r\n"
        + b"[" * 38,
        b"GET /api/v1/events HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n",
        b"BAD REQUEST LINE\r\n\r\n",
        b"GET /api/v1/info HTTP/1.1\r\nBad Header : 1\r\nHost: 127.0.0.1\r\n\r\n",
    ]
    try:
        for i in range(iters):
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=1.5) as s:
                    s.settimeout(0.2)
                    if i % 5 == 0:
                        s.sendall(bytes(rng.getrandbits(8) for _ in range(rng.randint(1, 300))))
                    else:
                        s.sendall(reqs[rng.randrange(len(reqs))])
                    try:
                        _ = s.recv(1024)
                    except OSError:
                        pass
            except (OSError, EOFError):
                pass
    except Exception as exc:  # noqa: BLE001
        errors.append(f"http_worker: {exc}")


def _verify_post_fuzz_web_and_sse(web_port: int) -> None:
    with socket.create_connection(("127.0.0.1", web_port), timeout=3.0) as ws:
        ws.sendall(b"GET /api/v1/info HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n")
        raw = b""
        while chunk := ws.recv(4096):
            raw += chunk
        head, body = raw.split(b"\r\n\r\n", 1)
        assert b"200 OK" in head.splitlines()[0], f"Post-fuzz HTTP failed: {head!r}"
        parsed = json.loads(body.decode("utf-8"))
        assert "version" in parsed and isinstance(parsed.get("standards"), list)

    deadline = time.monotonic() + 3.0
    sse_head = b""
    while time.monotonic() < deadline:
        with socket.create_connection(("127.0.0.1", web_port), timeout=3.0) as es:
            es.settimeout(2.0)
            es.sendall(b"GET /api/v1/events HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n")
            sse_head = b""
            while b"\"connected\"" not in sse_head and len(sse_head) < 4096:
                chunk = es.recv(512)
                if not chunk:
                    break
                sse_head += chunk
            if b"200 OK" in sse_head and b"\"connected\"" in sse_head:
                return
        time.sleep(0.05)
    raise AssertionError(f"SSE slot leaked after fuzz: {sse_head!r}")


def _verify_post_fuzz_scpi(scpi_port: int) -> None:
    deadline = time.monotonic() + 3.0
    last_err = ""
    while time.monotonic() < deadline:
        with socket.create_connection(("127.0.0.1", scpi_port), timeout=3.0) as s:
            s.sendall(b"*CLS; *IDN?; SYST:ERR?\n")
            line = b""
            while not line.endswith(b"\n"):
                chunk = s.recv(256)
                assert chunk, "EOF on post-fuzz SCPI check"
                line += chunk
            parts = line.decode("utf-8", "replace").strip().split(";", 1)
            assert len(parts) == 2 and "Astrolabe" in parts[0], f"Unexpected post-fuzz *IDN?: {line!r}"
            last_err = parts[1].strip()
            if last_err.startswith("0,"):
                return
        time.sleep(0.05)
    raise AssertionError(f"Post-fuzz error queue did not settle cleanly: {last_err}")


def verify_post_fuzz_health(scpi_port: int, hislip_port: int, web_port: int) -> None:
    _verify_post_fuzz_scpi(scpi_port)

    with socket.create_connection(("127.0.0.1", hislip_port), timeout=3.0) as ss, \
         socket.create_connection(("127.0.0.1", hislip_port), timeout=3.0) as as_:
        ss.sendall(hs_frame(0, 0, (0x0101 << 16) | 0x4153, b"hislip0"))
        _, mt, _, param, plen = struct.unpack(">2sBBIQ", recv_exact(ss, 16))
        if plen:
            _ = recv_exact(ss, plen)
        assert mt == 1, f"Post-fuzz HiSLIP Init failed: {mt}"
        as_.sendall(hs_frame(17, 0, param & 0xFFFF))
        _, mt_a, _, _, _ = struct.unpack(">2sBBIQ", recv_exact(as_, 16))
        assert mt_a == 18, f"Post-fuzz HiSLIP AsyncInit failed: {mt_a}"
        as_.sendall(hs_frame(4, 1, 500))
        _, mt_l, lock_res, _, _ = struct.unpack(">2sBBIQ", recv_exact(as_, 16))
        assert mt_l == 5 and lock_res == 1, f"Orphan HiSLIP lock leaked! mt={mt_l}, res={lock_res}"
        as_.sendall(hs_frame(4, 0, 0))
        _ = recv_exact(as_, 16)

    _verify_post_fuzz_web_and_sse(web_port)


def _run_fuzz_workers(scpi_port: int, hislip_port: int, web_port: int, iters: int) -> None:
    errors: list[str] = []
    threads = [
        threading.Thread(target=fuzz_scpi_worker, args=(scpi_port, 101, iters, errors)),
        threading.Thread(target=fuzz_scpi_worker, args=(scpi_port, 102, iters, errors)),
        threading.Thread(target=fuzz_hislip_worker, args=(hislip_port, 201, iters, errors)),
        threading.Thread(target=fuzz_hislip_worker, args=(hislip_port, 202, iters, errors)),
        threading.Thread(target=fuzz_http_worker, args=(web_port, 301, iters, errors)),
        threading.Thread(target=fuzz_http_worker, args=(web_port, 302, iters, errors)),
    ]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=30.0)
        assert not t.is_alive(), "Fuzz worker thread hung!"
    assert not errors, f"Worker exceptions: {errors}"


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: test_protocol_fuzzer.py <astrolabe-host> [plugins-dir]")
        return 1
    host_bin = sys.argv[1]
    plugins_dir = sys.argv[2] if len(sys.argv) >= 3 else ""
    iters = int(os.environ.get("ASTROLABE_PROTO_FUZZ_ITERS", "70"))

    scpi_port, hislip_port, web_port = alloc_free_ports(3)
    with tempfile.TemporaryDirectory(prefix="astrolabe_proto_fuzz_") as tmpdir:
        cmd = [
            host_bin, "--device", "virtual:x410",
            "--port", str(scpi_port), "--hislip-port", str(hislip_port),
            "--web-port", str(web_port), "--cal-db", os.path.join(tmpdir, "fuzz_cal.db"),
            "--loopback",
        ]
        if plugins_dir and os.path.isdir(plugins_dir):
            cmd += ["--plugins-dir", plugins_dir]
        stderr_path = os.path.join(tmpdir, "host_stderr.log")
        with open(stderr_path, "wb") as err_f:
            proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=err_f)
            try:
                for ready_port in (scpi_port, hislip_port, web_port):
                    with wait_connect(ready_port, proc, stderr_path):
                        pass
                _run_fuzz_workers(scpi_port, hislip_port, web_port, iters)
                assert proc.poll() is None, f"astrolabe-host crashed during protocol fuzzing! rc={proc.returncode}"
                verify_post_fuzz_health(scpi_port, hislip_port, web_port)
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=3)

    print("[PASS] Concurrent Raw TCP + HiSLIP 1.1 + HTTP/SSE protocol fuzzer passed!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
