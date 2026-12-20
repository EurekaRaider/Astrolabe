#!/usr/bin/env python3
"""Live end-to-end verification for Astrolabe embedded Web Console (HTTP, Binary Traces, SSE, Auth)."""

from __future__ import annotations

import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request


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
        proc.wait(timeout=4)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=4)


def http_req(base: str, method: str, path: str, body=None, headers=None):
    data = json.dumps(body).encode("utf-8") if body is not None else None
    hdrs = dict(headers or {})
    if data is not None and "Content-Type" not in hdrs:
        hdrs["Content-Type"] = "application/json"
    req = urllib.request.Request(base + path, data=data, headers=hdrs, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5.0) as resp:
            return resp.status, resp.headers.get("Content-Type", ""), resp.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers.get("Content-Type", ""), e.read()


def dump_log_tail(path: str) -> str:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return f.read()[-2000:]
    except OSError:
        return ""


def wait_http(base: str, proc: subprocess.Popen | None = None, stderr_path: str = "") -> None:
    for _ in range(200):
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(
                f"astrolabe-host exited early (rc={proc.returncode}): {dump_log_tail(stderr_path)}"
            )
        try:
            st, _, _ = http_req(base, "GET", "/api/v1/info")
            if st == 200:
                return
        except Exception:
            time.sleep(0.05)
    raise RuntimeError(f"Timed out waiting for Web server at {base}: {dump_log_tail(stderr_path)}")


def _verify_web_assets_info_and_lock(base: str, plugins_dir: str | None) -> None:
    st, ct, html = http_req(base, "GET", "/")
    assert st == 200 and "text/html" in ct and b"Astrolabe RF Console" in html and b"https://" not in html
    for ui_id in (b"in-vsa-gain", b"in-vsg-gain", b"in-cal-gain", b"drive-alert-banner", b"hw-gains"):
        assert ui_id in html, f"Missing Web UI element {ui_id!r}"
    assert http_req(base, "GET", "/base.css")[2].find(b"--brand:") != -1
    assert http_req(base, "GET", "/app.css")[2].find(b".drive-alert") != -1
    assert http_req(base, "GET", "/api.js")[2].find(b"decodeConstellationBin") != -1
    app_js = http_req(base, "GET", "/app.js")[2]
    assert b"gain_saturated" in app_js and b"rep.hw_gain_db." not in app_js
    for asset in ("/i18n.js", "/std_tables.js", "/std_builder.js", "/views.js", "/plots.js", "/cellular_plots.js", "/controls.js"):
        ast_st, _, ast_body = http_req(base, "GET", asset)
        assert ast_st == 200 and len(ast_body) > 100

    st, _, raw = http_req(base, "GET", "/api/v1/info")
    info = json.loads(raw)
    assert st == 200 and info["token_required"] is True and info["capabilities"]["num_rx_channels"] == 4 and len(info["instances"]) == 5
    std_map = {s["prefix"]: s for s in info["standards"]}
    for req_std in ("GPRF", "BT", "WIFI", "LTE", "NR5G"):
        assert req_std in std_map
    assert std_map["LTE"]["has_stitched_mask"] and std_map["NR5G"]["has_stitched_mask"] and std_map["WIFI"]["has_stitched_mask"]
    assert not std_map["GPRF"]["has_stitched_mask"] and not std_map["BT"]["has_stitched_mask"]
    if plugins_dir:
        assert "ZIGB" in std_map and not std_map["ZIGB"]["has_waveform_gen"]

    assert http_req(base, "PATCH", "/api/v1/inst/GLOBAL/vsa", {"center_freq_hz": 5.18e9})[0] == 403
    for cmd_s in ("VSA:FREQ 5.18e9", "NR5G:CC0:PUSCh:RB 0,273", 'FETC:GPRF:POW?; VSG:WAVE:GEN? "/tmp/evil",GPRF,""'):
        assert http_req(base, "POST", "/api/v1/scpi", {"inst_id": "GLOBAL", "command": cmd_s})[0] == 403
    st, _, raw = http_req(base, "POST", "/api/v1/scpi", {"inst_id": "GLOBAL", "command": "*IDN?"})
    assert st == 200 and "Virtual USRP X410" in json.loads(raw)["response"]
    st, _, raw_nrq = http_req(base, "POST", "/api/v1/scpi", {"inst_id": "GLOBAL", "command": "NR5G:CC0:PUSCh:RB?"})
    assert st == 200 and "0," in json.loads(raw_nrq)["response"]


def _verify_web_wifi_binary_traces(base: str, hdrs: dict[str, str]) -> tuple[bytes, bytes, bytes]:
    assert http_req(base, "PATCH", "/api/v1/inst/GLOBAL/vsa",
                    {"center_freq_hz": 5.18e9, "sample_rate_hz": 80e6, "bandwidth_hz": 80e6,
                     "ref_level_dbm": 0.0, "capture_time_s": 0.0005, "channels": [0]}, headers=hdrs)[0] == 200
    assert http_req(base, "PATCH", "/api/v1/inst/GLOBAL/vsg",
                    {"center_freq_hz": 5.18e9, "power_dbm": -10.0, "repeat_count": 0}, headers=hdrs)[0] == 200
    assert http_req(base, "POST", "/api/v1/inst/GLOBAL/vsg/play",
                    {"standard": "WIFI", "params": {"std": "11ax", "bw": "80", "mcs": "9", "srate": "80e6", "idle_us": "30"}}, headers=hdrs)[0] == 200
    st, _, raw = http_req(base, "POST", "/api/v1/inst/GLOBAL/measure", {"standard": "WIFI"}, headers=hdrs)
    mres = json.loads(raw)["result"]
    assert st == 200 and mres["traces"]["has_spectrum"] and mres["traces"]["has_timedomain"] and mres["traces"]["has_constellation"]

    st, ct, sb = http_req(base, "GET", "/api/v1/inst/GLOBAL/trace/WIFI/spectrum.bin?max_bins=1024")
    assert st == 200 and "octet-stream" in ct and sb[:4] == b"ASPC"
    _, bins, _ = struct.unpack("<III", sb[4:16])
    assert 0 < bins <= 1024 and len(sb) == 40 + bins * 8

    st, _, tb = http_req(base, "GET", "/api/v1/inst/GLOBAL/trace/WIFI/timedomain.bin?max_buckets=512")
    _, buckets, _ = struct.unpack("<III", tb[4:16])
    assert st == 200 and tb[:4] == b"ATDM" and 0 < buckets <= 512 and len(tb) == 48 + buckets * 12

    st, _, cb = http_req(base, "GET", "/api/v1/inst/GLOBAL/trace/WIFI/constellation.bin?mode=density&grid=256")
    _, mode, cells, total = struct.unpack("<IIII", cb[4:20])
    assert st == 200 and cb[:4] == b"ACNS" and mode == 1 and cells > 0 and total > 0 and len(cb) == 32 + cells * 8
    return sb, tb, cb


def _verify_web_cellular_nr_and_lte_ca(base: str, hdrs: dict[str, str]) -> None:
    assert http_req(base, "PATCH", "/api/v1/inst/GLOBAL/vsa",
                    {"center_freq_hz": 3.5e9, "sample_rate_hz": 30.72e6, "bandwidth_hz": 30.72e6,
                     "ref_level_dbm": 0.0, "capture_time_s": 0.0015, "channels": [0]}, headers=hdrs)[0] == 200
    assert http_req(base, "PATCH", "/api/v1/inst/GLOBAL/vsg",
                    {"center_freq_hz": 3.5e9, "power_dbm": -10.0, "repeat_count": 0}, headers=hdrs)[0] == 200
    nr_p = {"bw": "20", "scs": "30", "ch": "PUSCH", "mcs": "20", "rb_start": "0", "rb_len": "51"}
    assert http_req(base, "POST", "/api/v1/inst/GLOBAL/vsg/play", {"standard": "NR5G", "params": {"dir": "UL", **nr_p}}, headers=hdrs)[0] == 200
    st, _, nr_raw = http_req(base, "POST", "/api/v1/inst/GLOBAL/measure", {"standard": "NR5G", "params": nr_p}, headers=hdrs)
    nr_res = json.loads(nr_raw)["result"]
    assert st == 200 and nr_res["pass"] is True and nr_res["traces"]["has_mask"] and nr_res["traces"]["has_rb_profile"]
    assert nr_res["traces"]["rb_profile"]["total_rb"] == 51 and http_req(base, "GET", "/api/v1/inst/GLOBAL/trace/NR5G/constellation.bin?mode=scatter&max_points=512")[2][:4] == b"ACNS"

    assert http_req(base, "POST", "/api/v1/inst/GLOBAL/vsg/play", {"standard": "NR5G", "params": {"preset": "NR-FR1-TM3.1A"}}, headers=hdrs)[0] == 200
    st, _, nr_ms_raw = http_req(base, "POST", "/api/v1/inst/GLOBAL/mask-stitch",
                                {"standard": "NR5G", "span_hz": 360e6, "rbw_hz": 100e3, "params": {"bw": "100", "scs": "30"}}, headers=hdrs)
    nr_ms = json.loads(nr_ms_raw)["result"]
    assert st == 200 and nr_ms["pass"] is True and nr_ms["traces"]["spectrum_segments"] >= 2

    assert http_req(base, "PATCH", "/api/v1/inst/GLOBAL/vsa",
                    {"center_freq_hz": 1.95e9, "sample_rate_hz": 61.44e6, "bandwidth_hz": 50e6,
                     "ref_level_dbm": 0.0, "capture_time_s": 0.002, "channels": [0]}, headers=hdrs)[0] == 200
    assert http_req(base, "PATCH", "/api/v1/inst/GLOBAL/vsg",
                    {"center_freq_hz": 1.95e9, "power_dbm": -10.0, "repeat_count": 0}, headers=hdrs)[0] == 200
    ca_p = {"ca": "2CC", "cc0.bw": "20", "cc0.mod": "64QAM", "cc1.bw": "20", "cc1.mod": "16QAM"}
    assert http_req(base, "POST", "/api/v1/inst/GLOBAL/vsg/play", {"standard": "LTE", "params": ca_p}, headers=hdrs)[0] == 200
    st, _, lte_ca_raw = http_req(base, "POST", "/api/v1/inst/GLOBAL/measure", {"standard": "LTE", "params": ca_p}, headers=hdrs)
    lte_ca = json.loads(lte_ca_raw)["result"]
    assert st == 200 and lte_ca["pass"] is True and lte_ca["traces"]["rb_profile"]["total_rb"] == 200
    lte_mnames = {m["name"]: m["value"] for m in lte_ca["metrics"]}
    assert lte_mnames["CC0_CRC_PASS"] == 1.0 and lte_mnames["CC1_CRC_PASS"] == 1.0
    st, _, lte_tight_raw = http_req(base, "POST", "/api/v1/inst/GLOBAL/measure",
                                    {"standard": "LTE", "params": {**ca_p, "freq_err_limit_ppm": "0.05"}}, headers=hdrs)
    assert st == 200 and json.loads(lte_tight_raw)["result"]["pass"] is False


def _verify_web_cal_and_sse_estop(base: str, hdrs: dict[str, str]) -> None:
    assert http_req(base, "PUT", "/api/v1/fixtures/losses",
                    {"fixture_id": "WEB_JIG", "port_id": "PORT1",
                     "points": [{"freq_hz": 2.4e9, "loss_db": 1.1}, {"freq_hz": 5.18e9, "loss_db": 2.2}]}, headers=hdrs)[0] == 200
    assert http_req(base, "POST", "/api/v1/fixtures/active", {"fixture_id": "WEB_JIG"}, headers=hdrs)[0] == 200
    st, _, raw = http_req(base, "GET", "/api/v1/fixtures?fixture=WEB_JIG&port=PORT1")
    assert st == 200 and len(json.loads(raw)["points"]) == 2

    st, _, vcal_raw = http_req(base, "POST", "/api/v1/cal/vsa/measure",
                               {"sg_power_dbm": -10.0, "ext_loss_db": 0.0, "gain_db": 30.0, "inst_id": "GLOBAL"}, headers=hdrs)
    vcal = json.loads(vcal_raw)
    assert st == 200 and all(k in vcal for k in ("gain_db", "offset_db", "raw_measured_dbm", "port_ref_dbm", "gain_saturated", "status"))

    assert http_req(base, "POST", "/api/v1/cal/vsg/cw", {"enable": True, "gain_db": 45.0, "inst_id": "GLOBAL"}, headers=hdrs)[0] == 200
    st, _, tcal_raw = http_req(base, "POST", "/api/v1/cal/vsg/measure",
                               {"sa_measured_dbm": -15.0, "ext_loss_db": 0.0, "gain_db": 45.0, "inst_id": "GLOBAL"}, headers=hdrs)
    tcal = json.loads(tcal_raw)
    assert st == 200 and all(k in tcal for k in ("gain_db", "offset_db", "port_actual_dbm", "target_power_dbm", "gain_saturated", "status"))
    assert http_req(base, "POST", "/api/v1/cal/vsg/cw", {"enable": False, "inst_id": "GLOBAL"}, headers=hdrs)[0] == 200

    sse_ready, sse_got_event = threading.Event(), threading.Event()

    def sse_reader() -> None:
        with urllib.request.urlopen(urllib.request.Request(base + "/api/v1/events", method="GET"), timeout=5.0) as resp:
            buf = b""
            while not sse_got_event.is_set() and (chunk := resp.readline()):
                buf += chunk
                if b'"connected"' in buf:
                    sse_ready.set()
                if b'"rf_emergency_stop"' in buf:
                    sse_got_event.set()

    sse_thread = threading.Thread(target=sse_reader, daemon=True)
    sse_thread.start()
    assert sse_ready.wait(timeout=3.0)
    st, _, raw = http_req(base, "POST", "/api/v1/rf/emergency-stop", {}, headers=hdrs)
    assert st == 200 and json.loads(raw)["any_tx_active"] is False and sse_got_event.wait(timeout=3.0)
    sse_thread.join(timeout=2.0)


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: test_web_console.py <astrolabe-host> [plugins-dir]")
        return 1
    host_bin = sys.argv[1]
    plugins_dir = sys.argv[2] if len(sys.argv) >= 3 else None

    with tempfile.TemporaryDirectory(prefix="astrolabe_web_e2e_") as tmpdir:
        port, scpi_port, ip1, ip2, ip3, ip4 = alloc_free_ports(6)
        base = f"http://127.0.0.1:{port}"
        cmd = [host_bin, "--bind", "127.0.0.1", "--port", str(scpi_port), "--hislip-port", "0",
               "--inst-ports", f"{ip1},{ip2},{ip3},{ip4}", "--web-port", str(port), "--web-token", "e2e-pass",
               "--device", "virtual:x410", "--loopback", "--cal-db", os.path.join(tmpdir, "web_cal.db")]
        if plugins_dir:
            cmd += ["--plugins-dir", plugins_dir]
        out_path, err_path = os.path.join(tmpdir, "web_host.out"), os.path.join(tmpdir, "web_host.err")
        with open(out_path, "w", encoding="utf-8") as f_out, open(err_path, "w", encoding="utf-8") as f_err:
            proc = subprocess.Popen(cmd, stdout=f_out, stderr=f_err)
            try:
                wait_http(base, proc, err_path)
                _verify_web_assets_info_and_lock(base, plugins_dir)
                hdrs = {"X-Astrolabe-Control": "unlock", "X-Astrolabe-Token": "e2e-pass"}
                sb, tb, cb = _verify_web_wifi_binary_traces(base, hdrs)
                _verify_web_cellular_nr_and_lte_ca(base, hdrs)
                _verify_web_cal_and_sse_estop(base, hdrs)
                print(f"[PASS] Live Web Console E2E OK! (ASPC={len(sb)}B, ATDM={len(tb)}B, ACNS={len(cb)}B, SSE=OK)")
            except Exception:
                print("web_host stderr:\n" + dump_log_tail(err_path), file=sys.stderr)
                raise
            finally:
                stop_proc(proc)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
