#!/usr/bin/env python3
"""Generates the Astrolabe architecture diagram in light and dark variants.

GitHub picks the README image variant from its own theme setting (via <picture>), which can
differ from the OS color scheme, so each theme is emitted as a standalone SVG with fixed colors
instead of relying on prefers-color-scheme inside a single file.

Usage: python3 docs/architecture/gen_architecture_svg.py
Outputs: astrolabe-architecture.svg (light) and astrolabe-architecture-dark.svg next to this file.
"""
from __future__ import annotations

from pathlib import Path
from xml.sax.saxutils import escape

W, H = 1280, 1100
SANS = '-apple-system,BlinkMacSystemFont,&quot;Segoe UI&quot;,&quot;Noto Sans&quot;,Helvetica,Arial,sans-serif'
MONO = 'ui-monospace,SFMono-Regular,&quot;SF Mono&quot;,Menlo,Consolas,monospace'

THEMES = {
    "light": dict(
        bg="#fbfcfd", frame="#e4e8ee", ink="#101828", ink2="#344054", muted="#667085",
        card="#ffffff", card_border="#e2e7ef", host_bg="#f3f6fa", host_border="#cfd8e6",
        layer="#ffffff", layer_border="#e2e7ef", badge_bg="#10213f", badge_ink="#ffffff",
        gold="#c9a64a", gold_ink="#86620c", gold_bg="#fdf7e6",
        blue="#3b6cf6", blue_ink="#2647b8", blue_bg="#eef3ff",
        coral="#e0734f", coral_bg="#fff4ef", green="#12b76a", green_ink="#067647", green_bg="#ecfdf3",
        line="#8592a8", pill_bg="#ffffff", pill_border="#d5dce8", dot="#dfe4ec", engine="#10213f",
    ),
    "dark": dict(
        bg="#0d1117", frame="#232a35", ink="#e6edf3", ink2="#c3ccd8", muted="#8b949e",
        card="#151b23", card_border="#2a323e", host_bg="#10151d", host_border="#2c3646",
        layer="#161c25", layer_border="#2a3340", badge_bg="#26324c", badge_ink="#f1d68b",
        gold="#d4b35a", gold_ink="#ecca6a", gold_bg="#221e12",
        blue="#6d95ff", blue_ink="#9db7ff", blue_bg="#141d33",
        coral="#f08a65", coral_bg="#241713", green="#3fb950", green_ink="#56d364", green_bg="#11201a",
        line="#6e7b8f", pill_bg="#151b23", pill_border="#2f3845", dot="#1b222c", engine="#5a6b8c",
    ),
}

# Shared geometry: main column, side column, and the three chip columns inside a layer.
MAIN_X0, MAIN_X1 = 40, 860
SIDE_X0, SIDE_X1 = 960, 1240
LAYER_X0, LAYER_X1 = 64, 836
# Chips keep the same 16px inset from the layer's right edge as from its top edge.
CHIP_X0, CHIP_W, CHIP_GAP, CHIP_H = 260, 176, 16, 46
COL_CX = [CHIP_X0 + CHIP_W / 2 + i * (CHIP_W + CHIP_GAP) for i in range(3)]  # 348, 540, 732


def text_w(s: str, size: float, mono: bool = False) -> float:
    return len(s) * size * (0.61 if mono else 0.56)


class Svg:
    def __init__(self, c: dict[str, str]):
        self.c = c
        self.out: list[str] = []

    def add(self, s: str) -> None:
        self.out.append(s)

    def rect(self, x, y, w, h, fill, stroke=None, rx=10, dash=None, sw=1.0):
        st = f' stroke="{stroke}" stroke-width="{sw}"' if stroke else ''
        da = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}"{st}{da}/>')

    def text(self, x, y, s, size=14, fill=None, weight=400, mono=False, anchor="start", spacing=None):
        fam = MONO if mono else SANS
        ls = f' letter-spacing="{spacing}"' if spacing else ''
        self.add(f'<text x="{x}" y="{y}" font-family="{fam}" font-size="{size}" font-weight="{weight}" '
                 f'fill="{fill or self.c["ink"]}" text-anchor="{anchor}"{ls}>{escape(s)}</text>')

    def line(self, x1, y1, x2, y2, color=None, dash=None, start=False, end=True, sw=1.6):
        color = color or self.c["line"]
        mid = "a-gold" if color == self.c["gold"] else "a"
        ms = f' marker-start="url(#{mid}-s)"' if start else ''
        me = f' marker-end="url(#{mid}-e)"' if end else ''
        da = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="{sw}"{da}{ms}{me}/>')

    def pill(self, cx, cy, label, ink=None, border=None, bg=None, mono=True, size=12):
        w = text_w(label, size, mono) + 22
        self.rect(cx - w / 2, cy - 12, w, 24, bg or self.c["pill_bg"], border or self.c["pill_border"], rx=12)
        self.text(cx, cy + 4.2, label, size=size, fill=ink or self.c["ink2"], weight=600, mono=mono, anchor="middle")

    def chip(self, x, y, title, detail, w=CHIP_W, accent=None, bg=None, dash=None):
        c = self.c
        self.rect(x, y, w, CHIP_H, bg or c["card"], accent or c["card_border"], rx=8, dash=dash)
        self.text(x + 12, y + 19, title, size=13.5, weight=600, fill=accent if accent and dash else c["ink"])
        self.text(x + 12, y + 36, detail, size=11.5, fill=c["muted"], mono=True)

    def layer(self, y, h, num, title, module, accent):
        c = self.c
        self.rect(LAYER_X0, y, LAYER_X1 - LAYER_X0, h, c["layer"], c["layer_border"], rx=12)
        self.add(f'<rect x="{LAYER_X0}" y="{y + 14}" width="4" height="{h - 28}" rx="2" fill="{accent}"/>')
        self.rect(LAYER_X0 + 20, y + 16, 30, 22, accent, rx=6)
        self.text(LAYER_X0 + 35, y + 31.5, num, size=12, weight=700, fill="#ffffff", mono=True, anchor="middle")
        self.text(LAYER_X0 + 60, y + 32, title, size=16, weight=650)
        for i, m in enumerate(module):
            self.text(LAYER_X0 + 20, y + 58 + i * 17, m, size=12, fill=self.c["muted"], mono=True)


def defs(s: Svg) -> None:
    c = s.c
    s.add('<defs>')
    for mid, col in (("a", c["line"]), ("a-gold", c["gold"])):
        s.add(f'<marker id="{mid}-e" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
              f'orient="auto"><path d="M0 0 L10 5 L0 10 z" fill="{col}"/></marker>')
        s.add(f'<marker id="{mid}-s" viewBox="0 0 10 10" refX="1" refY="5" markerWidth="7" markerHeight="7" '
              f'orient="auto"><path d="M10 0 L0 5 L10 10 z" fill="{col}"/></marker>')
    s.add(f'<pattern id="dots" width="22" height="22" patternUnits="userSpaceOnUse">'
          f'<circle cx="1.5" cy="1.5" r="1.1" fill="{c["dot"]}"/></pattern>')
    s.add('</defs>')


def header(s: Svg) -> None:
    c = s.c
    s.add('<g transform="translate(40 26) scale(0.36)">'
          '<circle cx="64" cy="14" r="6" fill="none" stroke="#c9a64a" stroke-width="4"/>'
          '<circle cx="64" cy="70" r="46" fill="#10213f" stroke="#c9a64a" stroke-width="5"/>'
          '<circle cx="64" cy="70" r="34" fill="none" stroke="#c9a64a" stroke-width="2.5" stroke-opacity="0.7"/>'
          '<circle cx="64" cy="59" r="20" fill="none" stroke="#c9a64a" stroke-width="3.5"/>'
          '<g transform="rotate(-38 64 70)"><path fill="#c9a64a" d="M26 70 L36 65 L92 65 L102 70 L92 75 L36 75 Z"/></g>'
          '<circle cx="64" cy="70" r="7" fill="#10213f" stroke="#c9a64a" stroke-width="3"/></g>')
    s.text(96, 60, "Astrolabe", size=26, weight=700)
    s.add(f'<line x1="238" y1="40" x2="238" y2="66" stroke="{c["frame"]}" stroke-width="1.5"/>')
    s.text(254, 59, "System architecture", size=17, fill=c["muted"])
    x = SIDE_X1
    for label in reversed(("C++23", "Zero GNU Radio", "GPL-3.0-or-later")):
        w = text_w(label, 12, True) + 24
        x -= w
        s.rect(x, 38, w, 26, c["card"], c["card_border"], rx=13)
        s.text(x + w / 2, 55.5, label, size=12, fill=c["ink2"], mono=True, anchor="middle")
        x -= 10
    s.add(f'<line x1="40" y1="88" x2="{SIDE_X1}" y2="88" stroke="{c["frame"]}" stroke-width="1"/>')


def clients(s: Svg) -> None:
    c = s.c
    y, h = 110, 76
    s.rect(MAIN_X0, y, 560, h, c["card"], c["card_border"], rx=12)
    s.text(MAIN_X0 + 22, y + 28, "EXTERNAL CONTROLLERS", size=11.5, weight=700, fill=c["blue_ink"], mono=True, spacing=1)
    s.text(MAIN_X0 + 22, y + 54, "ATE test sequencers & VISA clients", size=16, weight=650)
    s.text(MAIN_X0 + 540, y + 54, "PyVISA · NI-VISA · Keysight IO", size=12.5, fill=c["muted"], anchor="end")
    s.rect(620, y, MAIN_X1 - 620, h, c["card"], c["card_border"], rx=12)
    s.text(642, y + 28, "OPERATOR CONSOLE", size=11.5, weight=700, fill=c["blue_ink"], mono=True, spacing=1)
    s.text(642, y + 54, "Web browser", size=16, weight=650)
    s.text(MAIN_X1 - 20, y + 28, "offline UI", size=12.5, fill=c["muted"], anchor="end")
    for cx, label in zip(COL_CX, ("SCPI-1999", "IVI-6.1 HiSLIP", "HTTP · SSE")):
        s.line(cx, y + h, cx, 320, start=True)
        s.pill(cx, 218, label, ink=c["blue_ink"], border=c["blue"], bg=c["blue_bg"])


def host(s: Svg) -> None:
    c = s.c
    top, bottom = 250, 934
    s.rect(MAIN_X0, top, MAIN_X1 - MAIN_X0, bottom - top, c["host_bg"], c["host_border"], rx=16)
    s.rect(64, top + 13, 74, 24, c["badge_bg"], rx=6)
    s.text(101, top + 29.5, "PROC 01", size=12, weight=700, fill=c["badge_ink"], mono=True, anchor="middle")
    s.text(150, top + 31, "astrolabe-host", size=17, weight=700)
    s.text((COL_CX[1] + COL_CX[2]) / 2, top + 30, "one low-latency process", size=12.5, fill=c["muted"], anchor="middle")

    s.layer(306, 78, "01", "Control & Web", ["astrolabe_scpi · web"], c["blue"])
    for i, (t, d) in enumerate((("Raw TCP", ":5025 · INST<n>"), ("HiSLIP 1.1", ":4880 · IVI-6.1"),
                                ("Web Console", ":8080 · REST · SSE"))):
        s.chip(CHIP_X0 + i * (CHIP_W + CHIP_GAP), 322, t, d)
    s.line(COL_CX[1], 384, COL_CX[1], 402, start=True)

    s.layer(402, 190, "02", "Host Engine", ["astrolabe_engine", "core · dsp · cal", "waveform"], c["engine"])
    wide = (CHIP_W * 3 + CHIP_GAP * 2 - CHIP_GAP) / 2
    engine = (("VSA / VSG orchestration", "trigger · semaphore multi-burst"), ("Multi-DUT arbiter", "shared LO · polyphase DDC"),
              ("Dynamic range guard", "PAPR · BW · EVM → -222"), ("Spectrum stitcher", "N-segment masks ≤ 960 MHz"),
              ("SIMD DSP", "NEON · AVX2 · FFTW3 / vDSP"), ("Zero-copy runtime", "slab pools · SPSC · RCU"))
    for i, (t, d) in enumerate(engine):
        s.chip(CHIP_X0 + (i % 2) * (wide + CHIP_GAP), 418 + (i // 2) * 56, t, d, w=wide)
    s.line(COL_CX[1], 592, COL_CX[1], 610, start=True)

    s.layer(610, 134, "03", "Pure Standards", ["astrolabe_std_*", "plugin_abi.h v1"], c["coral"])
    stds = (("GPRF", "CW · multi-tone · PAPR"), ("Bluetooth", "BR · EDR · BLE Coded"), ("Wi-Fi 4 – 7", "11b–11be · 4096-QAM"),
            ("3GPP LTE", "1.4–20 MHz · 2CC CA"), ("5G NR FR1", "5–100 MHz · 2CC CA"))
    for i, (t, d) in enumerate(stds):
        s.chip(CHIP_X0 + (i % 3) * (CHIP_W + CHIP_GAP), 626 + (i // 3) * 56, t, d)
    s.chip(CHIP_X0 + 2 * (CHIP_W + CHIP_GAP), 682, "C-ABI plugins", "pure C11 · Zigbee", accent=c["green"], bg=c["green_bg"], dash="5 4")

    gate(s)

    s.layer(836, 78, "04", "Hardware HAL", ["astrolabe_hal_*"], c["green"])
    s.chip(COL_CX[0] - CHIP_W / 2, 852, "Virtual USRP", "B200 · X410 · loopback")
    s.chip(COL_CX[1] - CHIP_W / 2, 852, "Ettus UHD", "libuhd 4.0+ · opt-in")
    s.chip(COL_CX[2] - CHIP_W / 2, 852, "Hot calibration", "CAL:COMMIT → RCU swap", accent=c["gold"], bg=c["gold_bg"])
    s.line(COL_CX[2] - CHIP_W / 2, 875, COL_CX[1] + CHIP_W / 2 + 1, 875, color=c["gold"], sw=1.6)


def gate(s: Svg) -> None:
    c = s.c
    y, h = 762, 56
    s.rect(LAYER_X0, y, LAYER_X1 - LAYER_X0, h, c["gold_bg"], c["gold"], rx=12, sw=1.6)
    s.rect(LAYER_X0 + 16, y + 16, 126, 24, c["gold"], rx=6)
    s.text(LAYER_X0 + 79, y + 32.5, "BASEBAND GATE", size=12, weight=700, fill="#1a1405", mono=True, anchor="middle")
    s.text(LAYER_X0 + 160, y + 24, "↑ RX  CalibratedIqBurst · √mW, fully calibrated", size=13, weight=600, fill=c["gold_ink"])
    s.text(LAYER_X0 + 160, y + 43, "↓ TX  IdealBasebandWaveform · unit RMS", size=13, weight=600, fill=c["gold_ink"])
    s.text(LAYER_X1 - 18, y + 24, "Standards never touch", size=12, fill=c["muted"], anchor="end")
    s.text(LAYER_X1 - 18, y + 42, "hardware or calibration", size=12, fill=c["muted"], anchor="end")
    rx_x = (COL_CX[0] + COL_CX[1]) / 2  # between the two HAL backends
    tx_x = (COL_CX[1] + COL_CX[2]) / 2
    s.line(rx_x, 836, rx_x, 818, color=c["gold"])  # RX flows up through the gate
    s.line(rx_x, 762, rx_x, 744, color=c["gold"])
    s.line(tx_x, 744, tx_x, 762, color=c["gold"])  # TX flows down
    s.line(tx_x, 818, tx_x, 836, color=c["gold"])


def side(s: Svg) -> None:
    c = s.c
    # Offline waveform generator (second executable).
    s.rect(SIDE_X0, 110, SIDE_X1 - SIDE_X0, 140, c["card"], c["card_border"], rx=12)
    s.rect(SIDE_X0 + 18, 124, 74, 24, c["badge_bg"], rx=6)
    s.text(SIDE_X0 + 55, 140.5, "PROC 02", size=12, weight=700, fill=c["badge_ink"], mono=True, anchor="middle")
    s.text(SIDE_X0 + 104, 142, "astrolabe-wavegen", size=15.5, weight=700)
    s.text(SIDE_X0 + 18, 178, "Offline waveform synthesis", size=13.5, weight=600)
    s.text(SIDE_X0 + 18, 196, "reuses standards + DSP", size=11.5, fill=c["muted"], mono=True)
    s.text(SIDE_X0 + 18, 222, "SigMF v1.2 codec", size=13.5, weight=600)
    s.text(SIDE_X0 + 18, 240, "cf32_le · ci16_le · inspect", size=11.5, fill=c["muted"], mono=True)

    top, bottom = 370, 934
    s.rect(SIDE_X0, top, SIDE_X1 - SIDE_X0, bottom - top, "none", c["host_border"], rx=16, dash="6 5", sw=1.3)
    s.text(SIDE_X0 + 20, top + 32, "STATION STORAGE", size=11.5, weight=700, fill=c["muted"], mono=True, spacing=1)
    s.line(SIDE_X1 - 40, 250, SIDE_X1 - 40, 414, dash="5 4")
    s.pill(SIDE_X1 - 40, 270, "write", size=11)

    items = ((441, "waveforms/*.sigmf-*", "SigMF v1.2 TX IQ files", "load", "in"),
             (553, "logs/astrolabe_*.log", "opt-in · 24h rotation", "log", "out"),
             (705, "plugins/*.so · .dylib", ".dll · plugin_abi.h v1", "dlopen", "in"),
             (875, "astrolabe_cal.db", "SQLite WAL · per serial", "WAL", "both"))
    for cy, name, detail, label, direction in items:
        x0 = SIDE_X0 + 16
        s.rect(x0, cy - 27, SIDE_X1 - SIDE_X0 - 32, 54, c["card"], c["card_border"], rx=8)
        s.text(x0 + 14, cy - 4, name, size=13, weight=600, mono=True)
        s.text(x0 + 14, cy + 15, detail, size=11.5, fill=c["muted"], mono=True)
        dash = "5 4" if direction == "out" else None
        color = c["gold"] if direction == "both" else None
        s.line(LAYER_X1, cy, x0, cy, color=color, dash=dash, start=direction in ("in", "both"), end=direction in ("out", "both"))
        s.pill(910, cy, label, size=11, ink=c["gold_ink"] if color else None, border=color)


def hardware(s: Svg) -> None:
    c = s.c
    y, h = 984, 76
    s.line(COL_CX[0], 898, COL_CX[0], y, dash="5 4", start=True)
    s.line(COL_CX[1], 898, COL_CX[1], y, start=True)
    s.pill(COL_CX[0], 959, "simulated", size=11)
    s.pill(COL_CX[1], 959, "RF I/O", size=11)
    s.rect(MAIN_X0, y, MAIN_X1 - MAIN_X0, h, c["card"], c["host_border"], rx=12, dash="6 5", sw=1.3)
    s.text(MAIN_X0 + 22, y + 28, "RF HARDWARE & DUT FIXTURES", size=11.5, weight=700, fill=c["green_ink"], mono=True, spacing=1)
    s.text(MAIN_X0 + 22, y + 54, "USRP B200 (56 MHz) · USRP X410 + ZBX (400 MHz, 4×4) · fixtures", size=15, weight=650)
    s.text(MAIN_X1 - 20, y + 28, "per-serial cal: DC · IQ · gain · PPM · loss", size=12, fill=c["muted"], anchor="end")

    # Legend
    s.rect(SIDE_X0, y, SIDE_X1 - SIDE_X0, h, c["card"], c["card_border"], rx=12)
    rows = ((None, None, "Control / data"), (None, "5 4", "Async · disk · simulated"), (c["gold"], None, "√mW baseband contract"))
    for i, (col, dash, label) in enumerate(rows):
        ly = y + 20 + i * 19
        s.line(SIDE_X0 + 18, ly, SIDE_X0 + 52, ly, color=col, dash=dash)
        s.text(SIDE_X0 + 64, ly + 4.5, label, size=12, fill=c["ink2"])


def render(theme: str) -> str:
    c = THEMES[theme]
    s = Svg(c)
    s.add(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
          'role="img" aria-labelledby="arch-title arch-desc">')
    s.add('<title id="arch-title">Astrolabe system architecture</title>')
    s.add('<desc id="arch-desc">ATE/VISA clients and a web browser connect over SCPI-1999, HiSLIP 1.1 and HTTP/SSE '
          'to astrolabe-host, a single process with four layers: Control and Web, Host Engine, Pure Standards '
          '(GPRF, Bluetooth, Wi-Fi 4-7, LTE, 5G NR FR1, C-ABI plugins), and Hardware HAL (Virtual USRP, Ettus UHD, '
          'hot calibration). A gold baseband gate between standards and hardware carries calibrated sqrt(mW) RX bursts '
          'and unit-RMS TX waveforms. Station storage holds SigMF waveforms, logs, plugins and the SQLite calibration '
          'database; astrolabe-wavegen synthesizes SigMF waveforms offline.</desc>')
    defs(s)
    s.rect(0.5, 0.5, W - 1, H - 1, c["bg"], c["frame"], rx=20)
    s.rect(0.5, 0.5, W - 1, H - 1, "url(#dots)", rx=20)
    header(s)
    host(s)
    clients(s)
    side(s)
    hardware(s)
    s.add('</svg>')
    return '\n'.join(s.out) + '\n'


def main() -> None:
    here = Path(__file__).resolve().parent
    (here / "astrolabe-architecture.svg").write_text(render("light"), encoding="utf-8")
    (here / "astrolabe-architecture-dark.svg").write_text(render("dark"), encoding="utf-8")


if __name__ == "__main__":
    main()
