"""DAG include-boundary & pure-C11 isolation checks for Astrolabe's static gate."""

from __future__ import annotations

import os
import posixpath
import re

ALLOWED_ASTRO_INCLUDES: dict[str, set[str]] = {
    "core": {"core"},
    "plugin": {"core", "plugin"},
    "dsp": {"core", "dsp"},
    "cal": {"core", "cal"},
    "waveform": {"core", "waveform"},
    "standards/3gpp": {"core", "dsp", "standards/3gpp"},
    "standards/gprf": {"core", "plugin", "dsp", "standards/gprf"},
    "standards/bluetooth": {"core", "plugin", "dsp", "standards/bluetooth"},
    "standards/wifi": {"core", "plugin", "dsp", "standards/wifi"},
    "standards/lte": {"core", "plugin", "dsp", "standards/3gpp", "standards/lte"},
    "standards/nr": {"core", "plugin", "dsp", "standards/3gpp", "standards/nr"},
    "hal_interface": {"core", "hal_interface"},
    "hal/common": {"core", "dsp", "hal_interface", "hal/common"},
    "hal/virtual": {"core", "dsp", "hal_interface", "hal/common", "hal/virtual"},
    "hal/uhd": {"core", "dsp", "hal_interface", "hal/common", "hal/uhd"},
    "engine": {"core", "plugin", "dsp", "cal", "waveform", "hal_interface", "engine"},
    "scpi": {"core", "plugin", "dsp", "cal", "waveform", "hal_interface", "engine", "scpi"},
    "web": {"core", "plugin", "dsp", "cal", "waveform", "hal_interface", "engine", "scpi", "web"},
    "app/astrolabe_wavegen": {"core", "plugin", "dsp", "waveform", "app/astrolabe_wavegen"},
    "app/astrolabe_host": {
        "core", "plugin", "dsp", "cal", "waveform", "hal_interface", "hal/common",
        "hal/virtual", "hal/uhd", "engine", "scpi", "web", "app/astrolabe_host",
    },
}

ISO_C11_STD_HEADERS: set[str] = {
    "assert.h", "complex.h", "ctype.h", "errno.h", "fenv.h", "float.h", "inttypes.h",
    "iso646.h", "limits.h", "locale.h", "math.h", "setjmp.h", "signal.h", "stdalign.h",
    "stdarg.h", "stdatomic.h", "stdbool.h", "stddef.h", "stdint.h", "stdio.h", "stdlib.h",
    "stdnoreturn.h", "string.h", "tgmath.h", "threads.h", "time.h", "uchar.h", "wchar.h",
    "wctype.h",
}

_INLINE_BLK_RE = re.compile(r"/\*[\s\S]*?\*/")
_STRIP_FOR_INC_RE = re.compile(
    r'((?:#|%:)(?:\s|/\*[\s\S]*?\*/)*include(?:\s|/\*[\s\S]*?\*/)*(?:"[^"\n]*"|<[^>\n]*>))'
    r"|//.*?$|/\*[\s\S]*?\*/"
    r'|R"(?P<delim>[^()\\\s]{0,16})\([\s\S]*?\)(?P=delim)"'
    r'|"(?:\\.|[^"\\\n])*"'
    r"|(?:(?:\bu8|\b[LuU])|(?<![0-9A-Za-z_]))'(?:\\.|[^'\\\n])*'",
    re.MULTILINE,
)


def strip_comments_keep_includes(raw: str) -> str:
    # Phase 2 line splicing must run before phase 3 comment/string stripping.
    spliced = re.sub(r"\\\r?\n", "", raw)
    return _STRIP_FOR_INC_RE.sub(
        lambda m: (
            _INLINE_BLK_RE.sub(" ", m.group(1))
            if m.group(1)
            else (" " + "\n" * m.group(0).count("\n"))
        ),
        spliced,
    )


def _hal_sublayer(rest: str) -> str:
    if rest == "hal/rf_device.hpp":
        return "hal_interface"
    if rest.startswith("hal/virtual/"):
        return "hal/virtual"
    if rest.startswith("hal/uhd/"):
        return "hal/uhd"
    return "hal/common"


def layer_of_path(rel_path: str) -> str:
    norm = posixpath.normpath(rel_path.replace("\\", "/"))
    if norm == "include/astrolabe/core/host_engine.hpp":
        return "engine"
    if norm.startswith("plugins/sample_zigbee/"):
        return "zigbee_c11"
    for prefix in ("include/astrolabe/", "src/"):
        if norm.startswith(prefix):
            rest = norm[len(prefix) :]
            parts = rest.split("/")
            if parts[0] == "standards" and len(parts) >= 2:
                return "standards/" + parts[1]
            if parts[0] == "hal":
                return _hal_sublayer(rest)
            if parts[0] == "app" and len(parts) >= 2:
                return "app/" + parts[1]
            return parts[0]
    return "other"


def _try_resolve_repo_path(repo_root: str, base_dir: str, inc: str) -> str:
    joined = posixpath.normpath(posixpath.join(base_dir, inc)) if base_dir else posixpath.normpath(inc)
    if joined.startswith("..") or joined.startswith("/"):
        return ""
    return joined if os.path.exists(os.path.join(repo_root, joined)) else ""


def resolve_include_layer(repo_root: str, rel_path: str, delim: str, inc: str) -> str:
    norm_inc = posixpath.normpath(inc.replace("\\", "/"))
    search_bases: list[str] = []
    if delim == '"':
        search_bases.append(posixpath.dirname(rel_path.replace("\\", "/")))
    search_bases.append("include")
    if rel_path.startswith("src/web/"):
        search_bases.append("src/web")
    for base in search_bases:
        cand = _try_resolve_repo_path(repo_root, base, norm_inc)
        if cand:
            lay = layer_of_path(cand)
            return "" if lay == "other" else lay
    if norm_inc.startswith("astrolabe/"):
        return layer_of_path("include/" + norm_inc)
    return ""


def check_zigbee_include(
    repo_root: str, rel_path: str, delim: str, inc: str, failures: list[str]
) -> None:
    norm_inc = posixpath.normpath(inc.replace("\\", "/"))
    if norm_inc == "astrolabe/plugin/plugin_abi.h":
        return
    if delim == "<" and norm_inc in ISO_C11_STD_HEADERS:
        return
    if delim == '"':
        cand = _try_resolve_repo_path(repo_root, posixpath.dirname(rel_path), norm_inc)
        if cand.startswith("plugins/sample_zigbee/"):
            return
    failures.append(f"[DAG] Pure-C11 plugin {rel_path} includes forbidden header {delim}{inc}")


def check_dag_includes(repo_root: str, rel_path: str, raw: str, failures: list[str]) -> None:
    lay = layer_of_path(rel_path)
    if lay == "other":
        return
    cleaned = strip_comments_keep_includes(raw)
    for m in re.finditer(r"^\s*(?:#|%:)\s*(include_next|include)\b([^\n]*)$", cleaned, re.MULTILINE):
        directive, rest = m.group(1), m.group(2).strip()
        if directive == "include_next":
            failures.append(f"[DAG] {rel_path} ({lay}) uses forbidden #include_next directive")
            continue
        lit = re.match(r'^([<"])([^>"]+)[>"]', rest)
        if not lit:
            failures.append(f"[DAG] {rel_path} ({lay}) uses forbidden non-literal #include {rest}")
            continue
        delim, inc = lit.group(1), lit.group(2).strip()
        if inc.startswith(("/", "\\")) or re.match(r"^[A-Za-z]:", inc):
            failures.append(f"[DAG] {rel_path} ({lay}) uses forbidden absolute #include {inc}")
            continue
        if lay == "zigbee_c11":
            check_zigbee_include(repo_root, rel_path, delim, inc, failures)
            continue
        tgt = resolve_include_layer(repo_root, rel_path, delim, inc)
        if not tgt:
            continue
        if lay.startswith("app/") and tgt.startswith("standards/"):
            continue
        if tgt not in ALLOWED_ASTRO_INCLUDES.get(lay, set()):
            failures.append(f"[DAG] {rel_path} ({lay}) includes forbidden layer {tgt} via {inc}")
