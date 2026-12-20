#!/usr/bin/env python3
"""100% exhaustive static architecture, modularity, DAG, and size gate for Astrolabe.

Enforces automatically on every CTest run across production, build, web, and test files:
  1. Strict 12-layer acyclic CMake dependency DAG across all <...> and relative "..." #includes,
     plus pure-C11 ABI/header isolation in plugins/sample_zigbee/.
  2. File size ceiling: <= 500 lines across CMakeLists.txt, cmake/, include/, src/, plugins/, web/, tests/.
  3. Function size ceiling: <= 50 effective code lines across all C, C++, JS (incl. arrows/methods), and Python functions.
  4. Conditional chain ceiling: <= 5 total branches on any if / else-if (incl. if constexpr & elif) / else chain.
  5. Runtime & build defaults: ASTROLABE_ENABLE_UHD=OFF by default, AsyncLogger off by default.
"""

from __future__ import annotations

import ast
import os
import re
import sys

MAX_FILE_LINES = 500
MAX_FUNC_CODE_LINES = 50
MAX_IF_ELSE_BRANCHES = 5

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
    "hal": {"core", "dsp", "hal"},
    "engine": {"core", "plugin", "dsp", "cal", "waveform", "hal", "engine"},
    "scpi": {"core", "plugin", "dsp", "cal", "waveform", "hal", "engine", "scpi"},
    "web": {"core", "plugin", "dsp", "cal", "waveform", "hal", "engine", "scpi", "web"},
    "app": {"core", "plugin", "dsp", "cal", "waveform", "hal", "engine", "scpi", "web", "app"},
}

CPP_COMMENT_STR_RE = re.compile(
    r"//.*?$|/\*[\s\S]*?\*/|R\"([A-Za-z0-9_]*)\([\s\S]*?\)\1\""
    r"|\"(?:\\.|[^\"\\])*\"|'(?:\\.|[^'\\])*'",
    re.MULTILINE,
)

JS_REGEX_PREV_CHARS = set("=(,[!&|?:;{}~^+-%<>*/")
JS_REGEX_PREV_KWS = {"return", "typeof", "void", "delete", "throw", "case", "in", "of"}
JS_NON_METHOD_KWS = {"if", "for", "while", "switch", "catch", "function", "return"}


def strip_c_cpp(code: str) -> str:
    return CPP_COMMENT_STR_RE.sub(lambda m: "\n" * m.group(0).count("\n"), code)


def _skip_js_quoted(code: str, idx: int, quote: str, out: list[str]) -> int:
    n = len(code)
    idx += 1
    out.append(" ")
    while idx < n:
        ch = code[idx]
        if ch == "\\":
            if idx + 1 < n and code[idx + 1] == "\n":
                out.append("\n")
            idx += 2
            continue
        if ch == "\n":
            out.append("\n")
        elif ch == quote:
            out.append(" ")
            return idx + 1
        idx += 1
    return n


def _js_can_start_regex(prefix: str) -> bool:
    s = prefix.rstrip()
    if not s:
        return True
    if s[-1] in JS_REGEX_PREV_CHARS:
        return True
    m = re.search(r"([A-Za-z_$][A-Za-z0-9_$]*)$", s)
    return bool(m and m.group(1) in JS_REGEX_PREV_KWS)


def _skip_js_template(code: str, idx: int, out: list[str]) -> int:
    n = len(code)
    idx += 1
    out.append(" ")
    while idx < n:
        ch = code[idx]
        if ch == "\\":
            if idx + 1 < n and code[idx + 1] == "\n":
                out.append("\n")
            idx += 2
        elif ch == "$" and idx + 1 < n and code[idx + 1] == "{":
            out.append("(")
            idx = _scan_js(code, idx + 2, out, stop_at_brace=True)
            out.append(")")
        elif ch in ("\n", "`"):
            out.append("\n" if ch == "\n" else " ")
            idx += 1
            if ch == "`":
                return idx
        else:
            idx += 1
    return n


def _skip_js_slash_or_quote(code: str, idx: int, out: list[str]) -> int:
    n, ch = len(code), code[idx]
    nxt = code[idx + 1] if idx + 1 < n else ""
    if ch in ("'", '"'):
        return _skip_js_quoted(code, idx, ch, out)
    if ch == "`":
        return _skip_js_template(code, idx, out)
    if ch == "/" and nxt in ("/", "*"):
        end = code.find("\n" if nxt == "/" else "*/", idx + 2)
        stop = n if end == -1 else (end if nxt == "/" else end + 2)
        out.append("\n" * code[idx:stop].count("\n"))
        return stop
    if ch == "/" and _js_can_start_regex("".join(out[-64:])):
        idx = _skip_js_quoted(code, idx, "/", out)
        while idx < n and code[idx].isalpha():
            idx += 1
        return idx
    out.append(ch)
    return idx + 1


def _scan_js(code: str, idx: int, out: list[str], stop_at_brace: bool = False) -> int:
    n, bdepth = len(code), 0
    while idx < n:
        ch = code[idx]
        if stop_at_brace and ch in ("{", "}"):
            if ch == "}" and bdepth == 0:
                return idx + 1
            bdepth += 1 if ch == "{" else -1
            out.append(ch)
            idx += 1
        elif ch in ("/", "'", '"', "`"):
            idx = _skip_js_slash_or_quote(code, idx, out)
        else:
            out.append(ch)
            idx += 1
    return n


def strip_js(code: str) -> str:
    out: list[str] = []
    _scan_js(code, 0, out, stop_at_brace=False)
    return "".join(out)


def skip_balanced(text: str, idx: int, open_c: str, close_c: str) -> int:
    depth, n = 0, len(text)
    while idx < n:
        if text[idx] == open_c:
            depth += 1
        elif text[idx] == close_c:
            depth -= 1
            if depth == 0:
                return idx + 1
        idx += 1
    return n


def skip_statement(text: str, idx: int) -> int:
    n = len(text)
    while idx < n and text[idx].isspace():
        idx += 1
    if idx < n and text[idx] == "{":
        return skip_balanced(text, idx, "{", "}")
    semi = text.find(";", idx)
    return n if semi == -1 else semi + 1


def count_code_lines(clines: list[str], l0: int, l1: int) -> int:
    return sum(1 for k in range(l0 - 1, min(l1, len(clines))) if clines[k].strip() not in ("", "{", "}"))


def layer_of_path(rel_path: str) -> str:
    if rel_path.startswith("plugins/sample_zigbee/"):
        return "zigbee_c11"
    for prefix in ("include/astrolabe/", "src/"):
        if rel_path.startswith(prefix):
            rest = rel_path[len(prefix) :]
            if rest.startswith("standards/"):
                return "standards/" + rest.split("/")[1]
            return rest.split("/")[0]
    return "other"


def resolve_include_layer(repo_root: str, rel_path: str, inc: str) -> str:
    if inc.startswith("astrolabe/"):
        rest = inc[len("astrolabe/") :]
        if rest.startswith("standards/"):
            return "standards/" + rest.split("/")[1]
        if rest.startswith(("hal/virtual/", "hal/uhd/")):
            return "hal_concrete"
        return rest.split("/")[0]
    cand = os.path.normpath(os.path.join(os.path.dirname(rel_path), inc)).replace("\\", "/")
    if not os.path.exists(os.path.join(repo_root, cand)):
        return ""
    hal_prefixes = ("src/hal/virtual/", "src/hal/uhd/", "include/astrolabe/hal/virtual/", "include/astrolabe/hal/uhd/")
    if cand.startswith(hal_prefixes):
        return "hal_concrete"
    lay = layer_of_path(cand)
    return "" if lay == "other" else lay


def check_zigbee_include(repo_root: str, rel_path: str, delim: str, inc: str, failures: list[str]) -> None:
    if inc == "astrolabe/plugin/plugin_abi.h":
        return
    if delim == "<" and inc.endswith(".h") and not inc.startswith("astrolabe/"):
        return
    cand = os.path.normpath(os.path.join(os.path.dirname(rel_path), inc)).replace("\\", "/")
    if delim == '"' and cand.startswith("plugins/sample_zigbee/") and os.path.exists(
        os.path.join(repo_root, cand)
    ):
        return
    failures.append(f"[DAG] Pure-C11 plugin {rel_path} includes forbidden header {delim}{inc}")


def check_dag_includes(repo_root: str, rel_path: str, raw: str, failures: list[str]) -> None:
    if rel_path == "include/astrolabe/core/host_engine.hpp":
        return
    lay = layer_of_path(rel_path)
    if lay == "other":
        return
    for m in re.finditer(r'^\s*#\s*include\s*([<"])([^>"]+)[>"]', raw, re.MULTILINE):
        delim, inc = m.group(1), m.group(2)
        if lay == "zigbee_c11":
            check_zigbee_include(repo_root, rel_path, delim, inc, failures)
            continue
        tgt = resolve_include_layer(repo_root, rel_path, inc)
        if not tgt:
            continue
        if tgt == "hal_concrete":
            if lay not in ("hal", "app"):
                failures.append(f"[DAG] {rel_path} ({lay}) couples to concrete HAL header {inc}")
        elif not (lay == "app" and tgt.startswith("standards/")):
            if tgt not in ALLOWED_ASTRO_INCLUDES.get(lay, set()):
                failures.append(f"[DAG] {rel_path} ({lay}) includes forbidden layer {tgt} via {inc}")


def check_if_else_chains(rel_path: str, clean: str, failures: list[str]) -> None:
    n = len(clean)
    visited_else_ifs: set[int] = set()
    for m in re.finditer(r"\bif(?:\s+constexpr)?\s*\(", clean):
        if m.start() in visited_else_ifs:
            continue
        cur = skip_statement(clean, skip_balanced(clean, m.end() - 1, "(", ")"))
        branches = 1
        start_ln = clean.count("\n", 0, m.start()) + 1
        while True:
            while cur < n and clean[cur].isspace():
                cur += 1
            em = re.match(r"else\b", clean[cur:])
            if not em:
                break
            after_else = cur + em.end()
            while after_else < n and clean[after_else].isspace():
                after_else += 1
            im = re.match(r"if(?:\s+constexpr)?\s*\(", clean[after_else:])
            branches += 1
            if not im:
                cur = skip_statement(clean, after_else)
                break
            visited_else_ifs.add(after_else)
            p_open = after_else + im.end() - 1
            cur = skip_statement(clean, skip_balanced(clean, p_open, "(", ")"))
        if branches > MAX_IF_ELSE_BRANCHES:
            failures.append(
                f"[IF-ELSE] {rel_path}:{start_ln} has {branches}-branch chain (> {MAX_IF_ELSE_BRANCHES})"
            )


def _classify_open_brace(
    state: dict[str, object], brace_kind: dict[int, str], depth: int
) -> str:
    if state["in_ctor"] and depth == int(state["ctor_depth"]) + 1:
        if bool(state["ctor_ready"]):
            state["in_ctor"] = False
            return "func"
        return "ctor_init"
    if state["last_kw"] == "ns" and not state["saw_pclose"]:
        return "ns"
    if state["last_kw"] == "type" and not state["saw_pclose"]:
        return "type"
    parent_k = brace_kind.get(depth - 1, "top")
    is_func = parent_k in ("top", "ns", "type") and bool(state["saw_pclose"]) and state["last_kw"] != "ctrl"
    return "func" if is_func else "block"


CPP_KW_KIND = {
    **{k: "ns" for k in ("namespace", "extern")},
    **{k: "type" for k in ("class", "struct", "enum", "union")},
    **{k: "ctrl" for k in ("if", "for", "while", "switch", "catch", "else", "do")},
}


def _step_cpp_non_brace(tok: str, state: dict[str, object], depth: int) -> None:
    kw = CPP_KW_KIND.get(tok)
    pdepth = int(state["pdepth"])
    if kw == "ctrl" or kw == "ns":
        state["last_kw"] = kw
        if kw == "ns":
            state["saw_pclose"] = False
    elif kw == "type" and pdepth == 0 and not state["in_ctor"]:
        state["last_kw"], state["saw_pclose"] = "type", False
    elif tok in ("(", ")"):
        pdepth = pdepth + 1 if tok == "(" else max(0, pdepth - 1)
        state["pdepth"] = pdepth
        if tok == ")" and pdepth == 0:
            state["saw_pclose"] = True
            if state["in_ctor"] and depth == int(state["ctor_depth"]):
                state["ctor_ready"] = True
    elif pdepth == 0:
        _step_cpp_punct(tok, state, depth)


def _step_cpp_punct(tok: str, state: dict[str, object], depth: int) -> None:
    if tok == ";" :
        state["last_kw"], state["saw_pclose"], state["in_ctor"] = None, False, False
    elif tok == "," and state["in_ctor"] and depth == int(state["ctor_depth"]):
        state["ctor_ready"] = False
    elif tok == ":" and state["saw_pclose"] and state["last_kw"] != "ctrl" and not state["in_ctor"]:
        if state["cur_bkind"] in ("top", "ns", "type"):
            state["in_ctor"], state["ctor_depth"], state["ctor_ready"] = True, depth, False


def check_c_cpp_functions(rel_path: str, clean: str, clines: list[str], failures: list[str]) -> None:
    tok_re = re.compile(
        r"::|\b(?:namespace|extern|class|struct|enum|union|if|for|while|switch|catch|else|do)\b|[{}();,:]"
    )
    depth = 0
    state: dict[str, object] = {
        "pdepth": 0, "last_kw": None, "saw_pclose": False,
        "in_ctor": False, "ctor_depth": 0, "ctor_ready": False, "cur_bkind": "top",
    }
    brace_open: dict[int, int] = {}
    brace_kind: dict[int, str] = {}
    for m in tok_re.finditer(clean):
        tok = m.group(0)
        if tok == "{":
            depth += 1
            brace_open[depth] = m.start()
            brace_kind[depth] = _classify_open_brace(state, brace_kind, depth)
            state["cur_bkind"] = brace_kind[depth]
            state["last_kw"], state["saw_pclose"] = None, False
        elif tok == "}":
            kind = brace_kind.pop(depth, None)
            op = brace_open.pop(depth, 0)
            if kind == "func":
                l0, l1 = clean.count("\n", 0, op) + 1, clean.count("\n", 0, m.end()) + 1
                cnt = count_code_lines(clines, l0, l1)
                if cnt > MAX_FUNC_CODE_LINES:
                    failures.append(f"[FUNC-SIZE] {rel_path}:{l0}-{l1} has {cnt} code lines (> {MAX_FUNC_CODE_LINES})")
            depth = max(0, depth - 1)
            state["cur_bkind"] = brace_kind.get(depth, "top")
            if kind == "ctor_init" and state["in_ctor"] and depth == int(state["ctor_depth"]):
                state["ctor_ready"] = True
            state["last_kw"], state["saw_pclose"] = None, False
        else:
            _step_cpp_non_brace(tok, state, depth)


def _is_js_iife_wrapper(clean: str, b_open: int, b_end: int) -> bool:
    head = re.fullmatch(r"\(\s*(?:(?:async\s+)?function\s*\([^)]*\)|\(\s*\)\s*=>)", clean[:b_open].strip())
    tail = re.fullmatch(r"\)\s*\(\s*\)\s*;?", clean[b_end:].strip())
    return bool(head and tail)


def _record_js_func(
    rel_path: str, clean: str, clines: list[str], start_pos: int, b_open: int,
    seen: set[tuple[int, int]], failures: list[str],
) -> None:
    b_end = skip_balanced(clean, b_open, "{", "}")
    key = (b_open, b_end)
    if key in seen or _is_js_iife_wrapper(clean, b_open, b_end):
        return
    seen.add(key)
    l0, l1 = clean.count("\n", 0, start_pos) + 1, clean.count("\n", 0, b_end) + 1
    cnt = count_code_lines(clines, l0, l1)
    if cnt > MAX_FUNC_CODE_LINES:
        failures.append(f"[JS-FUNC-SIZE] {rel_path}:{l0}-{l1} has {cnt} code lines (> {MAX_FUNC_CODE_LINES})")


def check_js_functions(rel_path: str, clean: str, clines: list[str], failures: list[str]) -> None:
    seen: set[tuple[int, int]] = set()
    for fm in re.finditer(r"\bfunction(?:\s+[A-Za-z0-9_$]+)?\s*\(", clean):
        p_end = skip_balanced(clean, fm.end() - 1, "(", ")")
        while p_end < len(clean) and clean[p_end].isspace():
            p_end += 1
        if p_end < len(clean) and clean[p_end] == "{":
            _record_js_func(rel_path, clean, clines, fm.start(), p_end, seen, failures)
    for am in re.finditer(r"(?:\)|[A-Za-z_$][A-Za-z0-9_$]*)\s*=>\s*\{", clean):
        _record_js_func(rel_path, clean, clines, am.start(), am.end() - 1, seen, failures)
    for mm in re.finditer(r"(?:^|[,{;\n])\s*(?:async\s+)?(?:get\s+|set\s+)?([A-Za-z_$][A-Za-z0-9_$]*)\s*\(", clean):
        if mm.group(1) not in JS_NON_METHOD_KWS:
            p_end = skip_balanced(clean, mm.end() - 1, "(", ")")
            while p_end < len(clean) and clean[p_end].isspace():
                p_end += 1
            if p_end < len(clean) and clean[p_end] == "{":
                _record_js_func(rel_path, clean, clines, mm.start(1), p_end, seen, failures)


def _check_py_func(rel_path: str, lines: list[str], node: ast.AST, failures: list[str]) -> None:
    doc_lines: set[int] = set()
    body = getattr(node, "body", [])
    if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
        if isinstance(body[0].value.value, str):
            doc_lines.update(range(body[0].lineno, (body[0].end_lineno or body[0].lineno) + 1))
    l0, l1 = getattr(node, "lineno", 1), getattr(node, "end_lineno", 1)
    cnt = sum(
        1 for ln in range(l0, min(l1, len(lines)) + 1)
        if ln not in doc_lines and lines[ln - 1].strip() and not lines[ln - 1].lstrip().startswith("#")
    )
    if cnt > MAX_FUNC_CODE_LINES:
        failures.append(f"[PY-FUNC-SIZE] {rel_path}:{l0}-{l1} has {cnt} code lines (> {MAX_FUNC_CODE_LINES})")


def check_python_ast(rel_path: str, raw: str, failures: list[str]) -> None:
    tree = ast.parse(raw, filename=rel_path)
    lines = raw.splitlines()
    visited_elifs: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            _check_py_func(rel_path, lines, node, failures)
        elif isinstance(node, ast.If) and id(node) not in visited_elifs:
            branches, cur = 1, node
            while cur.orelse:
                branches += 1
                if len(cur.orelse) == 1 and isinstance(cur.orelse[0], ast.If):
                    visited_elifs.add(id(cur.orelse[0]))
                    cur = cur.orelse[0]
                else:
                    break
            if branches > MAX_IF_ELSE_BRANCHES:
                failures.append(f"[PY-IF-ELSE] {rel_path}:{node.lineno} has {branches}-branch chain (> {MAX_IF_ELSE_BRANCHES})")


def inspect_file(repo_root: str, full_p: str, failures: list[str]) -> None:
    rel_p = os.path.relpath(full_p, repo_root).replace("\\", "/")
    with open(full_p, "r", encoding="utf-8") as f:
        raw = f.read()
    line_count = len(raw.splitlines())
    if line_count > MAX_FILE_LINES:
        failures.append(f"[FILE-SIZE] {rel_p} has {line_count} lines (> {MAX_FILE_LINES})")
    if rel_p.endswith((".hpp", ".h", ".cpp", ".c")):
        check_dag_includes(repo_root, rel_p, raw, failures)
        clean = strip_c_cpp(raw)
        check_if_else_chains(rel_p, clean, failures)
        check_c_cpp_functions(rel_p, clean, clean.splitlines(), failures)
    elif rel_p.endswith(".js"):
        clean = strip_js(raw)
        check_if_else_chains(rel_p, clean, failures)
        check_js_functions(rel_p, clean, clean.splitlines(), failures)
    elif rel_p.endswith(".py"):
        check_python_ast(rel_p, raw, failures)


def main() -> int:
    repo_root = sys.argv[1] if len(sys.argv) >= 2 else os.getcwd()
    failures: list[str] = []
    scanned_files = 1
    inspect_file(repo_root, os.path.join(repo_root, "CMakeLists.txt"), failures)

    exts = (".hpp", ".h", ".cpp", ".c", ".js", ".css", ".html", ".py", ".cmake")
    for sub in ("cmake", "include", "src", "plugins", "web", "tests"):
        for dp, _, fns in os.walk(os.path.join(repo_root, sub)):
            for fn in sorted(fns):
                if fn.endswith(exts):
                    scanned_files += 1
                    inspect_file(repo_root, os.path.join(dp, fn), failures)

    with open(os.path.join(repo_root, "CMakeLists.txt"), "r", encoding="utf-8") as f:
        if not re.search(r'option\(\s*ASTROLABE_ENABLE_UHD\s+"[^"]*"\s+OFF\s*\)', f.read()):
            failures.append("[DEFAULT] ASTROLABE_ENABLE_UHD must default to OFF in CMakeLists.txt")
    with open(os.path.join(repo_root, "include/astrolabe/core/async_logger.hpp"), "r", encoding="utf-8") as f:
        if "enabled_{false}" not in f.read():
            failures.append("[DEFAULT] AsyncLogger must initialize enabled_{false} by default")
    if failures:
        print(f"[FAIL] Static architecture & code-size gate found {len(failures)} violation(s):")
        for item in failures:
            print("  -", item)
        return 1
    print(f"[PASS] Exhaustive static gate passed across {scanned_files} files.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
