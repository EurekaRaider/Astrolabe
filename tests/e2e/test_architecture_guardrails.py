#!/usr/bin/env python3
"""100% exhaustive static architecture, modularity, DAG, and size gate for Astrolabe.

Enforces automatically on every CTest run across production, build, web, and test files:
  1. Strict 12-layer acyclic CMake dependency DAG across normalized <...> and "..." #includes,
     HAL sub-layer isolation, wavegen/host app separation, and ISO C11 allowlist in sample_zigbee.
  2. File size ceiling: <= 500 lines across CMakeLists.txt, CMakePresets.json, cmake/, include/,
     src/, plugins/, web/, and tests/.
  3. Function size ceiling: <= 50 effective code lines across C, C++ (incl. lambdas), JS, and Python.
  4. Conditional chain ceiling: <= 5 total branches on any if / else-if / elif / else chain.
  5. Runtime & build defaults: ASTROLABE_ENABLE_UHD=OFF by default, AsyncLogger off by default.
"""

from __future__ import annotations

import ast
import os
import re
import sys

from arch_gate_dag import check_cmake_dag, check_dag_includes
from arch_gate_parsers import (
    check_if_else_chains,
    skip_balanced,
    skip_cpp_tpl_angles,
    skip_lambda_specifiers,
    strip_c_cpp,
    strip_js,
)

MAX_FILE_LINES = 500
MAX_FUNC_CODE_LINES = 50
MAX_IF_ELSE_BRANCHES = 5

JS_NON_METHOD_KWS = {"if", "for", "while", "switch", "catch", "function", "return"}
CPP_TYPE_ATTR_KWS = {
    "alignas", "__attribute__", "declspec", "__declspec",
    "sizeof", "alignof", "decltype", "noexcept",
}
CPP_KW_KIND = {
    **{k: "ns" for k in ("namespace", "extern")},
    **{k: "type" for k in ("class", "struct", "enum", "union")},
    **{k: "ctrl" for k in ("if", "for", "while", "switch", "catch", "else", "do")},
}


def count_code_lines(clines: list[str], l0: int, l1: int) -> int:
    return sum(1 for k in range(l0 - 1, min(l1, len(clines))) if clines[k].strip() not in ("", "{", "}"))


def _classify_open_brace(state: dict[str, object], brace_kind: dict[int, str], depth: int) -> str:
    parent_k = brace_kind.get(depth - 1, "top")
    if parent_k == "req_expr" or int(state["pdepth"]) > 0:
        return "req_expr"
    if state["in_req_expr"]:
        state["in_req_expr"] = False
        return "req_expr"
    if state["in_ctor"] and depth == int(state["ctor_depth"]) + 1:
        if bool(state["ctor_ready"]):
            state["in_ctor"] = False
            return "func"
        return "ctor_init"
    if state["last_kw"] == "ns" and not state["saw_pclose"]:
        return "ns"
    if state["last_kw"] == "type":
        return "type"
    is_func = parent_k in ("top", "ns", "type") and bool(state["saw_pclose"]) and state["last_kw"] != "ctrl"
    return "func" if is_func else "block"


def _step_cpp_punct(tok: str, state: dict[str, object], depth: int) -> None:
    if tok == ";":
        state["last_kw"], state["saw_pclose"], state["in_ctor"] = None, False, False
        state["in_trailing_ret"], state["in_req_clause"], state["in_req_expr"] = False, False, False
        state["in_trailing_req"], state["in_type_base"] = False, False
    elif tok == "=":
        state["saw_pclose"] = False
    elif tok == "->":
        state["in_trailing_ret"] = True
    elif tok == "," and state["in_ctor"] and depth == int(state["ctor_depth"]):
        state["ctor_ready"] = False
    elif tok == ":":
        if state["last_kw"] == "type":
            state["in_type_base"] = True
        elif state["saw_pclose"] and state["last_kw"] != "ctrl" and not state["in_ctor"]:
            if state["cur_bkind"] in ("top", "ns", "type"):
                state["in_ctor"], state["ctor_depth"], state["ctor_ready"] = True, depth, False


def _step_cpp_template_angle(tok: str, state: dict[str, object]) -> bool:
    tdepth = int(state["tdepth"])
    if state["want_tpl_angle"]:
        state["want_tpl_angle"] = False
        if tok == "<":
            state["tdepth"], state["tpl_pdepth"] = 1, 0
            return True
    if tdepth > 0:
        tp = int(state["tpl_pdepth"])
        if tok == "(":
            state["tpl_pdepth"] = tp + 1
        elif tok == ")":
            state["tpl_pdepth"] = max(0, tp - 1)
        elif tp == 0 and tok == "<":
            state["tdepth"] = tdepth + 1
        elif tp == 0 and tok == ">":
            state["tdepth"] = tdepth - 1
        return True
    return False


def _in_open_cpp_attr(clean: str, start: int, end: int) -> bool:
    op = clean.rfind("[[", start, end)
    return op != -1 and clean.rfind("]]", op, end) == -1


def _step_cpp_parens(tok: str, pos: int, clean: str, state: dict[str, object], depth: int) -> None:
    pdepth = int(state["pdepth"])
    if tok == "(" and pdepth == 0:
        pm = re.search(r"([A-Za-z_][A-Za-z0-9_]*)\s*$", clean[max(0, pos - 64) : pos])
        attr_start = int(state["type_pos"]) if state["last_kw"] == "type" else 0
        in_attr = _in_open_cpp_attr(clean, attr_start, pos)
        is_attr_kw = bool(
            in_attr or int(state["bkt_depth"]) > 0 or (pm and pm.group(1) in CPP_TYPE_ATTR_KWS)
        )
        state["paren_is_attr"] = is_attr_kw
        if state["last_kw"] == "type" and not state["in_type_base"] and not is_attr_kw:
            state["last_kw"] = None
    pdepth = pdepth + 1 if tok == "(" else max(0, pdepth - 1)
    state["pdepth"] = pdepth
    if tok == ")" and pdepth == 0:
        if state["last_kw"] != "type" and not state["paren_is_attr"]:
            state["saw_pclose"] = True
        state["paren_is_attr"] = False
        if state["in_ctor"] and depth == int(state["ctor_depth"]):
            state["ctor_ready"] = True


def _step_cpp_non_brace(tok: str, pos: int, clean: str, state: dict[str, object], depth: int) -> None:
    if state["cur_bkind"] == "req_expr":
        return
    pdepth = int(state["pdepth"])
    if pdepth == 0 and _step_cpp_template_angle(tok, state):
        return
    if tok in ("[", "]"):
        if pdepth == 0:
            bd = int(state["bkt_depth"])
            state["bkt_depth"] = bd + 1 if tok == "[" else max(0, bd - 1)
        return
    if tok in ("(", ")"):
        _step_cpp_parens(tok, pos, clean, state, depth)
        return
    if tok == ">" and pdepth == 0 and int(state["tdepth"]) == 0:
        if not (state["in_trailing_ret"] or state["in_trailing_req"] or state["in_ctor"]):
            state["saw_pclose"] = False
        return
    if tok == "template" and pdepth == 0 and state["cur_bkind"] in ("top", "ns", "type"):
        state["want_tpl_angle"] = True
        return
    if tok == "requires" and pdepth == 0:
        prev_seg = clean[:pos].rstrip()
        is_expr_ctx = bool(state["in_req_clause"]) or prev_seg[-1:] in ("=", "(", ",", "&", "|", "!") or bool(
            re.search(r"\b(?:requires|and|or|not|return|co_return|co_yield)$", prev_seg)
        )
        state["in_req_expr" if is_expr_ctx else "in_req_clause"] = True
        if not is_expr_ctx and state["saw_pclose"]:
            state["in_trailing_req"] = True
        return
    kw = CPP_KW_KIND.get(tok)
    if kw in ("ctrl", "ns") and pdepth == 0:
        state["last_kw"] = kw
        if kw == "ns":
            state["saw_pclose"] = False
    elif kw == "type" and pdepth == 0 and not (state["in_ctor"] or state["in_trailing_ret"] or state["in_trailing_req"]):
        state["last_kw"], state["saw_pclose"], state["type_pos"], state["in_type_base"] = "type", False, pos, False
    elif pdepth == 0 and tok not in ("<", ">", "<<", "<=", ">=", "<=>", "==", "!="):
        _step_cpp_punct(tok, state, depth)


def _skip_ws_and_attrs(clean: str, cur: int) -> int:
    n = len(clean)
    while cur < n:
        if clean[cur].isspace():
            cur += 1
        elif clean[cur : cur + 2] == "[[":
            cur = skip_balanced(clean, cur, "[", "]")
        else:
            break
    return cur


def _check_cpp_lambdas(
    rel_path: str, clean: str, clines: list[str], checked: set[int], failures: list[str]
) -> None:
    n, idx = len(clean), 0
    while idx < n:
        pos = clean.find("[", idx)
        if pos == -1:
            break
        prev = clean[:pos].rstrip()
        if prev and (prev[-1].isalnum() or prev[-1] in ("_", ")", "]")):
            idx = pos + 1
            continue
        cur = _skip_ws_and_attrs(clean, skip_balanced(clean, pos, "[", "]"))
        if cur < n and clean[cur] == "<":
            cur = _skip_ws_and_attrs(clean, skip_cpp_tpl_angles(clean, cur))
        if cur < n and clean[cur] == "(":
            cur = skip_balanced(clean, cur, "(", ")")
        cur = skip_lambda_specifiers(clean, cur)
        if cur < n and clean[cur] == "{" and cur not in checked:
            b_end = skip_balanced(clean, cur, "{", "}")
            l0, l1 = clean.count("\n", 0, cur) + 1, clean.count("\n", 0, b_end) + 1
            cnt = count_code_lines(clines, l0, l1)
            if cnt > MAX_FUNC_CODE_LINES:
                failures.append(f"[LAMBDA-SIZE] {rel_path}:{l0}-{l1} has {cnt} code lines (> {MAX_FUNC_CODE_LINES})")
            checked.add(cur)
        idx = pos + 1


def _reset_cpp_brace_state(state: dict[str, object]) -> None:
    state["last_kw"], state["saw_pclose"], state["in_trailing_ret"] = None, False, False
    state["in_req_clause"], state["in_trailing_req"], state["want_tpl_angle"] = False, False, False
    state["tdepth"], state["tpl_pdepth"], state["bkt_depth"], state["in_type_base"] = 0, 0, 0, False


def check_c_cpp_functions(rel_path: str, clean: str, clines: list[str], failures: list[str]) -> None:
    tok_re = re.compile(
        r"::|->|<=>|<<|<=|>=|==|!=|\b(?:namespace|extern|template|class|struct|enum|union|if|for|while|switch|catch|else|do|requires)\b|[{}()\[\];,:<>=]"
    )
    depth = 0
    state: dict[str, object] = {
        "pdepth": 0, "tdepth": 0, "tpl_pdepth": 0, "bkt_depth": 0, "want_tpl_angle": False,
        "last_kw": None, "type_pos": 0, "saw_pclose": False, "paren_is_attr": False,
        "in_trailing_ret": False, "in_req_clause": False, "in_trailing_req": False,
        "in_req_expr": False, "in_type_base": False, "in_ctor": False, "ctor_depth": 0,
        "ctor_ready": False, "cur_bkind": "top",
    }
    brace_open: dict[int, int] = {}
    brace_kind: dict[int, str] = {}
    checked_opens: set[int] = set()
    for m in tok_re.finditer(clean):
        tok = m.group(0)
        if tok == "{":
            depth += 1
            brace_open[depth] = m.start()
            brace_kind[depth] = _classify_open_brace(state, brace_kind, depth)
            state["cur_bkind"] = brace_kind[depth]
            if brace_kind[depth] != "req_expr":
                _reset_cpp_brace_state(state)
        elif tok == "}":
            kind = brace_kind.pop(depth, None)
            op = brace_open.pop(depth, 0)
            if kind == "func":
                checked_opens.add(op)
                l0, l1 = clean.count("\n", 0, op) + 1, clean.count("\n", 0, m.end()) + 1
                cnt = count_code_lines(clines, l0, l1)
                if cnt > MAX_FUNC_CODE_LINES:
                    failures.append(f"[FUNC-SIZE] {rel_path}:{l0}-{l1} has {cnt} code lines (> {MAX_FUNC_CODE_LINES})")
            depth = max(0, depth - 1)
            state["cur_bkind"] = brace_kind.get(depth, "top")
            if kind == "ctor_init" and state["in_ctor"] and depth == int(state["ctor_depth"]):
                state["ctor_ready"] = True
            if kind != "req_expr":
                _reset_cpp_brace_state(state)
        else:
            _step_cpp_non_brace(tok, m.start(), clean, state, depth)
    _check_cpp_lambdas(rel_path, clean, clines, checked_opens, failures)


def _is_js_iife_wrapper(clean: str, b_open: int, b_end: int) -> bool:
    head = re.fullmatch(r"\(\s*(?:(?:async\s+)?function\s*\*?\s*\([^)]*\)|\(\s*\)\s*=>)", clean[:b_open].strip())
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
    for fm in re.finditer(r"\bfunction(?:\s*\*\s*[A-Za-z0-9_$]*|\s+[A-Za-z0-9_$]+)?\s*\(", clean):
        p_end = skip_balanced(clean, fm.end() - 1, "(", ")")
        while p_end < len(clean) and clean[p_end].isspace():
            p_end += 1
        if p_end < len(clean) and clean[p_end] == "{":
            _record_js_func(rel_path, clean, clines, fm.start(), p_end, seen, failures)
    for am in re.finditer(r"(?:\)|[A-Za-z_$][A-Za-z0-9_$]*)\s*=>\s*\{", clean):
        _record_js_func(rel_path, clean, clines, am.start(), am.end() - 1, seen, failures)
    meth_re = re.compile(
        r"(?:^|[,{;\n}])\s*(?:static(?:\s+|\s*(?=\*)))?(?:async(?:\s+|\s*(?=\*)))?\*?\s*(?:(?:get|set)\s+)?(#?[A-Za-z_$][A-Za-z0-9_$]*)\s*\("
    )
    for mm in meth_re.finditer(clean):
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
        check_if_else_chains(rel_p, clean, failures, MAX_IF_ELSE_BRANCHES)
        check_c_cpp_functions(rel_p, clean, clean.splitlines(), failures)
    elif rel_p.endswith(".js"):
        clean = strip_js(raw)
        check_if_else_chains(rel_p, clean, failures, MAX_IF_ELSE_BRANCHES, is_js=True)
        check_js_functions(rel_p, clean, clean.splitlines(), failures)
    elif rel_p.endswith(".py"):
        check_python_ast(rel_p, raw, failures)


def _self_test_dag_and_cpp(repo_root: str) -> list[str]:
    errs: list[str] = []
    for label, src, expect_hit in (
        ("core-engine-fwd", '#include "astrolabe/core/host_engine.hpp"\n', True),
        ("str-blk-comment", 'const char* a = "/*";\n#include <astrolabe/engine/host_engine.hpp>\nconst char* b = "*/";\n', True),
        ("raw-str-fp", 'const char* r = R"(\n#include <astrolabe/hal/virtual/virtual_rf_device.hpp>\n)";\n', False),
        ("raw-str-fn", 'const char* r = R"(\n/*\n)";\n#include <astrolabe/hal/virtual/virtual_rf_device.hpp>\n', True),
        ("inc-inline-blk", '#include /* hi */ "astrolabe/hal/virtual/virtual_rf_device.hpp"\n', True),
        ("inc-macro", "#include SOME_MACRO_HDR\n", True),
        ("inc-next", '#include_next <stdint.h>\n', True),
        ("inc-digraph", '%:include "astrolabe/hal/virtual/virtual_rf_device.hpp"\n', True),
        ("inc-abs", '#include "/abs/path/virtual_rf_device.hpp"\n', True),
    ):
        fd: list[str] = []
        check_dag_includes(repo_root, "include/astrolabe/core/x.hpp", src, fd)
        if bool(fd) != expect_hit:
            errs.append(f"[SELF-TEST] DAG check mismatch on {label}")
    body = "int x = 0;\n" * (MAX_FUNC_CODE_LINES + 2)
    for label, snippet, expect_hit in (
        ("tpl-class", f"template<class T> void f(T) {{\n{body}}}\n", True),
        ("elab-ret", f"struct Foo f() {{\n{body}}}\n", True),
        ("trailing-req", f"template<typename T> void f(T) requires C<T> {{\n{body}}}\n", True),
        ("req-expr-semi", f"template<typename T> void f(T t) requires requires {{ t.x(); }} {{\n{body}}}\n", True),
        ("tpl-le-op", f"template<typename T, std::enable_if_t<sizeof(T) <= 8, int> = 0> void f(T) {{\n{body}}}\n", True),
        ("req-elab-type", f"template<typename T> void f(T) requires std::is_base_of_v<struct B, T> {{\n{body}}}\n", True),
        ("type-attr-fp", f'struct [[nodiscard("ok")]] Foo : Base<sizeof(int)> {{\n{body}}};\n', False),
        ("concept-req-fp", f"template<typename T> concept Big = Foo<T> and requires(T a) {{\n{body}}};\n", False),
        ("lead-req-fp", f"template<typename T> requires requires(T t) {{\n{body}}} void tiny(T) {{}}\n", False),
        ("spliced-cmt", f"/\\\n/ cmt {{\nvoid big() {{\n{body}}}\n", True),
        ("str-line-cont", f'const char* s = "abc \\\n{{";\nvoid big() {{\n{body}}}\n', True),
        ("str-esc-splice", f'const char* s = "abc\\\\\nn{{";\nvoid big() {{\n{body}}}\n', True),
        ("ret-char-brace", f"char f() {{ return'{{'; }}\nvoid big() {{\n{body}}}\n", True),
        ("exp-hex-sep", f"void ok() {{ if (x > 1e1'0 && ch == '{{') return; double z = 0x1'0p1'0 + 0x.1p1'0; }}\nvoid big() {{\n{body}}}\n", True),
        ("lead-req-struct-fp", f"template<typename T> requires (sizeof(T) > 4) struct BigS {{\n{body}}};\n", False),
        ("alignas-table-fp", f"alignas(64) constexpr int kTbl[] = {{\n{body}}};\n", False),
        ("direct-init-tbl-fp", f"alignas(64) constexpr int kTbl[(4 * 16)] {{\n{body}}};\nstatic constexpr std::array<int, (1 + 2)> kA{{{{\n{body}}}}};\n", False),
        ("paren-req-expr-fp", f"template<typename T> void tiny(T) requires (requires(T t) {{\n{body}}}) {{}}\n", False),
        ("paren-req-trail-fn", f"template<typename T> void big(T) requires (requires(T t) {{ t.x(); }}) && std::is_base_of_v<struct B, T> {{\n{body}}}\n", True),
        ("lam-tpl-attr", f"const Fn kFns[] = {{ [][[nodiscard]]<int N = 1 << 4>() \\\n{{\n{body}}} }};\n", True),
        ("lam-req-noexc-sh", f"const Fn kFns[] = {{ []<typename T>(T x) noexcept(noexcept(f(x))) -> std::enable_if_t<sizeof(T) <= 8, int> requires (sizeof(T) > 0) {{\n{body}}} }};\n", True),
    ):
        fc: list[str] = []
        clean = strip_c_cpp(snippet)
        check_c_cpp_functions("t.cpp", clean, clean.splitlines(), fc)
        if bool(fc) != expect_hit:
            errs.append(f"[SELF-TEST] C++ size parser mismatch on {label}")
    return errs


def _self_test_gate(repo_root: str) -> list[str]:
    errs = _self_test_dag_and_cpp(repo_root)
    body = "int x = 0;\n" * (MAX_FUNC_CODE_LINES + 2)
    for label, js_src in (
        ("postfix-regex", f"const v = a++ / b; const r = /[/']/g;\nfunction big() {{\n{body}}}\n"),
        ("member-kw-div", f'const r = stats.in / 2, u = obj.if(a) / 2, s = "a/";\nclass C {{ #big() {{\n{body}}} }}\nconst end = "";\n'),
        ("for-await-default", f"export default /a'b/;\nasync function a(xs) {{ for await (const x of xs) /c'd/.test(x); }}\nfunction big() {{\n{body}}}\n"),
        ("ctrl-kw-regex", f"if (a) /a'b/.test(s); else /c'd/.test(s); await /e'f/;\nfunction big() {{\n{body}}}\n"),
        ("gen-fn-nospace", f"function*big() {{\n{body}}}\n"),
        ("gen-async-nospace", f"class C {{ async*gen() {{\n{body}}} }}\n"),
        ("gen-static-nospace", f"class C {{ static*gen() {{\n{body}}} }}\n"),
    ):
        fjs: list[str] = []
        jsc = strip_js(js_src)
        check_js_functions("t.js", jsc, jsc.splitlines(), fjs)
        if not fjs:
            errs.append(f"[SELF-TEST] JS lexer missed {label}")
    for label, src, is_js in (
        ("lambda-dowhile", "if (a) run([&]{ x(); }); else if (b) do { y(); } while (0); else if (c) z(); else if (d) z(); else if (e) z(); else z();", False),
        ("else-attr-nested", "if (a) [[likely]] { x(); } else [[unlikely]] if (b) if (in1) y(); else y2(); else if (c) z(); else if (d) z(); else if (e) z(); else z();", False),
        ("macro-linecont", "#define D(k) \\\n if (a) try { x(); } catch (...) { y(); } \\\n else if (b) z(); \\\n else if (c) z(); \\\n else if (d) z(); \\\n else if (e) z(); \\\n else z();\n", False),
        ("if-consteval", "if consteval { a(); } else if (b) c(); else if (d) e(); else if (f) g(); else if (h) i(); else j();", False),
        ("js-asi-forawait", "if (a) for await (const x of xs) { f(x); }\nelse if (b) x++\nelse if (c) y--\nelse if (d) return 4\nelse if (e) return 5\nelse return 6\n", True),
    ):
        fch: list[str] = []
        cleaned = strip_js(src) if is_js else strip_c_cpp(src)
        check_if_else_chains("t.js" if is_js else "t.cpp", cleaned, fch, MAX_IF_ELSE_BRANCHES, is_js=is_js)
        if not fch:
            errs.append(f"[SELF-TEST] if-else chain check missed {label}")
    return errs


def main() -> int:
    repo_root = sys.argv[1] if len(sys.argv) >= 2 else os.getcwd()
    failures: list[str] = _self_test_gate(repo_root)
    scanned_files = 0
    for root_file in ("CMakeLists.txt", "CMakePresets.json"):
        full_rf = os.path.join(repo_root, root_file)
        if os.path.exists(full_rf):
            scanned_files += 1
            inspect_file(repo_root, full_rf, failures)

    exts = (".hpp", ".h", ".cpp", ".c", ".js", ".css", ".html", ".py", ".cmake")
    for sub in ("cmake", "include", "src", "plugins", "web", "tests"):
        for dp, _, fns in os.walk(os.path.join(repo_root, sub)):
            for fn in sorted(fns):
                if fn == "CMakeLists.txt" or fn.endswith(exts):
                    scanned_files += 1
                    inspect_file(repo_root, os.path.join(dp, fn), failures)

    check_cmake_dag(repo_root, failures)
    with open(os.path.join(repo_root, "CMakeLists.txt"), "r", encoding="utf-8") as f:
        cmake_no_cmt = re.sub(r"#[^\n]*", "", f.read())
        if not re.search(r'option\(\s*ASTROLABE_ENABLE_UHD\s+"[^"]*"\s+OFF\s*\)', cmake_no_cmt):
            failures.append("[DEFAULT] ASTROLABE_ENABLE_UHD must default to OFF in CMakeLists.txt")
    with open(os.path.join(repo_root, "include/astrolabe/core/async_logger.hpp"), "r", encoding="utf-8") as f:
        if "enabled_{false}" not in strip_c_cpp(f.read()):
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
