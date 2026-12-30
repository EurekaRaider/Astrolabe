"""Lexers and statement scanners for Astrolabe's static architecture gate."""

from __future__ import annotations

import re

CPP_COMMENT_STR_RE = re.compile(
    r"/(?:\\\r?\n)*/(?:\\\r?\n|[^\n])*"
    r"|/(?:\\\r?\n)*\*[\s\S]*?\*(?:\\\r?\n)*/"
    r"|R\"([^()\\\s]{0,16})\([\s\S]*?\)\1\""
    r"|\"(?:\\\r?\n|\\(?:\\\r?\n)*[^\r\n]|[^\"\\\n])*\""
    r"|\b0[xX][0-9A-Fa-f]+(?:'[0-9A-Fa-f]+)+(?:\.[0-9A-Fa-f]*(?:'[0-9A-Fa-f]+)*)?(?:[pP][+-]?[0-9]+(?:'[0-9]+)*)?"
    r"|\b0[xX][0-9A-Fa-f]*\.[0-9A-Fa-f]*(?:'[0-9A-Fa-f]+)+(?:[pP][+-]?[0-9]+(?:'[0-9]+)*)?"
    r"|\b0[xX](?:[0-9A-Fa-f]+(?:\.[0-9A-Fa-f]*)?|\.[0-9A-Fa-f]+)[pP][+-]?[0-9]+(?:'[0-9]+)+"
    r"|\b0[bB][01]+(?:'[01]+)+"
    r"|\b[0-9]+(?:'[0-9]+)+(?:\.(?:[0-9]+(?:'[0-9]+)*)?)?(?:[eE][+-]?[0-9]+(?:'[0-9]+)*)?"
    r"|(?:\b[0-9]+)?\.[0-9]+(?:'[0-9]+)+(?:[eE][+-]?[0-9]+(?:'[0-9]+)*)?"
    r"|(?:\b[0-9]+(?:\.[0-9]*)?|\.[0-9]+)[eE][+-]?[0-9]+(?:'[0-9]+)+"
    r"|'(?:\\\r?\n|\\(?:\\\r?\n)*[^\r\n]|[^'\\\n])*'"
    r"|\\\r?\n",
    re.MULTILINE,
)

JS_REGEX_PREV_CHARS = set("=(,[!&|?:;{}~^+-%<>*/")
JS_REGEX_PREV_KWS = {
    "return", "typeof", "void", "delete", "throw", "case", "in", "of",
    "else", "do", "yield", "await", "new", "default",
}
JS_REGEX_PAREN_KWS = {"if", "while", "for", "with"}
JS_ASI_CONT_CHARS = set("+-*/%&|^?:,=.( [{")
JS_ASI_NEXT_RE = re.compile(r"(?:else\b|if\b|\})")
IF_HDR_RE = re.compile(r"\bif(?:\s+!?\s*consteval\b|\s+constexpr\s*\(|\s*\()")


def strip_c_cpp(code: str) -> str:
    return CPP_COMMENT_STR_RE.sub(lambda m: " " + "\n" * m.group(0).count("\n"), code)


def _skip_js_quoted(code: str, idx: int, quote: str, out: list[str]) -> int:
    n = len(code)
    idx += 1
    out.append(" 0")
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
            out.append("0 ")
            return idx + 1
        idx += 1
    return n


def _skip_js_regex(code: str, idx: int, out: list[str]) -> int:
    n = len(code)
    idx += 1
    in_class = False
    out.append(" 0")
    while idx < n:
        ch = code[idx]
        if ch == "\n":
            out.append("\n")
            return idx + 1
        if ch == "\\":
            if idx + 1 < n and code[idx + 1] == "\n":
                out.append("\n")
                return idx + 2
            idx += 2
            continue
        if ch == "[":
            in_class = True
        elif ch == "]":
            in_class = False
        elif ch == "/" and not in_class:
            idx += 1
            while idx < n and code[idx].isalpha():
                idx += 1
            out.append("0 ")
            return idx
        idx += 1
    return n


def _js_trailing_nonspace(out: list[str], limit: int = 32) -> str:
    parts: list[str] = []
    got = 0
    for chunk in reversed(out):
        s = chunk.rstrip() if got == 0 else chunk
        if not s:
            continue
        parts.append(s)
        got += len(s)
        if got >= limit:
            break
    return "".join(reversed(parts))


def _js_paren_is_ctrl_header(out: list[str]) -> bool:
    joined = "".join(out).rstrip()
    if not joined.endswith(")"):
        return False
    depth = 0
    for i in range(len(joined) - 1, -1, -1):
        if joined[i] == ")":
            depth += 1
        elif joined[i] == "(":
            depth -= 1
            if depth == 0:
                head = joined[:i]
                fa = re.search(r"\bfor\s+await\s*$", head)
                if fa:
                    return not head[: fa.start()].rstrip().endswith(".")
                m = re.search(r"([A-Za-z_$][A-Za-z0-9_$]*)\s*$", head)
                if not m or m.group(1) not in JS_REGEX_PAREN_KWS:
                    return False
                return not head[: m.start()].rstrip().endswith(".")
    return False


def _js_can_start_regex(out: list[str]) -> bool:
    s = _js_trailing_nonspace(out)
    if not s:
        return True
    if s.endswith(("++", "--")):
        return False
    if s[-1] == ")":
        return _js_paren_is_ctrl_header(out)
    if s[-1] in JS_REGEX_PREV_CHARS:
        return True
    m = re.search(r"([A-Za-z_$][A-Za-z0-9_$]*)$", s)
    if not m or m.group(1) not in JS_REGEX_PREV_KWS:
        return False
    return not s[: m.start()].rstrip().endswith(".")


def _skip_js_template(code: str, idx: int, out: list[str]) -> int:
    n = len(code)
    idx += 1
    out.append(" 0")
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
            out.append("\n" if ch == "\n" else "0 ")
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
        out.append(" " + "\n" * code[idx:stop].count("\n"))
        return stop
    if ch == "/" and _js_can_start_regex(out):
        return _skip_js_regex(code, idx, out)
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


def _skip_simple_stmt(text: str, idx: int, is_js: bool = False) -> int:
    n, prev_ch, last_ch = len(text), "", ""
    while idx < n:
        ch = text[idx]
        if ch == ";":
            return idx + 1
        if is_js and ch == "\n" and last_ch:
            is_postfix = last_ch in ("+", "-") and prev_ch == last_ch
            if is_postfix or last_ch not in JS_ASI_CONT_CHARS:
                nxt = idx + 1
                while nxt < n and text[nxt].isspace():
                    nxt += 1
                if nxt >= n or JS_ASI_NEXT_RE.match(text[nxt:]):
                    return idx + 1
        if ch in "({[":
            close_c = ")" if ch == "(" else ("}" if ch == "{" else "]")
            idx = skip_balanced(text, idx, ch, close_c)
            prev_ch, last_ch = last_ch, close_c
            continue
        if not ch.isspace():
            prev_ch, last_ch = last_ch, ch
        idx += 1
    return n


def _skip_do_stmt(text: str, idx: int, is_js: bool) -> int:
    n = len(text)
    idx = skip_statement(text, idx, is_js)
    while idx < n and text[idx].isspace():
        idx += 1
    wm = re.match(r"while\s*\(", text[idx:])
    if wm:
        idx = skip_balanced(text, idx + wm.end() - 1, "(", ")")
        while idx < n and text[idx].isspace():
            idx += 1
        if idx < n and text[idx] == ";":
            return idx + 1
    return idx


def _skip_nested_if_stmt(text: str, idx: int, is_js: bool) -> int:
    n = len(text)
    idx = skip_statement(text, idx, is_js)
    while idx < n and text[idx].isspace():
        idx += 1
    em = re.match(r"else\b", text[idx:])
    if em:
        return skip_statement(text, idx + em.end(), is_js)
    return idx


def _skip_try_stmt(text: str, idx: int, is_js: bool) -> int:
    n = len(text)
    idx = skip_statement(text, idx, is_js)
    while True:
        while idx < n and text[idx].isspace():
            idx += 1
        cm = re.match(r"catch\b", text[idx:])
        if not cm:
            break
        idx += cm.end()
        while idx < n and text[idx].isspace():
            idx += 1
        if idx < n and text[idx] == "(":
            idx = skip_balanced(text, idx, "(", ")")
        idx = skip_statement(text, idx, is_js)
    if is_js:
        while idx < n and text[idx].isspace():
            idx += 1
        fm = re.match(r"finally\b", text[idx:])
        if fm:
            idx = skip_statement(text, idx + fm.end(), is_js)
    return idx


def skip_statement(text: str, idx: int, is_js: bool = False) -> int:
    n = len(text)
    while idx < n:
        while idx < n and text[idx].isspace():
            idx += 1
        if idx >= n:
            return n
        if not is_js and text[idx : idx + 2] == "[[":
            idx = skip_balanced(text, idx, "[", "]")
            continue
        if tm := re.match(r"try\b", text[idx:]):
            return _skip_try_stmt(text, idx + tm.end(), is_js)
        if dm := re.match(r"do\b", text[idx:]):
            return _skip_do_stmt(text, idx + dm.end(), is_js)
        if not is_js:
            if cm := re.match(r"if\s+!?\s*consteval\b", text[idx:]):
                return _skip_nested_if_stmt(text, idx + cm.end(), is_js)
        if im := re.match(r"if(?:\s+constexpr)?\s*\(", text[idx:]):
            return _skip_nested_if_stmt(text, skip_balanced(text, idx + im.end() - 1, "(", ")"), is_js)
        hdr_pat = r"(?:for(?:\s+await)?|while|switch)\s*\(" if is_js else r"(?:for|while|switch)\s*\("
        if hdr := re.match(hdr_pat, text[idx:]):
            idx = skip_balanced(text, idx + hdr.end() - 1, "(", ")")
            continue
        if text[idx] == "{":
            return skip_balanced(text, idx, "{", "}")
        return _skip_simple_stmt(text, idx, is_js)
    return n


def _advance_if_header(clean: str, start: int, m: re.Match[str], is_js: bool) -> int:
    end = start + m.end()
    if not is_js and clean[end - 1] != "(":
        return end
    return skip_balanced(clean, end - 1, "(", ")")


def _is_preproc_if(clean: str, pos: int) -> bool:
    line_start = clean.rfind("\n", 0, pos) + 1
    return bool(re.fullmatch(r"\s*#\s*", clean[line_start:pos]))


def _skip_ws_and_preproc(clean: str, cur: int, is_js: bool) -> int:
    n = len(clean)
    while cur < n:
        if clean[cur].isspace():
            cur += 1
        elif not is_js and clean[cur] == "#":
            nl = clean.find("\n", cur)
            cur = n if nl == -1 else nl + 1
        else:
            break
    return cur


def check_if_else_chains(
    rel_path: str, clean: str, failures: list[str], max_branches: int, is_js: bool = False
) -> None:
    n = len(clean)
    visited_else_ifs: set[int] = set()
    for m in IF_HDR_RE.finditer(clean):
        if m.start() in visited_else_ifs or (is_js and clean[m.end() - 1] != "("):
            continue
        if not is_js and _is_preproc_if(clean, m.start()):
            continue
        cur = skip_statement(clean, _advance_if_header(clean, 0, m, is_js), is_js)
        branches, start_ln = 1, clean.count("\n", 0, m.start()) + 1
        while True:
            cur = _skip_ws_and_preproc(clean, cur, is_js)
            em = re.match(r"else\b", clean[cur:])
            if not em:
                break
            after_else = cur + em.end()
            while after_else < n:
                after_else = _skip_ws_and_preproc(clean, after_else, is_js)
                if not is_js and clean[after_else : after_else + 2] == "[[":
                    after_else = skip_balanced(clean, after_else, "[", "]")
                else:
                    break
            im = IF_HDR_RE.match(clean[after_else:])
            branches += 1
            if not im or (is_js and clean[after_else + im.end() - 1] != "("):
                cur = skip_statement(clean, after_else, is_js)
                break
            visited_else_ifs.add(after_else)
            cur = skip_statement(clean, _advance_if_header(clean, after_else, im, is_js), is_js)
        if branches > max_branches:
            failures.append(
                f"[IF-ELSE] {rel_path}:{start_ln} has {branches}-branch chain (> {max_branches})"
            )


def skip_cpp_tpl_angles(text: str, idx: int) -> int:
    depth, pdepth, n = 0, 0, len(text)
    while idx < n:
        ch = text[idx]
        if ch == "(":
            pdepth += 1
        elif ch == ")":
            pdepth = max(0, pdepth - 1)
        elif pdepth == 0:
            if text[idx : idx + 3] == "<=>":
                idx += 3
                continue
            if text[idx : idx + 2] in ("<<", "<=", ">=", "->"):
                idx += 2
                continue
            if ch == "<":
                depth += 1
            elif ch == ">":
                depth -= 1
                if depth == 0:
                    return idx + 1
        idx += 1
    return n


def _skip_lambda_trailing_ret(clean: str, cur: int) -> int:
    n = len(clean)
    while cur < n and clean[cur] not in ("{", ";"):
        if clean[cur] == "(":
            cur = skip_balanced(clean, cur, "(", ")")
        elif clean[cur] == "<":
            cur = skip_cpp_tpl_angles(clean, cur)
        elif re.match(r"requires\b", clean[cur:]):
            break
        else:
            cur += 1
    return cur


def _skip_lambda_requires(clean: str, cur: int) -> int:
    n = len(clean)
    while cur < n and clean[cur] not in ("{", ";"):
        if clean[cur] == "(":
            cur = skip_balanced(clean, cur, "(", ")")
        elif clean[cur] == "<":
            cur = skip_cpp_tpl_angles(clean, cur)
        elif re.match(r"requires\b", clean[cur:]):
            cur += 8
            while cur < n and clean[cur].isspace():
                cur += 1
            if cur < n and clean[cur] == "(":
                cur = skip_balanced(clean, cur, "(", ")")
            while cur < n and clean[cur].isspace():
                cur += 1
            if cur < n and clean[cur] == "{":
                cur = skip_balanced(clean, cur, "{", "}")
        else:
            cur += 1
    return cur


def skip_lambda_specifiers(clean: str, cur: int) -> int:
    n = len(clean)
    while cur < n:
        while cur < n and clean[cur].isspace():
            cur += 1
        if cur >= n or clean[cur] in ("{", ";"):
            return cur
        if clean[cur : cur + 2] == "[[":
            cur = skip_balanced(clean, cur, "[", "]")
            continue
        if km := re.match(r"(?:mutable|constexpr|consteval|static)\b", clean[cur:]):
            cur += km.end()
            continue
        if nm := re.match(r"noexcept\b", clean[cur:]):
            cur += nm.end()
            while cur < n and clean[cur].isspace():
                cur += 1
            if cur < n and clean[cur] == "(":
                cur = skip_balanced(clean, cur, "(", ")")
            continue
        if clean[cur : cur + 2] == "->":
            cur = _skip_lambda_trailing_ret(clean, cur + 2)
            continue
        if rm := re.match(r"requires\b", clean[cur:]):
            cur = _skip_lambda_requires(clean, cur + rm.end())
            continue
        break
    return cur
