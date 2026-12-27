#include "json_codec.hpp"
#include "web_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/web/web_server.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace astrolabe::web::detail {

HttpResponse HttpResponse::json(int code, std::string_view text, std::string payload) {
    HttpResponse r;
    r.status = code;
    r.status_text = std::string(text);
    r.content_type = "application/json; charset=utf-8";
    r.extra_headers.emplace_back("Cache-Control", "no-store");
    r.body.assign(payload.begin(), payload.end());
    return r;
}

HttpResponse HttpResponse::error_json(int code,
                                      std::string_view status_txt,
                                      std::string_view err_code,
                                      std::string_view message) {
    JsonWriter jw;
    jw.begin_object();
    jw.field_bool("ok", false);
    jw.field_string("code", err_code);
    jw.field_string("error", message);
    jw.end_object();
    return json(code, status_txt, jw.take());
}

HttpResponse HttpResponse::binary(std::vector<std::uint8_t> payload) {
    HttpResponse r;
    r.status = 200;
    r.status_text = "OK";
    r.content_type = "application/octet-stream";
    r.extra_headers.emplace_back("Cache-Control", "no-store");
    r.body = std::move(payload);
    return r;
}

HttpResponse HttpResponse::bytes(int code,
                                 std::string_view status_txt,
                                 std::string content_type,
                                 std::span<const std::uint8_t> data,
                                 std::string_view cache_control) {
    HttpResponse r;
    r.status = code;
    r.status_text = std::string(status_txt);
    r.content_type = std::move(content_type);
    r.extra_headers.emplace_back("Cache-Control", std::string(cache_control));
    r.body.assign(data.begin(), data.end());
    return r;
}

namespace {

constexpr std::uintmax_t kMaxStaticFileBytes = 16ULL * 1024ULL * 1024ULL;

[[nodiscard]] std::string url_decode_impl(std::string_view in, bool plus_as_space) {
    std::string out;
    out.reserve(in.size());
    auto hex_val = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
        if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
        return -1;
    };
    for (std::size_t i = 0; i < in.size(); ++i) {
        if (in[i] == '%' && i + 2 < in.size()) {
            const int hi = hex_val(in[i + 1]);
            const int lo = hex_val(in[i + 2]);
            if (hi >= 0 && lo >= 0) {
                out.push_back(static_cast<char>((hi << 4) | lo));
                i += 2;
                continue;
            }
        }
        out.push_back((plus_as_space && in[i] == '+') ? ' ' : in[i]);
    }
    return out;
}

[[nodiscard]] bool is_http_token_char(unsigned char c) noexcept {
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) return true;
    switch (c) {
        case '!': case '#': case '$': case '%': case '&': case '\'': case '*':
        case '+': case '-': case '.': case '^': case '_': case '`': case '|': case '~':
            return true;
        default:
            return false;
    }
}

[[nodiscard]] bool is_valid_header_name(std::string_view name) noexcept {
    if (name.empty()) return false;
    for (char c : name) {
        if (!is_http_token_char(static_cast<unsigned char>(c))) return false;
    }
    return true;
}

[[nodiscard]] bool contains_ctl_or_crlf(std::string_view s) noexcept {
    for (char c : s) {
        const auto u = static_cast<unsigned char>(c);
        if ((u < 0x20u && u != '\t') || u == 0x7Fu) return true;
    }
    return false;
}

[[nodiscard]] bool is_singleton_critical_header(std::string_view lower_key) noexcept {
    return lower_key == "content-length" || lower_key == "transfer-encoding" ||
           lower_key == "host" || lower_key == "origin" || lower_key == "sec-fetch-site" ||
           lower_key == "x-astrolabe-control" || lower_key == "x-astrolabe-token";
}

void parse_query_string(std::string_view qs, HttpRequest::StringMap& out) {
    std::size_t pos = 0;
    while (pos < qs.size()) {
        const std::size_t amp = qs.find('&', pos);
        const std::string_view pair =
            (amp == std::string_view::npos) ? qs.substr(pos) : qs.substr(pos, amp - pos);
        if (!pair.empty()) {
            const std::size_t eq = pair.find('=');
            if (eq == std::string_view::npos) {
                out[url_decode(pair)] = "";
            } else {
                out[url_decode(pair.substr(0, eq))] = url_decode(pair.substr(eq + 1));
            }
        }
        if (amp == std::string_view::npos) break;
        pos = amp + 1;
    }
}

[[nodiscard]] bool parse_header_lines(std::string_view lines_sv,
                                      HttpRequest& req,
                                      bool& duplicate_critical) {
    std::size_t pos = 0;
    while (pos < lines_sv.size()) {
        const std::size_t next = lines_sv.find("\r\n", pos);
        const std::string_view line = (next == std::string_view::npos)
                                          ? lines_sv.substr(pos)
                                          : lines_sv.substr(pos, next - pos);
        if (line.empty()) break;
        if (contains_ctl_or_crlf(line)) return false;
        const std::size_t colon = line.find(':');
        if (colon == std::string_view::npos) return false;
        const std::string_view raw_key = line.substr(0, colon);
        // RFC 7230 §3.2.4: reject whitespace before ':' (prevents request smuggling).
        if (!is_valid_header_name(raw_key)) return false;

        const std::string key = to_lower(raw_key);
        const std::string val = trim(line.substr(colon + 1));
        if (is_singleton_critical_header(key) && req.headers.contains(key)) {
            duplicate_critical = true;
        }
        if (key == "connection") {
            if (auto it = req.headers.find(key); it != req.headers.end()) {
                if (!it->second.empty() && !val.empty()) {
                    it->second += ", ";
                    it->second += val;
                } else if (!val.empty()) {
                    it->second = val;
                }
            } else {
                req.headers.emplace(key, val);
            }
        } else {
            req.headers[key] = val;
        }
        if (next == std::string_view::npos) break;
        pos = next + 2;
    }
    return true;
}

[[nodiscard]] std::string mime_for_path(std::string_view path) {
    constexpr std::array<std::pair<std::string_view, std::string_view>, 6> kMimeMap{{
        {".html", "text/html; charset=utf-8"},
        {".css", "text/css; charset=utf-8"},
        {".js", "application/javascript; charset=utf-8"},
        {".svg", "image/svg+xml"},
        {".json", "application/json; charset=utf-8"},
        {".png", "image/png"},
    }};
    for (const auto& [ext, mime] : kMimeMap) {
        if (path.ends_with(ext)) return std::string(mime);
    }
    return "application/octet-stream";
}

[[nodiscard]] bool is_safe_static_subpath(std::string_view p) noexcept {
    if (p.empty() || p[0] != '/') return false;
    if (p.size() > 1 && p[1] == '/') return false;
    if (p.find("..") != std::string_view::npos) return false;
    if (p.find('\\') != std::string_view::npos) return false;
    if (p.find('\0') != std::string_view::npos) return false;
    return true;
}

[[nodiscard]] std::string expand_html_includes(const std::filesystem::path& root,
                                               std::string_view html) {
    constexpr std::string_view kOpen = "<!-- @INCLUDE ";
    constexpr std::string_view kClose = " -->";
    std::string out;
    out.reserve(html.size() + 16384);
    std::size_t pos = 0;
    while (pos < html.size()) {
        const std::size_t tag = html.find(kOpen, pos);
        if (tag == std::string_view::npos) {
            out.append(html.substr(pos));
            break;
        }
        out.append(html.substr(pos, tag - pos));
        const std::size_t end_tag = html.find(kClose, tag + kOpen.size());
        if (end_tag == std::string_view::npos) {
            out.append(html.substr(tag));
            break;
        }
        const std::string rel_sub =
            std::string(trim_view(html.substr(tag + kOpen.size(), end_tag - (tag + kOpen.size()))));
        const std::string slash_sub = "/" + rel_sub;
        if (is_safe_static_subpath(slash_sub)) {
            std::error_code ec;
            const auto inc_path = std::filesystem::weakly_canonical(root / rel_sub, ec);
            const auto rel = ec ? std::filesystem::path{} : inc_path.lexically_relative(root);
            if (!ec && !rel.empty() && !rel.is_absolute() && *rel.begin() != ".." &&
                std::filesystem::is_regular_file(inc_path, ec)) {
                std::ifstream inc_ifs(inc_path, std::ios::binary);
                if (inc_ifs) {
                    out.append(std::istreambuf_iterator<char>(inc_ifs),
                               std::istreambuf_iterator<char>());
                }
            }
        }
        pos = end_tag + kClose.size();
    }
    return out;
}

[[nodiscard]] std::optional<HttpResponse> try_serve_override_file(std::string_view static_root,
                                                                  std::string_view norm_path) {
    std::error_code ec;
    const auto root = std::filesystem::weakly_canonical(static_root, ec);
    if (ec) return std::nullopt;
    const auto candidate = std::filesystem::weakly_canonical(root / norm_path.substr(1), ec);
    if (ec || !std::filesystem::is_regular_file(candidate, ec)) return std::nullopt;

    const auto rel = candidate.lexically_relative(root);
    const bool inside_root = !rel.empty() && !rel.is_absolute() && *rel.begin() != "..";
    if (!inside_root) return std::nullopt;

    const auto file_size_bytes = std::filesystem::file_size(candidate, ec);
    if (ec) {
        return HttpResponse::error_json(500, "Internal Server Error", "STATIC_READ_ERROR",
                                        "Failed to stat static asset");
    }
    if (file_size_bytes > kMaxStaticFileBytes) {
        return HttpResponse::error_json(413, "Payload Too Large", "STATIC_ASSET_TOO_LARGE",
                                        "Static asset exceeds 16 MiB limit");
    }
    std::ifstream ifs(candidate, std::ios::binary);
    if (!ifs) return std::nullopt;
    std::vector<std::uint8_t> data(static_cast<std::size_t>(file_size_bytes));
    if (file_size_bytes == 0 ||
        ifs.read(reinterpret_cast<char*>(data.data()),
                 static_cast<std::streamsize>(file_size_bytes))) {
        if (norm_path.ends_with(".html") && !data.empty()) {
            const std::string_view raw_sv(reinterpret_cast<const char*>(data.data()), data.size());
            if (raw_sv.find("<!-- @INCLUDE ") != std::string_view::npos) {
                const std::string stitched = expand_html_includes(root, raw_sv);
                const std::span<const std::uint8_t> bytes(
                    reinterpret_cast<const std::uint8_t*>(stitched.data()), stitched.size());
                return HttpResponse::bytes(200, "OK", mime_for_path(norm_path), bytes, "no-cache");
            }
        }
        return HttpResponse::bytes(200, "OK", mime_for_path(norm_path), data, "no-cache");
    }
    return std::nullopt;
}

} // namespace

std::string url_decode(std::string_view in) {
    return url_decode_impl(in, /*plus_as_space=*/true);
}

std::string url_decode_path(std::string_view in) {
    return url_decode_impl(in, /*plus_as_space=*/false);
}

std::vector<std::string> split_path_segments(std::string_view path) {
    std::vector<std::string> segs;
    std::size_t i = 0;
    while (i < path.size()) {
        while (i < path.size() && path[i] == '/') ++i;
        if (i >= path.size()) break;
        std::size_t j = i;
        while (j < path.size() && path[j] != '/') ++j;
        segs.emplace_back(path.substr(i, j - i));
        i = j;
    }
    return segs;
}

bool constant_time_equals(std::string_view a, std::string_view b) noexcept {
    const std::size_t max_len = std::max(a.size(), b.size());
    std::uint8_t diff = static_cast<std::uint8_t>(a.size() != b.size());
    for (std::size_t i = 0; i < max_len; ++i) {
        const std::uint8_t ca = (i < a.size()) ? static_cast<std::uint8_t>(a[i]) : 0u;
        const std::uint8_t cb = (i < b.size()) ? static_cast<std::uint8_t>(b[i]) : 0u;
        diff |= static_cast<std::uint8_t>(ca ^ cb);
    }
    return diff == 0u;
}

bool parse_request_head(std::string_view head, HttpRequest& req, bool& duplicate_critical) {
    duplicate_critical = false;
    const std::size_t line_end = head.find("\r\n");
    if (line_end == std::string_view::npos) return false;
    const std::string_view req_line = head.substr(0, line_end);
    if (contains_ctl_or_crlf(req_line) || req_line.find('\t') != std::string_view::npos) {
        return false;
    }

    const std::size_t sp1 = req_line.find(' ');
    if (sp1 == std::string_view::npos) return false;
    const std::size_t sp2 = req_line.find(' ', sp1 + 1);
    if (sp2 == std::string_view::npos) return false;
    if (req_line.find(' ', sp2 + 1) != std::string_view::npos) return false;

    const std::string_view method_sv = req_line.substr(0, sp1);
    if (!is_valid_header_name(method_sv)) return false;
    req.method = to_upper(method_sv);
    req.raw_target = std::string(req_line.substr(sp1 + 1, sp2 - sp1 - 1));
    req.http_version = to_upper(req_line.substr(sp2 + 1));
    if (req.http_version != "HTTP/1.1" && req.http_version != "HTTP/1.0") return false;

    const std::size_t qpos = req.raw_target.find('?');
    if (qpos == std::string::npos) {
        req.path = req.raw_target;
    } else {
        req.path = req.raw_target.substr(0, qpos);
        parse_query_string(std::string_view(req.raw_target).substr(qpos + 1), req.query);
    }
    if (!parse_header_lines(head.substr(line_end + 2), req, duplicate_critical)) return false;
    return !req.method.empty() && !req.path.empty();
}

std::string extract_host_without_port(std::string_view raw_host) {
    std::string s = to_lower(trim_view(raw_host));
    if (s.empty()) return "";
    if (s.front() == '[') {
        const auto rb = s.find(']');
        if (rb == std::string::npos) return "";
        if (rb + 1 == s.size()) return s;
        if (s[rb + 1] != ':' || rb + 2 >= s.size()) return "";
        for (std::size_t i = rb + 2; i < s.size(); ++i) {
            if (s[i] < '0' || s[i] > '9') return "";
        }
        return s.substr(0, rb + 1);
    }
    const auto colon = s.find(':');
    if (colon == std::string::npos) return s;
    if (s.find(':', colon + 1) != std::string::npos || colon + 1 >= s.size()) return "";
    for (std::size_t i = colon + 1; i < s.size(); ++i) {
        if (s[i] < '0' || s[i] > '9') return "";
    }
    return s.substr(0, colon);
}

bool is_strict_decimal_digits(std::string_view s) noexcept {
    if (s.empty()) return false;
    for (char c : s) {
        if (c < '0' || c > '9') return false;
    }
    return true;
}

bool is_allowed_host_and_origin(const WebServerOptions& opts, const HttpRequest& req) {
    const std::string bind_lc = to_lower(trim_view(opts.bind_address));
    const bool is_loopback_bind =
        (bind_lc == "127.0.0.1" || bind_lc == "localhost" || bind_lc == "::1" ||
         bind_lc == "[::1]");
    const bool is_wildcard_bind =
        (bind_lc.empty() || bind_lc == "0.0.0.0" || bind_lc == "::" || bind_lc == "[::]");
    if (auto h = req.header("host"); h && !is_wildcard_bind) {
        const std::string host_only = extract_host_without_port(*h);
        if (is_loopback_bind) {
            if (host_only != "127.0.0.1" && host_only != "localhost" && host_only != "[::1]") {
                return false;
            }
        } else {
            const bool bare_v6 = bind_lc.front() != '[' && bind_lc.find(':') != std::string::npos;
            const std::string expected_host = bare_v6 ? ("[" + bind_lc + "]") : bind_lc;
            if (host_only != expected_host) return false;
        }
    }
    const bool is_mutating =
        (req.method != "GET" && req.method != "HEAD" && req.method != "OPTIONS");
    if (!is_mutating && req.path.rfind("/api/", 0) != 0) return true;

    if (auto sfs = req.header("sec-fetch-site")) {
        if (to_lower(trim_view(*sfs)) == "cross-site") return false;
    }
    if (auto orig = req.header("origin")) {
        const std::string o = to_lower(trim_view(*orig));
        if (!o.empty()) {
            if (o == "null") return false;
            const auto scheme_pos = o.find("://");
            if (scheme_pos == std::string::npos) return false;
            std::string orig_host = o.substr(scheme_pos + 3);
            const auto slash = orig_host.find('/');
            if (slash != std::string::npos) orig_host.erase(slash);
            const auto h = req.header("host");
            if (!h || orig_host != to_lower(trim_view(*h))) return false;
        }
    }
    return true;
}

HttpResponse serve_static_asset(const WebServerOptions& opts, std::string_view req_path) {
    const std::string decoded = url_decode_path(req_path);
    const std::string norm =
        (decoded == "/" || decoded.empty()) ? "/index.html" : decoded;
    if (!is_safe_static_subpath(norm)) {
        return HttpResponse::error_json(400, "Bad Request", "INVALID_PATH", "Invalid asset path");
    }
    if (!opts.static_root_override.empty()) {
        if (auto disk_resp = try_serve_override_file(opts.static_root_override, norm)) {
            return std::move(*disk_resp);
        }
    }
    if (auto asset = find_embedded_web_asset(norm)) {
        return HttpResponse::bytes(200, "OK", std::string(asset->content_type), asset->data,
                                   "no-cache");
    }
    return HttpResponse::error_json(404, "Not Found", "NOT_FOUND", "Static asset not found");
}

bool send_http_response(std::intptr_t fd,
                        const HttpResponse& resp,
                        bool keep_alive,
                        bool head_only) noexcept {
    std::string head_str;
    head_str.reserve(256);
    head_str.append("HTTP/1.1 ")
        .append(std::to_string(resp.status))
        .push_back(' ');
    head_str.append(resp.status_text)
        .append("\r\nContent-Type: ")
        .append(resp.content_type)
        .append("\r\nContent-Length: ")
        .append(std::to_string(resp.body.size()))
        .append("\r\nX-Content-Type-Options: nosniff\r\nConnection: ")
        .append(keep_alive ? "keep-alive\r\n" : "close\r\n");
    for (const auto& [k, v] : resp.extra_headers) {
        head_str.append(k).append(": ").append(v).append("\r\n");
    }
    head_str.append("\r\n");

    if (!scpi::detail::send_exact_bytes(fd, head_str.data(), head_str.size())) {
        return false;
    }
    if (!head_only && !resp.body.empty()) {
        if (!scpi::detail::send_exact_bytes(fd, resp.body.data(), resp.body.size())) {
            return false;
        }
    }
    return true;
}

} // namespace astrolabe::web::detail
