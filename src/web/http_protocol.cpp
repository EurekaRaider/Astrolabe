#include "json_codec.hpp"
#include "web_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/web/web_server.hpp>

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>
#include <utility>

namespace astrolabe::web {

namespace detail {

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

std::string url_decode_impl(std::string_view in, bool plus_as_space) {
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

namespace {

constexpr std::uintmax_t kMaxStaticFileBytes = 16ULL * 1024ULL * 1024ULL;

bool is_http_token_char(unsigned char c) noexcept {
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) return true;
    switch (c) {
        case '!': case '#': case '$': case '%': case '&': case '\'': case '*':
        case '+': case '-': case '.': case '^': case '_': case '`': case '|': case '~':
            return true;
        default:
            return false;
    }
}

bool is_valid_header_name(std::string_view name) noexcept {
    if (name.empty()) return false;
    for (char c : name) {
        if (!is_http_token_char(static_cast<unsigned char>(c))) return false;
    }
    return true;
}

bool contains_ctl_or_crlf(std::string_view s) noexcept {
    for (char c : s) {
        const auto u = static_cast<unsigned char>(c);
        if (u == '\r' || u == '\n' || u == '\0') return true;
    }
    return false;
}

std::string to_lower_ascii(std::string_view s) {
    std::string out(s);
    for (char& c : out) {
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    return out;
}

void parse_query_string(std::string_view qs, std::map<std::string, std::string>& out) {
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

} // namespace

bool parse_request_head(std::string_view head, HttpRequest& req, bool& duplicate_critical) {
    duplicate_critical = false;
    const std::size_t line_end = head.find("\r\n");
    if (line_end == std::string_view::npos) return false;
    const std::string_view req_line = head.substr(0, line_end);
    if (contains_ctl_or_crlf(req_line)) return false;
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
    if (req.http_version != "HTTP/1.1" && req.http_version != "HTTP/1.0") {
        return false;
    }
    const std::size_t qpos = req.raw_target.find('?');
    if (qpos == std::string::npos) {
        req.path = req.raw_target;
    } else {
        req.path = req.raw_target.substr(0, qpos);
        parse_query_string(std::string_view(req.raw_target).substr(qpos + 1), req.query);
    }

    std::size_t pos = line_end + 2;
    while (pos < head.size()) {
        const std::size_t next = head.find("\r\n", pos);
        const std::string_view line =
            (next == std::string_view::npos) ? head.substr(pos) : head.substr(pos, next - pos);
        if (line.empty()) break;
        if (contains_ctl_or_crlf(line)) return false;
        const std::size_t colon = line.find(':');
        if (colon == std::string_view::npos) return false;
        const std::string_view raw_key = line.substr(0, colon);
        // RFC 7230 §3.2.4: reject whitespace before ':' (prevents request smuggling).
        if (!is_valid_header_name(raw_key)) return false;
        const std::string key = to_lower_ascii(raw_key);
        const std::string val = trim(line.substr(colon + 1));
        if ((key == "content-length" || key == "host" || key == "origin" ||
             key == "sec-fetch-site" || key == "x-astrolabe-control" ||
             key == "x-astrolabe-token") &&
            req.headers.contains(key)) {
            duplicate_critical = true;
        }
        req.headers[key] = val;
        if (next == std::string_view::npos) break;
        pos = next + 2;
    }
    return !req.method.empty() && !req.path.empty();
}

namespace {

std::string mime_for_path(std::string_view path) {
    if (path.ends_with(".html")) return "text/html; charset=utf-8";
    if (path.ends_with(".css")) return "text/css; charset=utf-8";
    if (path.ends_with(".js")) return "application/javascript; charset=utf-8";
    if (path.ends_with(".svg")) return "image/svg+xml";
    if (path.ends_with(".json")) return "application/json; charset=utf-8";
    if (path.ends_with(".png")) return "image/png";
    return "application/octet-stream";
}

bool is_safe_static_subpath(std::string_view p) noexcept {
    if (p.empty() || p[0] != '/') return false;
    if (p.size() > 1 && p[1] == '/') return false;
    if (p.find("..") != std::string_view::npos) return false;
    if (p.find('\\') != std::string_view::npos) return false;
    if (p.find('\0') != std::string_view::npos) return false;
    return true;
}

} // namespace

std::string extract_host_without_port(std::string_view raw_host) {
    std::string s = to_lower_ascii(trim(raw_host));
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
    const std::string bind_lc = to_lower_ascii(trim(opts.bind_address));
    const bool is_loopback_bind = (bind_lc == "127.0.0.1" || bind_lc == "localhost" ||
                                   bind_lc == "::1" || bind_lc == "[::1]");
    if (is_loopback_bind) {
        if (auto h = req.header("host")) {
            const std::string host_only = extract_host_without_port(*h);
            if (host_only != "127.0.0.1" && host_only != "localhost" && host_only != "[::1]") {
                return false;
            }
        }
    }
    const bool is_mutating =
        (req.method != "GET" && req.method != "HEAD" && req.method != "OPTIONS");
    if (is_mutating) {
        if (auto sfs = req.header("sec-fetch-site")) {
            if (to_lower_ascii(trim(*sfs)) == "cross-site") {
                return false;
            }
        }
        if (auto orig = req.header("origin")) {
            const std::string o = to_lower_ascii(trim(*orig));
            if (!o.empty()) {
                if (o == "null") return false;
                const auto scheme_pos = o.find("://");
                if (scheme_pos == std::string::npos) return false;
                std::string orig_host = o.substr(scheme_pos + 3);
                const auto slash = orig_host.find('/');
                if (slash != std::string::npos) orig_host.erase(slash);
                const auto h = req.header("host");
                if (!h || orig_host != to_lower_ascii(trim(*h))) return false;
            }
        }
    }
    return true;
}

HttpResponse serve_static_asset(const WebServerOptions& opts, std::string_view req_path) {
    const std::string norm = (req_path == "/" || req_path.empty()) ? "/index.html" : std::string(req_path);
    if (!is_safe_static_subpath(norm)) {
        return HttpResponse::error_json(400, "Bad Request", "INVALID_PATH", "Invalid asset path");
    }

    // Optional disk override for live UI iteration (--web-root <dir>)
    if (!opts.static_root_override.empty()) {
        std::error_code ec;
        const auto root = std::filesystem::weakly_canonical(opts.static_root_override, ec);
        if (!ec) {
            const auto candidate = std::filesystem::weakly_canonical(root / norm.substr(1), ec);
            if (!ec && std::filesystem::is_regular_file(candidate, ec)) {
                const auto rel = candidate.lexically_relative(root);
                const bool inside_root =
                    !rel.empty() && !rel.is_absolute() && *rel.begin() != "..";
                if (inside_root) {
                    const auto fsize = std::filesystem::file_size(candidate, ec);
                    if (ec) {
                        return HttpResponse::error_json(500, "Internal Server Error",
                                                        "STATIC_READ_ERROR",
                                                        "Failed to stat static asset");
                    }
                    if (fsize > kMaxStaticFileBytes) {
                        return HttpResponse::error_json(413, "Payload Too Large",
                                                        "STATIC_ASSET_TOO_LARGE",
                                                        "Static asset exceeds 16 MiB limit");
                    }
                    std::ifstream ifs(candidate, std::ios::binary);
                    if (ifs) {
                        std::vector<std::uint8_t> data(static_cast<std::size_t>(fsize));
                        if (fsize == 0 ||
                            ifs.read(reinterpret_cast<char*>(data.data()),
                                     static_cast<std::streamsize>(fsize))) {
                            return HttpResponse::bytes(200, "OK", mime_for_path(norm), data,
                                                       "no-cache");
                        }
                    }
                }
            }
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
    std::ostringstream hdr;
    hdr << "HTTP/1.1 " << resp.status << ' ' << resp.status_text << "\r\n"
        << "Content-Type: " << resp.content_type << "\r\n"
        << "Content-Length: " << resp.body.size() << "\r\n"
        << "X-Content-Type-Options: nosniff\r\n"
        << "Connection: " << (keep_alive ? "keep-alive" : "close") << "\r\n";
    for (const auto& [k, v] : resp.extra_headers) {
        hdr << k << ": " << v << "\r\n";
    }
    hdr << "\r\n";
    const std::string head_str = hdr.str();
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


} // namespace detail
} // namespace astrolabe::web
