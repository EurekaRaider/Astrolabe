#include "json_codec.hpp"
#include "web_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/web/web_server.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

namespace astrolabe::web {

namespace detail {

namespace {

constexpr std::size_t kMaxHeaderBytes = 32768;
constexpr std::size_t kMaxBodyBytes = 2 * 1024 * 1024;

[[nodiscard]] bool send_sse_event_json(std::intptr_t client_fd,
                                       std::uint64_t seq,
                                       std::string_view kind,
                                       std::string_view inst_id,
                                       std::string_view standard) noexcept {
    JsonWriter jw;
    jw.begin_object();
    jw.field_uint("seq", seq);
    jw.field_string("kind", kind);
    jw.field_string("inst_id", inst_id);
    jw.field_string("standard", standard);
    jw.end_object();
    const std::string msg = "event: update\ndata: " + jw.take() + "\n\n";
    return scpi::detail::send_exact_bytes(client_fd, msg.data(), msg.size());
}

void handle_sse_stream(std::intptr_t client_fd,
                       scpi::ScpiRouter& router,
                       const std::atomic<bool>& running,
                       const std::atomic<bool>& stopping) {
    const std::string_view hdr =
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/event-stream; charset=utf-8\r\n"
        "Cache-Control: no-cache\r\n"
        "Connection: keep-alive\r\n"
        "X-Content-Type-Options: nosniff\r\n"
        "X-Accel-Buffering: no\r\n\r\n";
    if (!scpi::detail::send_exact_bytes(client_fd, hdr.data(), hdr.size())) return;

    std::uint64_t last_seq = router.event_seq();
    if (!send_sse_event_json(client_fd, last_seq, "connected", "GLOBAL", "")) return;

    constexpr auto kWaitSlice = std::chrono::milliseconds(250);
    constexpr auto kKeepalivePeriod = std::chrono::seconds(10);
    auto next_keepalive = std::chrono::steady_clock::now() + kKeepalivePeriod;
    while (running.load(std::memory_order_acquire) && !stopping.load(std::memory_order_acquire)) {
        scpi::RouterChangeEvent ev;
        if (router.wait_for_event(last_seq, kWaitSlice, running, ev, &stopping)) {
            if (stopping.load(std::memory_order_acquire)) break;
            last_seq = ev.seq;
            if (!send_sse_event_json(client_fd, ev.seq, ev.kind, ev.inst_id, ev.standard)) break;
            next_keepalive = std::chrono::steady_clock::now() + kKeepalivePeriod;
            continue;
        }
        if (!running.load(std::memory_order_acquire) || stopping.load(std::memory_order_acquire) ||
            scpi::detail::is_socket_peer_closed(client_fd)) {
            break;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_keepalive) {
            const std::string_view ping = ": keepalive\n\n";
            if (!scpi::detail::send_exact_bytes(client_fd, ping.data(), ping.size())) break;
            next_keepalive = now + kKeepalivePeriod;
        }
    }
}

[[nodiscard]] int remaining_deadline_ms(std::chrono::steady_clock::time_point deadline) noexcept {
    const auto rem_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            deadline - std::chrono::steady_clock::now())
                            .count();
    return (rem_ms > 0) ? static_cast<int>(rem_ms) : 0;
}

[[nodiscard]] bool read_http_header_block(std::intptr_t fd,
                                          std::string& rx_buf,
                                          std::chrono::steady_clock::time_point deadline,
                                          const std::atomic<bool>& running,
                                          const std::atomic<bool>& stopping,
                                          std::size_t& hdr_end_out) {
    char chunk[4096];
    std::size_t hdr_end = rx_buf.find("\r\n\r\n");
    while (hdr_end == std::string::npos) {
        if (rx_buf.size() >= kMaxHeaderBytes) {
            const auto err = HttpResponse::error_json(
                431, "Request Header Fields Too Large", "HEADER_TOO_LARGE",
                "HTTP header exceeded limit");
            (void)send_http_response(fd, err, false, false);
            return false;
        }
        const int rem_ms = remaining_deadline_ms(deadline);
        if (rem_ms <= 0 || !running.load(std::memory_order_acquire) ||
            stopping.load(std::memory_order_acquire)) {
            return false;
        }
        const long n = scpi::detail::recv_some_bytes_timeout(fd, chunk, sizeof(chunk),
                                                             std::min(rem_ms, 250));
        if (n == scpi::detail::kRecvTimeout) continue;
        if (n <= 0 || !running.load(std::memory_order_acquire) ||
            stopping.load(std::memory_order_acquire)) {
            return false;
        }
        const std::size_t scan_from = (rx_buf.size() > 3) ? (rx_buf.size() - 3) : 0;
        rx_buf.append(chunk, static_cast<std::size_t>(n));
        hdr_end = rx_buf.find("\r\n\r\n", scan_from);
    }
    if (hdr_end > kMaxHeaderBytes) {
        const auto err = HttpResponse::error_json(431, "Request Header Fields Too Large",
                                                  "HEADER_TOO_LARGE",
                                                  "HTTP header exceeded limit");
        (void)send_http_response(fd, err, false, false);
        return false;
    }
    hdr_end_out = hdr_end;
    return true;
}

[[nodiscard]] bool parse_and_validate_head(std::intptr_t fd,
                                           std::string_view raw_head,
                                           HttpRequest& req,
                                           std::size_t& content_len_bytes) {
    bool duplicate_critical = false;
    if (!parse_request_head(raw_head, req, duplicate_critical) || duplicate_critical) {
        const auto err = HttpResponse::error_json(400, "Bad Request", "MALFORMED_HTTP",
                                                  "Malformed HTTP request header");
        (void)send_http_response(fd, err, false, false);
        return false;
    }
    if (req.http_version == "HTTP/1.1") {
        const auto h = req.header("host");
        if (!h || extract_host_without_port(*h).empty()) {
            const auto err = HttpResponse::error_json(400, "Bad Request",
                                                      "MISSING_OR_INVALID_HOST",
                                                      "HTTP/1.1 requires a valid Host header");
            (void)send_http_response(fd, err, false, false);
            return false;
        }
    }
    if (req.header("transfer-encoding")) {
        const auto err = HttpResponse::error_json(501, "Not Implemented", "UNSUPPORTED_ENCODING",
                                                  "Chunked Transfer-Encoding is not supported");
        (void)send_http_response(fd, err, false, false);
        return false;
    }
    content_len_bytes = 0;
    if (auto cl = req.header("content-length")) {
        const std::string cl_trim = trim(*cl);
        if (!is_strict_decimal_digits(cl_trim)) {
            const auto err = HttpResponse::error_json(
                400, "Bad Request", "INVALID_CONTENT_LENGTH",
                "Content-Length must be a non-negative integer");
            (void)send_http_response(fd, err, false, false);
            return false;
        }
        auto parsed = parse_size(cl_trim);
        if (!parsed || *parsed > kMaxBodyBytes) {
            const auto err = HttpResponse::error_json(413, "Payload Too Large",
                                                      "PAYLOAD_TOO_LARGE",
                                                      "Content-Length exceeds limit");
            (void)send_http_response(fd, err, false, false);
            return false;
        }
        content_len_bytes = *parsed;
    }
    return true;
}

[[nodiscard]] bool read_http_body_bytes(std::intptr_t fd,
                                        std::string& rx_buf,
                                        std::size_t body_start_bytes,
                                        std::size_t content_len_bytes,
                                        std::chrono::steady_clock::time_point deadline,
                                        const std::atomic<bool>& running,
                                        const std::atomic<bool>& stopping,
                                        std::string& body_out) {
    char chunk[4096];
    while (rx_buf.size() < body_start_bytes + content_len_bytes) {
        const int rem_ms = remaining_deadline_ms(deadline);
        if (rem_ms <= 0 || !running.load(std::memory_order_acquire) ||
            stopping.load(std::memory_order_acquire)) {
            return false;
        }
        const long n = scpi::detail::recv_some_bytes_timeout(fd, chunk, sizeof(chunk),
                                                             std::min(rem_ms, 250));
        if (n == scpi::detail::kRecvTimeout) continue;
        if (n <= 0 || !running.load(std::memory_order_acquire) ||
            stopping.load(std::memory_order_acquire)) {
            return false;
        }
        rx_buf.append(chunk, static_cast<std::size_t>(n));
    }
    body_out = rx_buf.substr(body_start_bytes, content_len_bytes);
    rx_buf.erase(0, body_start_bytes + content_len_bytes);
    return true;
}

[[nodiscard]] bool verify_origin_and_host_policy(std::intptr_t fd,
                                                 const WebServerOptions& opts,
                                                 const HttpRequest& req) {
    if (auto orig = req.header("origin")) {
        if (!trim(*orig).empty() && !req.header("host")) {
            const auto err = HttpResponse::error_json(
                400, "Bad Request", "MISSING_HOST_HEADER",
                "Requests carrying Origin header must also supply Host header");
            (void)send_http_response(fd, err, false, false);
            return false;
        }
    }
    if (!is_allowed_host_and_origin(opts, req)) {
        const auto err = HttpResponse::error_json(
            403, "Forbidden", "ORIGIN_OR_HOST_REJECTED",
            "Cross-origin or unrecognized Host header rejected");
        (void)send_http_response(fd, err, false, false);
        return false;
    }
    return true;
}

[[nodiscard]] bool should_keep_connection_alive(const HttpRequest& req) {
    bool keep_alive = (req.http_version != "HTTP/1.0");
    if (auto conn = req.header("connection")) {
        const std::string cu = to_upper(*conn);
        if (cu.find("CLOSE") != std::string::npos) {
            keep_alive = false;
        } else if (cu.find("KEEP-ALIVE") != std::string::npos) {
            keep_alive = true;
        }
    }
    return keep_alive;
}

} // namespace

} // namespace detail

struct WebServer::Impl {
    Impl(scpi::ScpiRouter& router, WebServerOptions opts)
        : router_(router),
          opts_(std::move(opts)),
          listener_(opts_.bind_address, opts_.port, std::max<std::size_t>(8, opts_.max_clients)) {}

    ~Impl() { stop(); }

    [[nodiscard]] Result<void> start() {
        stopping_.store(false, std::memory_order_release);
        return listener_.start([this](std::intptr_t fd, const std::atomic<bool>& running) {
            handle_client(fd, running);
        });
    }

    void stop() {
        stopping_.store(true, std::memory_order_release);
        router_.wake_event_waiters();
        listener_.stop();
    }

    void serve_sse_endpoint(std::intptr_t fd, const std::atomic<bool>& running) {
        const std::size_t max_sse = std::max<std::size_t>(4, opts_.max_clients / 2);
        std::size_t cur_sse = active_sse_.load(std::memory_order_acquire);
        while (cur_sse < max_sse &&
               !active_sse_.compare_exchange_weak(cur_sse, cur_sse + 1, std::memory_order_acq_rel,
                                                  std::memory_order_acquire)) {}
        if (cur_sse >= max_sse) {
            const auto busy = detail::HttpResponse::error_json(
                503, "Service Unavailable", "TOO_MANY_SSE_CLIENTS",
                "Maximum concurrent SSE stream limit reached");
            (void)detail::send_http_response(fd, busy, false, false);
            return;
        }
        struct SseSlotGuard {
            std::atomic<std::size_t>& cnt;
            ~SseSlotGuard() { cnt.fetch_sub(1, std::memory_order_acq_rel); }
        } sse_guard{active_sse_};
        detail::handle_sse_stream(fd, router_, running, stopping_);
    }

    void handle_client(std::intptr_t fd, const std::atomic<bool>& running) {
        std::string rx_buf;
        rx_buf.reserve(4096);

        while (running.load(std::memory_order_acquire) &&
               !stopping_.load(std::memory_order_acquire)) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
            std::size_t hdr_end = 0;
            if (!detail::read_http_header_block(fd, rx_buf, deadline, running, stopping_,
                                                hdr_end)) {
                return;
            }

            detail::HttpRequest req;
            std::size_t content_len_bytes = 0;
            if (!detail::parse_and_validate_head(
                    fd, std::string_view(rx_buf).substr(0, hdr_end + 2), req,
                    content_len_bytes)) {
                return;
            }
            if (!detail::read_http_body_bytes(fd, rx_buf, hdr_end + 4, content_len_bytes, deadline,
                                              running, stopping_, req.body)) {
                return;
            }
            if (!detail::verify_origin_and_host_policy(fd, opts_, req)) {
                return;
            }

            if (req.method == "GET" && req.path == "/api/v1/events") {
                serve_sse_endpoint(fd, running);
                return;
            }

            const bool head_only = (req.method == "HEAD");
            if (head_only) req.method = "GET";

            detail::HttpResponse resp =
                (req.path.rfind("/api/", 0) == 0)
                    ? detail::handle_api_request(router_, opts_, listener_.bound_port(), req)
                    : (req.method == "GET"
                           ? detail::serve_static_asset(opts_, req.path)
                           : detail::HttpResponse::error_json(405, "Method Not Allowed",
                                                              "METHOD_NOT_ALLOWED",
                                                              "Method not allowed"));

            const bool keep_alive = detail::should_keep_connection_alive(req);
            if (!detail::send_http_response(fd, resp, keep_alive, head_only) || !keep_alive) {
                return;
            }
        }
    }

    scpi::ScpiRouter& router_;
    WebServerOptions opts_;
    // Release/acquire flag signaling SSE/HTTP worker loops to exit promptly on stop().
    std::atomic<bool> stopping_{false};
    // Acq/rel counter bounding concurrent long-lived SSE streams.
    std::atomic<std::size_t> active_sse_{0};
    scpi::detail::ManagedTcpListener listener_;
};

WebServer::WebServer(scpi::ScpiRouter& router, WebServerOptions options)
    : impl_(std::make_unique<Impl>(router, std::move(options))) {}

WebServer::~WebServer() = default;

Result<void> WebServer::start() {
    return impl_->start();
}

void WebServer::stop() {
    impl_->stop();
}

std::uint16_t WebServer::bound_port() const noexcept {
    return impl_->listener_.bound_port();
}

bool WebServer::is_running() const noexcept {
    return impl_->listener_.is_running();
}

} // namespace astrolabe::web
