#include "json_codec.hpp"
#include "web_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/web/web_server.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>

namespace astrolabe::web {

namespace detail {

namespace {

constexpr std::size_t kMaxHeaderBytes = 32768;
constexpr std::size_t kMaxBodyBytes = 2 * 1024 * 1024;

void handle_sse_stream(std::intptr_t client_fd,
                       scpi::ScpiRouter& router,
                       const std::atomic<bool>& running,
                       const std::atomic<bool>& stopping) {
    const std::string hdr =
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/event-stream; charset=utf-8\r\n"
        "Cache-Control: no-cache\r\n"
        "Connection: keep-alive\r\n"
        "X-Accel-Buffering: no\r\n\r\n";
    if (!scpi::detail::send_exact_bytes(client_fd, hdr.data(), hdr.size())) {
        return;
    }

    std::uint64_t last_seq = router.event_seq();
    {
        JsonWriter jw;
        jw.begin_object();
        jw.field_uint("seq", last_seq);
        jw.field_string("kind", "connected");
        jw.field_string("inst_id", "GLOBAL");
        jw.field_string("standard", "");
        jw.end_object();
        const std::string msg = "event: update\ndata: " + jw.take() + "\n\n";
        if (!scpi::detail::send_exact_bytes(client_fd, msg.data(), msg.size())) {
            return;
        }
    }

    while (running.load(std::memory_order_acquire) && !stopping.load(std::memory_order_acquire)) {
        scpi::RouterChangeEvent ev;
        if (router.wait_for_event(last_seq, std::chrono::seconds(10), running, ev, &stopping)) {
            if (stopping.load(std::memory_order_acquire)) break;
            last_seq = ev.seq;
            JsonWriter jw;
            jw.begin_object();
            jw.field_uint("seq", ev.seq);
            jw.field_string("kind", ev.kind);
            jw.field_string("inst_id", ev.inst_id);
            jw.field_string("standard", ev.standard);
            jw.end_object();
            const std::string msg = "event: update\ndata: " + jw.take() + "\n\n";
            if (!scpi::detail::send_exact_bytes(client_fd, msg.data(), msg.size())) {
                break;
            }
        } else {
            if (!running.load(std::memory_order_acquire) ||
                stopping.load(std::memory_order_acquire)) {
                break;
            }
            const std::string ping = ": keepalive\n\n";
            if (!scpi::detail::send_exact_bytes(client_fd, ping.data(), ping.size())) {
                break;
            }
        }
    }
}

} // namespace

} // namespace detail

struct WebServer::Impl {
    Impl(scpi::ScpiRouter& router, WebServerOptions opts)
        : router_(router),
          opts_(std::move(opts)),
          listener_(opts_.bind_address, opts_.port, std::max<std::size_t>(8, opts_.max_clients)) {}

    ~Impl() { stop(); }

    Result<void> start() {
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

    void handle_client(std::intptr_t fd, const std::atomic<bool>& running) {
        std::string rx_buf;
        rx_buf.reserve(4096);
        char chunk[4096];

        while (running.load(std::memory_order_acquire) &&
               !stopping_.load(std::memory_order_acquire)) {
            const auto req_deadline =
                std::chrono::steady_clock::now() + std::chrono::seconds(15);
            auto rem_timeout_ms = [&]() -> int {
                const auto rem = std::chrono::duration_cast<std::chrono::milliseconds>(
                                     req_deadline - std::chrono::steady_clock::now())
                                     .count();
                return (rem > 0) ? static_cast<int>(rem) : 0;
            };

            std::size_t hdr_end = rx_buf.find("\r\n\r\n");
            while (hdr_end == std::string::npos) {
                if (rx_buf.size() >= detail::kMaxHeaderBytes) {
                    const auto err = detail::HttpResponse::error_json(
                        431, "Request Header Fields Too Large", "HEADER_TOO_LARGE",
                        "HTTP header exceeded limit");
                    (void)detail::send_http_response(fd, err, false, false);
                    return;
                }
                const int tmo = rem_timeout_ms();
                if (tmo <= 0) return;
                const long n = scpi::detail::recv_some_bytes_timeout(fd, chunk, sizeof(chunk), tmo);
                if (n <= 0 || !running.load(std::memory_order_acquire) ||
                    stopping_.load(std::memory_order_acquire)) {
                    return;
                }
                rx_buf.append(chunk, static_cast<std::size_t>(n));
                hdr_end = rx_buf.find("\r\n\r\n");
            }

            detail::HttpRequest req;
            bool duplicate_cl = false;
            if (!detail::parse_request_head(std::string_view(rx_buf).substr(0, hdr_end + 2), req,
                                            duplicate_cl) ||
                duplicate_cl) {
                const auto err = detail::HttpResponse::error_json(
                    400, "Bad Request", "MALFORMED_HTTP", "Malformed HTTP request header");
                (void)detail::send_http_response(fd, err, false, false);
                return;
            }
            if (req.http_version == "HTTP/1.1") {
                const auto h = req.header("host");
                if (!h || detail::extract_host_without_port(*h).empty()) {
                    const auto err = detail::HttpResponse::error_json(
                        400, "Bad Request", "MISSING_OR_INVALID_HOST",
                        "HTTP/1.1 requires a valid Host header");
                    (void)detail::send_http_response(fd, err, false, false);
                    return;
                }
            }
            if (req.header("transfer-encoding")) {
                const auto err = detail::HttpResponse::error_json(
                    501, "Not Implemented", "UNSUPPORTED_ENCODING",
                    "Chunked Transfer-Encoding is not supported");
                (void)detail::send_http_response(fd, err, false, false);
                return;
            }

            std::size_t content_len = 0;
            if (auto cl = req.header("content-length")) {
                const std::string cl_trim = trim(*cl);
                if (!detail::is_strict_decimal_digits(cl_trim)) {
                    const auto err = detail::HttpResponse::error_json(
                        400, "Bad Request", "INVALID_CONTENT_LENGTH",
                        "Content-Length must be a non-negative integer");
                    (void)detail::send_http_response(fd, err, false, false);
                    return;
                }
                auto parsed = parse_size(cl_trim);
                if (!parsed || *parsed > detail::kMaxBodyBytes) {
                    const auto err = detail::HttpResponse::error_json(
                        413, "Payload Too Large", "PAYLOAD_TOO_LARGE",
                        "Content-Length exceeds limit");
                    (void)detail::send_http_response(fd, err, false, false);
                    return;
                }
                content_len = *parsed;
            }

            const std::size_t body_start = hdr_end + 4;
            while (rx_buf.size() < body_start + content_len) {
                const int tmo = rem_timeout_ms();
                if (tmo <= 0) return;
                const long n = scpi::detail::recv_some_bytes_timeout(fd, chunk, sizeof(chunk), tmo);
                if (n <= 0 || !running.load(std::memory_order_acquire) ||
                    stopping_.load(std::memory_order_acquire)) {
                    return;
                }
                rx_buf.append(chunk, static_cast<std::size_t>(n));
            }
            req.body = rx_buf.substr(body_start, content_len);
            rx_buf.erase(0, body_start + content_len);

            if (auto orig = req.header("origin")) {
                if (!trim(*orig).empty() && !req.header("host")) {
                    const auto err = detail::HttpResponse::error_json(
                        400, "Bad Request", "MISSING_HOST_HEADER",
                        "Requests carrying Origin header must also supply Host header");
                    (void)detail::send_http_response(fd, err, false, false);
                    return;
                }
            }
            if (!detail::is_allowed_host_and_origin(opts_, req)) {
                const auto err = detail::HttpResponse::error_json(
                    403, "Forbidden", "ORIGIN_OR_HOST_REJECTED",
                    "Cross-origin or unrecognized Host header rejected");
                (void)detail::send_http_response(fd, err, false, false);
                return;
            }

            // SSE Event Stream (long-lived streaming response; cap to half of client pool)
            if (req.method == "GET" && req.path == "/api/v1/events") {
                const std::size_t max_sse = std::max<std::size_t>(4, opts_.max_clients / 2);
                const std::size_t cur_sse = active_sse_.fetch_add(1, std::memory_order_acq_rel);
                struct SseSlotGuard {
                    std::atomic<std::size_t>& cnt;
                    ~SseSlotGuard() { cnt.fetch_sub(1, std::memory_order_acq_rel); }
                } sse_guard{active_sse_};
                if (cur_sse >= max_sse) {
                    const auto busy = detail::HttpResponse::error_json(
                        503, "Service Unavailable", "TOO_MANY_SSE_CLIENTS",
                        "Maximum concurrent SSE stream limit reached");
                    (void)detail::send_http_response(fd, busy, false, false);
                    return;
                }
                detail::handle_sse_stream(fd, router_, running, stopping_);
                return;
            }

            const bool head_only = (req.method == "HEAD");
            if (head_only) {
                req.method = "GET";
            }

            detail::HttpResponse resp;
            if (req.path.rfind("/api/", 0) == 0) {
                resp = detail::handle_api_request(router_, opts_, listener_.bound_port(), req);
            } else if (req.method == "GET") {
                resp = detail::serve_static_asset(opts_, req.path);
            } else {
                resp = detail::HttpResponse::error_json(405, "Method Not Allowed", "METHOD_NOT_ALLOWED",
                                                        "Method not allowed");
            }

            bool keep_alive = (req.http_version != "HTTP/1.0");
            if (auto conn = req.header("connection")) {
                const std::string cu = to_upper(*conn);
                if (cu.find("CLOSE") != std::string::npos) {
                    keep_alive = false;
                } else if (cu.find("KEEP-ALIVE") != std::string::npos) {
                    keep_alive = true;
                }
            }
            if (!detail::send_http_response(fd, resp, keep_alive, head_only)) {
                return;
            }
            if (!keep_alive) {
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
