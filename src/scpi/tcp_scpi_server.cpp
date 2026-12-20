#include "scpi_internal.hpp"

#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>
#include <astrolabe/scpi/visa_transport.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

namespace astrolabe::scpi {

namespace {

constexpr std::size_t kMaxTcpLineBytes = 1024 * 1024;
constexpr std::size_t kShrinkThresholdBytes = 65536;
constexpr auto kMaxPartialLineDuration = std::chrono::seconds(15);

[[nodiscard]] bool line_contains_query(std::string_view line) {
    for (const auto& cmd : ScpiParser::parse_line(line)) {
        if (cmd.is_query) return true;
    }
    return false;
}

void compact_rx_buffer(std::string& rx_buf, std::size_t rx_pos) {
    if (rx_pos == 0) return;
    if (rx_pos >= rx_buf.size()) {
        rx_buf.clear();
        if (rx_buf.capacity() > kShrinkThresholdBytes) {
            rx_buf.shrink_to_fit();
        }
        return;
    }
    rx_buf.erase(0, rx_pos);
}

bool process_ready_tcp_lines(ScpiRouter& router,
                             const std::string& bound_inst_id,
                             std::intptr_t client_fd,
                             std::string& rx_buf,
                             bool& processed_any_out,
                             bool& fatal_out) {
    processed_any_out = false;
    fatal_out = false;
    std::size_t rx_pos = 0;

    while (rx_pos < rx_buf.size()) {
        const std::string_view unread(rx_buf.data() + rx_pos, rx_buf.size() - rx_pos);
        const auto frame =
            detail::scan_next_scpi_line(unread, kMaxTcpLineBytes, /*eof_reached=*/false);
        if (frame.status == detail::StreamFrameStatus::Overflow) {
            fatal_out = true;
            return false;
        }
        if (frame.status == detail::StreamFrameStatus::Incomplete) {
            break;
        }

        processed_any_out = true;
        const std::string_view raw_line = unread.substr(0, frame.line_len_bytes);
        const std::string_view trimmed =
            detail::trim_view_protecting_tail(raw_line, frame.protected_tail_end);
        rx_pos += frame.consume_bytes;
        if (trimmed.empty()) {
            continue;
        }

        auto resp = router.execute_line(trimmed, bound_inst_id);
        if (!resp && !bound_inst_id.empty() && bound_inst_id != "GLOBAL" &&
            !router.has_inst(bound_inst_id) && line_contains_query(trimmed)) {
            resp = "ERROR";
        }
        if (resp) {
            resp->push_back('\n');
            if (!detail::send_exact_bytes(client_fd, resp->data(), resp->size())) {
                fatal_out = true;
                return false;
            }
        }
    }
    compact_rx_buffer(rx_buf, rx_pos);
    return true;
}

} // namespace

TcpScpiServer::TcpScpiServer(ScpiRouter& router,
                             std::string bind_address,
                             std::uint16_t port,
                             std::string bound_inst_id)
    : router_(router),
      bound_inst_id_(std::move(bound_inst_id)),
      listener_(std::make_unique<detail::ManagedTcpListener>(std::move(bind_address), port, 32)) {}

TcpScpiServer::~TcpScpiServer() {
    stop();
}

std::uint16_t TcpScpiServer::bound_port() const noexcept {
    return listener_ ? listener_->bound_port() : 0;
}

void TcpScpiServer::set_idle_timeout_ms(int timeout_ms) noexcept {
    idle_timeout_ms_.store(std::max(100, timeout_ms), std::memory_order_release);
}

Result<void> TcpScpiServer::start() {
    return listener_->start([this](std::intptr_t client_fd, const std::atomic<bool>& running) {
        std::string rx_buf;
        char chunk[4096];
        bool partial_line_active = false;
        std::chrono::steady_clock::time_point partial_line_deadline{};
        auto last_activity = std::chrono::steady_clock::now();

        while (running.load(std::memory_order_acquire)) {
            const auto now = std::chrono::steady_clock::now();
            const auto idle_limit = std::chrono::milliseconds(
                std::max(100, idle_timeout_ms_.load(std::memory_order_acquire)));
            if (now - last_activity >= idle_limit) break;

            int timeout_ms = static_cast<int>(std::clamp<long long>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    (last_activity + idle_limit) - now)
                    .count(),
                1, 5000));
            if (partial_line_active) {
                if (now >= partial_line_deadline) break;
                const auto rem_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(partial_line_deadline - now)
                        .count();
                timeout_ms = std::min(timeout_ms, static_cast<int>(std::clamp<long long>(rem_ms, 1, 5000)));
            }

            const long n =
                detail::recv_some_bytes_timeout(client_fd, chunk, sizeof(chunk), timeout_ms);
            if (n == detail::kRecvTimeout) {
                const auto after = std::chrono::steady_clock::now();
                if ((partial_line_active && after >= partial_line_deadline) ||
                    (after - last_activity >= idle_limit)) {
                    break;
                }
                continue;
            }
            if (n <= 0) break;

            last_activity = std::chrono::steady_clock::now();
            if (!partial_line_active) {
                partial_line_active = true;
                partial_line_deadline = last_activity + kMaxPartialLineDuration;
            }
            rx_buf.append(chunk, static_cast<std::size_t>(n));

            bool processed_any = false;
            bool fatal = false;
            if (!process_ready_tcp_lines(router_, bound_inst_id_, client_fd, rx_buf, processed_any,
                                         fatal) ||
                fatal || rx_buf.size() > kMaxTcpLineBytes) {
                break;
            }

            if (rx_buf.empty()) {
                partial_line_active = false;
            } else if (processed_any) {
                partial_line_deadline = std::chrono::steady_clock::now() + kMaxPartialLineDuration;
            } else if (std::chrono::steady_clock::now() >= partial_line_deadline) {
                break;
            }
        }
    });
}

void TcpScpiServer::stop() {
    if (listener_) {
        listener_->stop();
    }
}

} // namespace astrolabe::scpi
