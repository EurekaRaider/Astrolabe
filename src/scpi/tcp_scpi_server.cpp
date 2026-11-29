#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/scpi/visa_transport.hpp>

#include <algorithm>
#include <chrono>

namespace astrolabe::scpi {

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

Result<void> TcpScpiServer::start() {
    return listener_->start([this](std::intptr_t client_fd, const std::atomic<bool>& running) {
        std::string rx_buf;
        char chunk[4096];
        constexpr std::size_t kMaxLineBytes = 1024 * 1024;
        constexpr auto kMaxPartialLineDuration = std::chrono::seconds(15);
        bool partial_line_active = false;
        std::chrono::steady_clock::time_point partial_line_deadline{};

        while (running.load(std::memory_order_acquire)) {
            int timeout_ms = 5000;
            if (partial_line_active) {
                const auto now = std::chrono::steady_clock::now();
                if (now >= partial_line_deadline) {
                    break; // Drop Slowloris peer that fails to finish a line within 15s.
                }
                const auto rem_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(partial_line_deadline - now)
                        .count();
                timeout_ms = static_cast<int>(std::clamp<long long>(rem_ms, 1, 5000));
            }

            const long n = detail::recv_some_bytes_timeout(client_fd, chunk, sizeof(chunk), timeout_ms);
            if (n == detail::kRecvTimeout) {
                if (partial_line_active && std::chrono::steady_clock::now() >= partial_line_deadline) {
                    break;
                }
                continue; // Idle persistent VISA socket; keep session alive.
            }
            if (n <= 0) {
                break;
            }
            if (!partial_line_active) {
                partial_line_active = true;
                partial_line_deadline = std::chrono::steady_clock::now() + kMaxPartialLineDuration;
            }
            rx_buf.append(chunk, static_cast<std::size_t>(n));
            if (rx_buf.size() > kMaxLineBytes) {
                break;
            }

            std::size_t nl = std::string::npos;
            bool processed_any = false;
            while ((nl = rx_buf.find('\n')) != std::string::npos) {
                processed_any = true;
                std::string line = rx_buf.substr(0, nl);
                rx_buf.erase(0, nl + 1);
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }
                if (auto resp = router_.execute_line(line, bound_inst_id_)) {
                    resp->push_back('\n');
                    if (!detail::send_exact_bytes(client_fd, resp->data(), resp->size())) {
                        return;
                    }
                }
            }

            if (rx_buf.empty()) {
                partial_line_active = false;
            } else if (processed_any) {
                // Reset slow-line deadline when a fresh pipelined line starts after completed lines.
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
