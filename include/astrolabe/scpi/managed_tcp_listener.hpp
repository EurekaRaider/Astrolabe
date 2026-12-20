#pragma once

#include <astrolabe/core/types.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace astrolabe::scpi::detail {

enum class PollStatus : std::uint8_t {
    Ready,
    Timeout,
    Error,
};

constexpr long kRecvTimeout = -2;

void ensure_winsock() noexcept;
void set_socket_cloexec(std::intptr_t fd) noexcept;
void configure_accepted_socket(std::intptr_t client_fd) noexcept;
[[nodiscard]] PollStatus poll_fd_readable(std::intptr_t fd, int timeout_ms) noexcept;
[[nodiscard]] PollStatus poll_fd_writable(std::intptr_t fd, int timeout_ms) noexcept;
[[nodiscard]] bool is_socket_peer_closed(std::intptr_t fd) noexcept;

void close_socket_fd(std::intptr_t fd) noexcept;
void shutdown_socket_fd(std::intptr_t fd) noexcept;
void shutdown_socket_write(std::intptr_t fd) noexcept;
[[nodiscard]] bool send_exact_bytes(std::intptr_t fd,
                                    const void* src,
                                    std::size_t len_bytes) noexcept;
[[nodiscard]] bool recv_exact_bytes(std::intptr_t fd, void* dst, std::size_t len_bytes) noexcept;
[[nodiscard]] bool recv_exact_bytes_timeout(std::intptr_t fd,
                                            void* dst,
                                            std::size_t len_bytes,
                                            int timeout_ms) noexcept;
[[nodiscard]] long recv_some_bytes(std::intptr_t fd,
                                   void* dst,
                                   std::size_t max_len_bytes) noexcept;
// Returns >0 bytes read, 0 on clean peer EOF, kRecvTimeout (-2) on timeout, -1 on socket error.
[[nodiscard]] long recv_some_bytes_timeout(std::intptr_t fd,
                                           void* dst,
                                           std::size_t max_len_bytes,
                                           int timeout_ms) noexcept;

// Cross-platform managed TCP listener with bounded client session pool,
// SIGPIPE immunity, FD-reuse race protection, and deterministic wakeup/shutdown.
class ManagedTcpListener {
public:
    using ClientHandler = std::function<void(std::intptr_t client_fd, const std::atomic<bool>& running)>;

    ManagedTcpListener(std::string bind_address,
                       std::uint16_t port,
                       std::size_t max_clients = 16);
    ~ManagedTcpListener();

    ManagedTcpListener(const ManagedTcpListener&) = delete;
    ManagedTcpListener& operator=(const ManagedTcpListener&) = delete;

    [[nodiscard]] Result<void> start(ClientHandler handler);
    void stop();

    [[nodiscard]] std::uint16_t bound_port() const noexcept {
        return actual_port_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }

private:
    struct ClientSession {
        // Guards fd while worker and stop() coordinate shutdown/close.
        std::mutex fd_mu;
        std::intptr_t fd{-1};
        std::atomic<bool> finished{false};
        std::thread worker;
    };

    [[nodiscard]] Result<void> bind_and_listen_socket();
    [[nodiscard]] std::intptr_t accept_next_client(std::intptr_t listen_fd) noexcept;
    [[nodiscard]] bool try_spawn_session(std::intptr_t client_fd);
    void accept_loop(std::intptr_t listen_fd);
    [[nodiscard]] std::vector<std::shared_ptr<ClientSession>> detach_finished_locked();
    void reap_finished_sessions();
    static void join_sessions(std::vector<std::shared_ptr<ClientSession>>& sessions) noexcept;
    void send_loopback_wakeup() const noexcept;

    // Immutable after construction.
    std::string bind_address_;
    std::uint16_t requested_port_{0};
    std::size_t max_clients_{16};
    // Release/acquire atomics coordinating bound port and accept/worker loop shutdown.
    std::atomic<std::uint16_t> actual_port_{0};
    std::atomic<bool> running_{false};
    // Lifecycle owned exclusively by start()/stop() (accept_thread_ joins before close).
    std::intptr_t listen_fd_{-1};
    ClientHandler handler_;
    std::thread accept_thread_;

    // Guards sessions_ container (never held across blocking thread::join).
    std::mutex sessions_mu_;
    std::vector<std::shared_ptr<ClientSession>> sessions_;
};

} // namespace astrolabe::scpi::detail
