#include <astrolabe/scpi/managed_tcp_listener.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
using SocketLen = int;
using NativeSocket = SOCKET;
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
using SocketLen = socklen_t;
using NativeSocket = int;
#endif

namespace astrolabe::scpi::detail {

namespace {

void set_socket_nonblocking(std::intptr_t fd) noexcept {
    if (fd < 0) return;
#ifdef _WIN32
    u_long nonblock = 1;
    ioctlsocket(static_cast<SOCKET>(fd), FIONBIO, &nonblock);
#else
    const int flags = ::fcntl(static_cast<int>(fd), F_GETFL, 0);
    if (flags >= 0) {
        (void)::fcntl(static_cast<int>(fd), F_SETFL, flags | O_NONBLOCK);
    }
#endif
}

} // namespace

ManagedTcpListener::ManagedTcpListener(std::string bind_address,
                                       std::uint16_t port,
                                       std::size_t max_clients)
    : bind_address_(std::move(bind_address)),
      requested_port_(port),
      max_clients_(std::max<std::size_t>(1, max_clients)) {
    ensure_winsock();
}

ManagedTcpListener::~ManagedTcpListener() {
    stop();
}

Result<void> ManagedTcpListener::bind_and_listen_socket() {
#ifdef _WIN32
    const SOCKET fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd == INVALID_SOCKET) {
        return make_error(ErrorCode::InternalError, "Failed to create TCP socket");
    }
    listen_fd_ = static_cast<std::intptr_t>(fd);
    int opt = 1;
    // Use SO_EXCLUSIVEADDRUSE on Windows so no other local process can hijack the bound port.
    setsockopt(fd, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&opt),
               sizeof(opt));
#else
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return make_error(ErrorCode::InternalError, "Failed to create TCP socket");
    }
    listen_fd_ = fd;
    set_socket_cloexec(listen_fd_);
    int opt = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(requested_port_);
    if (bind_address_.empty() || bind_address_ == "0.0.0.0") {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (inet_pton(AF_INET, bind_address_.c_str(), &addr.sin_addr) != 1) {
        close_socket_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InvalidArgument, "Invalid bind IPv4 address: " + bind_address_);
    }

    if (::bind(static_cast<NativeSocket>(listen_fd_), reinterpret_cast<sockaddr*>(&addr),
               sizeof(addr)) != 0) {
        close_socket_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InternalError,
                          "Failed to bind TCP port " + std::to_string(requested_port_));
    }

    sockaddr_in bound{};
    SocketLen bound_len = sizeof(bound);
    if (::getsockname(static_cast<NativeSocket>(listen_fd_), reinterpret_cast<sockaddr*>(&bound),
                      &bound_len) == 0) {
        actual_port_.store(ntohs(bound.sin_port), std::memory_order_release);
    } else {
        actual_port_.store(requested_port_, std::memory_order_release);
    }

    if (::listen(static_cast<NativeSocket>(listen_fd_), 32) != 0) {
        actual_port_.store(0, std::memory_order_release);
        close_socket_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InternalError, "Failed to listen on TCP socket");
    }
    set_socket_nonblocking(listen_fd_);
    return {};
}

Result<void> ManagedTcpListener::start(ClientHandler handler) {
    if (running_.load(std::memory_order_acquire)) {
        return {};
    }
    handler_ = std::move(handler);
    if (auto bind_res = bind_and_listen_socket(); !bind_res) {
        return bind_res;
    }

    running_.store(true, std::memory_order_release);
    const std::intptr_t lfd = listen_fd_;
    try {
        accept_thread_ = std::thread([this, lfd]() { accept_loop(lfd); });
    } catch (...) {
        running_.store(false, std::memory_order_release);
        actual_port_.store(0, std::memory_order_release);
        close_socket_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InternalError, "Failed to start TCP accept thread");
    }
    return {};
}

void ManagedTcpListener::send_loopback_wakeup() const noexcept {
    const std::uint16_t port = actual_port_.load(std::memory_order_acquire);
    if (port == 0) return;
#ifdef _WIN32
    const SOCKET raw_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (raw_fd == INVALID_SOCKET) return;
    const auto wake_fd = static_cast<std::intptr_t>(raw_fd);
#else
    const int raw_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (raw_fd < 0) return;
    const std::intptr_t wake_fd = raw_fd;
    set_socket_cloexec(wake_fd);
#endif
    set_socket_nonblocking(wake_fd);
    sockaddr_in wake_addr{};
    wake_addr.sin_family = AF_INET;
    wake_addr.sin_port = htons(port);
    const char* target_ip =
        (bind_address_.empty() || bind_address_ == "0.0.0.0") ? "127.0.0.1" : bind_address_.c_str();
    if (inet_pton(AF_INET, target_ip, &wake_addr.sin_addr) == 1) {
        (void)::connect(static_cast<NativeSocket>(wake_fd), reinterpret_cast<sockaddr*>(&wake_addr),
                        sizeof(wake_addr));
    }
    close_socket_fd(wake_fd);
}

std::vector<std::shared_ptr<ManagedTcpListener::ClientSession>>
ManagedTcpListener::detach_finished_locked() {
    std::vector<std::shared_ptr<ClientSession>> finished;
    auto it = sessions_.begin();
    while (it != sessions_.end()) {
        if ((*it)->finished.load(std::memory_order_acquire)) {
            finished.push_back(std::move(*it));
            it = sessions_.erase(it);
        } else {
            ++it;
        }
    }
    return finished;
}

void ManagedTcpListener::reap_finished_sessions() {
    std::vector<std::shared_ptr<ClientSession>> reaped;
    {
        std::lock_guard<std::mutex> lock(sessions_mu_);
        reaped = detach_finished_locked();
    }
    join_sessions(reaped);
}

void ManagedTcpListener::join_sessions(
    std::vector<std::shared_ptr<ClientSession>>& sessions) noexcept {
    for (auto& sess : sessions) {
        if (sess && sess->worker.joinable()) {
            sess->worker.join();
        }
    }
}

void ManagedTcpListener::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }

    send_loopback_wakeup();
    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }
    close_socket_fd(listen_fd_);
    listen_fd_ = -1;
    actual_port_.store(0, std::memory_order_release);

    std::vector<std::shared_ptr<ClientSession>> active;
    {
        std::lock_guard<std::mutex> lock(sessions_mu_);
        active.swap(sessions_);
    }
    for (auto& sess : active) {
        std::lock_guard<std::mutex> fd_lock(sess->fd_mu);
        if (sess->fd >= 0) {
            shutdown_socket_fd(sess->fd);
        }
    }
    for (auto& sess : active) {
        if (sess->worker.joinable()) {
            sess->worker.join();
        }
        std::intptr_t leftover = -1;
        {
            std::lock_guard<std::mutex> fd_lock(sess->fd_mu);
            leftover = sess->fd;
            sess->fd = -1;
        }
        close_socket_fd(leftover);
    }
}

std::intptr_t ManagedTcpListener::accept_next_client(std::intptr_t listen_fd) noexcept {
    sockaddr_in cli{};
    SocketLen clen = sizeof(cli);
#ifdef _WIN32
    const SOCKET cfd =
        accept(static_cast<SOCKET>(listen_fd), reinterpret_cast<sockaddr*>(&cli), &clen);
    if (cfd == INVALID_SOCKET) {
        if (running_.load(std::memory_order_acquire) && WSAGetLastError() == WSAEMFILE) {
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        return -1;
    }
    return static_cast<std::intptr_t>(cfd);
#else
    const int cfd = ::accept(static_cast<int>(listen_fd), reinterpret_cast<sockaddr*>(&cli), &clen);
    if (cfd < 0) {
        if (running_.load(std::memory_order_acquire) && (errno == EMFILE || errno == ENFILE)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        return -1;
    }
    return cfd;
#endif
}

bool ManagedTcpListener::try_spawn_session(std::intptr_t client_fd) {
    std::vector<std::shared_ptr<ClientSession>> reaped;
    bool spawned = false;
    {
        std::lock_guard<std::mutex> lock(sessions_mu_);
        reaped = detach_finished_locked();
        if (running_.load(std::memory_order_acquire) && sessions_.size() < max_clients_) {
            try {
                sessions_.reserve(sessions_.size() + 1);
                auto sess = std::make_shared<ClientSession>();
                sess->fd = client_fd;
                sess->worker = std::thread([this, sess, client_fd]() {
                    try {
                        if (handler_) {
                            handler_(client_fd, running_);
                        }
                    } catch (...) {
                    }
                    std::intptr_t to_close = -1;
                    {
                        std::lock_guard<std::mutex> fd_lock(sess->fd_mu);
                        to_close = sess->fd;
                        sess->fd = -1;
                    }
                    close_socket_fd(to_close);
                    sess->finished.store(true, std::memory_order_release);
                });
                sessions_.push_back(std::move(sess));
                spawned = true;
            } catch (...) {
                spawned = false;
            }
        }
    }
    join_sessions(reaped);
    return spawned;
}

void ManagedTcpListener::accept_loop(std::intptr_t listen_fd) {
    while (running_.load(std::memory_order_acquire)) {
        const PollStatus st = poll_fd_readable(listen_fd, 250);
        if (st == PollStatus::Timeout) {
            reap_finished_sessions();
            continue;
        }
        if (st == PollStatus::Error || !running_.load(std::memory_order_acquire)) break;

        const std::intptr_t client_fd = accept_next_client(listen_fd);
        if (client_fd < 0) {
            if (!running_.load(std::memory_order_acquire)) break;
            continue;
        }
        configure_accepted_socket(client_fd);
        if (!try_spawn_session(client_fd)) {
            close_socket_fd(client_fd);
        }
    }
}

} // namespace astrolabe::scpi::detail
