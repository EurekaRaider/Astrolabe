#include <astrolabe/scpi/managed_tcp_listener.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <limits>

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
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
using SocketLen = socklen_t;
using NativeSocket = int;
#endif

namespace astrolabe::scpi::detail {

namespace {

#ifdef _WIN32
struct WinsockInitSingleton {
    WinsockInitSingleton() {
        WSADATA wsa{};
        WSAStartup(MAKEWORD(2, 2), &wsa);
    }
    ~WinsockInitSingleton() { WSACleanup(); }
};

void ensure_winsock() {
    static WinsockInitSingleton s_wsa;
    (void)s_wsa;
}
#else
void ensure_winsock() noexcept {}
#endif

enum class PollStatus : std::uint8_t {
    Ready,
    Timeout,
    Error,
};

// Wait up to timeout_ms for fd readability, retrying EINTR against an overall deadline
// and distinguishing invalid/closed FDs (POLLNVAL) from ordinary timeouts.
PollStatus poll_fd_readable(std::intptr_t fd, int timeout_ms) noexcept {
    if (fd < 0) return PollStatus::Error;
    const int clamped_ms = std::max(0, timeout_ms);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(clamped_ms);

    while (true) {
        const auto now = std::chrono::steady_clock::now();
        int rem_ms = 0;
        if (now < deadline) {
            const auto rem =
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
            rem_ms = static_cast<int>(
                std::min<long long>(rem, static_cast<long long>(std::numeric_limits<int>::max())));
        }
#ifdef _WIN32
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(static_cast<SOCKET>(fd), &rfds);
        timeval tv{};
        tv.tv_sec = rem_ms / 1000;
        tv.tv_usec = (rem_ms % 1000) * 1000;
        const int rc = select(0, &rfds, nullptr, nullptr, &tv);
        if (rc > 0) return PollStatus::Ready;
        if (rc == 0) return PollStatus::Timeout;
        return PollStatus::Error;
#else
        pollfd pfd{};
        pfd.fd = static_cast<int>(fd);
        pfd.events = POLLIN;
        const int rc = ::poll(&pfd, 1, rem_ms);
        if (rc == 0) return PollStatus::Timeout;
        if (rc < 0) {
            if (errno == EINTR) {
                if (std::chrono::steady_clock::now() >= deadline) {
                    return PollStatus::Timeout;
                }
                continue;
            }
            return PollStatus::Error;
        }
        if ((pfd.revents & POLLNVAL) != 0) return PollStatus::Error;
        if ((pfd.revents & (POLLIN | POLLERR | POLLHUP)) != 0) return PollStatus::Ready;
        return PollStatus::Error;
#endif
    }
}

void configure_accepted_socket(std::intptr_t client_fd) noexcept {
    int one = 1;
#ifdef _WIN32
    DWORD snd_ms = 10000;
    setsockopt(static_cast<NativeSocket>(client_fd), IPPROTO_TCP, TCP_NODELAY,
               reinterpret_cast<const char*>(&one), sizeof(one));
    setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_KEEPALIVE,
               reinterpret_cast<const char*>(&one), sizeof(one));
    setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_SNDTIMEO,
               reinterpret_cast<const char*>(&snd_ms), sizeof(snd_ms));
#else
    timeval snd_tv{};
    snd_tv.tv_sec = 10;
    snd_tv.tv_usec = 0;
    ::setsockopt(static_cast<NativeSocket>(client_fd), IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    ::setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
    ::setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_SNDTIMEO, &snd_tv,
                 sizeof(snd_tv));
#ifdef SO_NOSIGPIPE
    // Prevent abrupt client disconnect from killing astrolabe-host via SIGPIPE on macOS/BSD!
    ::setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
#endif
}

} // namespace

void close_socket_fd(std::intptr_t fd) noexcept {
    if (fd < 0) return;
#ifdef _WIN32
    closesocket(static_cast<NativeSocket>(fd));
#else
    ::close(static_cast<NativeSocket>(fd));
#endif
}

void shutdown_socket_fd(std::intptr_t fd) noexcept {
    if (fd < 0) return;
#ifdef _WIN32
    shutdown(static_cast<NativeSocket>(fd), SD_BOTH);
#else
    ::shutdown(static_cast<NativeSocket>(fd), SHUT_RDWR);
#endif
}

long recv_some_bytes_timeout(std::intptr_t fd,
                             void* dst,
                             std::size_t max_len,
                             int timeout_ms) noexcept {
    if (fd < 0) return -1;
    const PollStatus status = poll_fd_readable(fd, timeout_ms);
    if (status == PollStatus::Timeout) return kRecvTimeout;
    if (status == PollStatus::Error) return -1;
#ifdef _WIN32
    const int n =
        recv(static_cast<NativeSocket>(fd), static_cast<char*>(dst), static_cast<int>(max_len), 0);
    return (n < 0) ? -1 : static_cast<long>(n);
#else
    while (true) {
        const ssize_t n = ::recv(static_cast<NativeSocket>(fd), dst, max_len, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return kRecvTimeout;
        return (n < 0) ? -1 : static_cast<long>(n);
    }
#endif
}

long recv_some_bytes(std::intptr_t fd, void* dst, std::size_t max_len) noexcept {
    return recv_some_bytes_timeout(fd, dst, max_len, 5000);
}

bool recv_exact_bytes_timeout(std::intptr_t fd,
                              void* dst,
                              std::size_t len,
                              int timeout_ms) noexcept {
    if (len == 0) return true;
    auto* ptr = static_cast<std::uint8_t*>(dst);
    std::size_t got = 0;
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(0, timeout_ms));
    while (got < len) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) return false;
        const auto rem =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        const int rem_ms = static_cast<int>(std::clamp<long long>(
            rem, 1, static_cast<long long>(std::numeric_limits<int>::max())));
        const long n = recv_some_bytes_timeout(fd, ptr + got, len - got, rem_ms);
        if (n <= 0) return false;
        got += static_cast<std::size_t>(n);
    }
    return true;
}

bool recv_exact_bytes(std::intptr_t fd, void* dst, std::size_t len) noexcept {
    return recv_exact_bytes_timeout(fd, dst, len, 15000);
}

bool send_exact_bytes(std::intptr_t fd, const void* src, std::size_t len) noexcept {
    if (fd < 0) return false;
    const auto* ptr = static_cast<const char*>(src);
    std::size_t sent = 0;
    while (sent < len) {
#ifdef _WIN32
        const int n = send(static_cast<SOCKET>(fd), ptr + sent, static_cast<int>(len - sent), 0);
#else
        int flags = 0;
#ifdef MSG_NOSIGNAL
        flags |= MSG_NOSIGNAL;
#endif
        const ssize_t n = ::send(static_cast<int>(fd), ptr + sent, len - sent, flags);
        if (n < 0 && errno == EINTR) continue;
#endif
        if (n <= 0) return false;
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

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

Result<void> ManagedTcpListener::start(ClientHandler handler) {
    if (running_.load(std::memory_order_acquire)) {
        return {};
    }
    handler_ = std::move(handler);

#ifdef _WIN32
    const SOCKET fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd == INVALID_SOCKET) {
        return make_error(ErrorCode::InternalError, "Failed to create TCP socket");
    }
    listen_fd_ = static_cast<std::intptr_t>(fd);
#else
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return make_error(ErrorCode::InternalError, "Failed to create TCP socket");
    }
    listen_fd_ = fd;
#endif

    int opt = 1;
#ifdef _WIN32
    setsockopt(static_cast<SOCKET>(listen_fd_), SOL_SOCKET, SO_REUSEADDR,
               reinterpret_cast<const char*>(&opt), sizeof(opt));
#else
    ::setsockopt(static_cast<int>(listen_fd_), SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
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
    SocketLen blen = sizeof(bound);
    if (::getsockname(static_cast<NativeSocket>(listen_fd_), reinterpret_cast<sockaddr*>(&bound),
                      &blen) == 0) {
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

    // Set non-blocking mode on listen_fd_ so spurious poll wakeups never stall accept().
#ifdef _WIN32
    u_long nonblock = 1;
    ioctlsocket(static_cast<SOCKET>(listen_fd_), FIONBIO, &nonblock);
#else
    const int lflags = ::fcntl(static_cast<int>(listen_fd_), F_GETFL, 0);
    if (lflags >= 0) {
        ::fcntl(static_cast<int>(listen_fd_), F_SETFL, lflags | O_NONBLOCK);
    }
#endif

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
    const SOCKET wfd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (wfd == INVALID_SOCKET) return;
    u_long nonblock = 1;
    ioctlsocket(wfd, FIONBIO, &nonblock);
#else
    const int wfd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (wfd < 0) return;
    const int flags = ::fcntl(wfd, F_GETFL, 0);
    if (flags >= 0) ::fcntl(wfd, F_SETFL, flags | O_NONBLOCK);
#endif
    sockaddr_in wake_addr{};
    wake_addr.sin_family = AF_INET;
    wake_addr.sin_port = htons(port);
    const char* target_ip =
        (bind_address_.empty() || bind_address_ == "0.0.0.0") ? "127.0.0.1" : bind_address_.c_str();
    if (inet_pton(AF_INET, target_ip, &wake_addr.sin_addr) == 1) {
        (void)::connect(static_cast<NativeSocket>(wfd), reinterpret_cast<sockaddr*>(&wake_addr),
                        sizeof(wake_addr));
    }
    close_socket_fd(static_cast<std::intptr_t>(wfd));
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

    // Wake accept_loop immediately on macOS/Linux/Windows without closing listen_fd_
    // while accept_loop is still using it (zero data race, zero FD-reuse hazard!).
    send_loopback_wakeup();
    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }
    close_socket_fd(listen_fd_);
    listen_fd_ = -1;
    actual_port_.store(0, std::memory_order_release);

    // Wake and join EVERY active client session before returning!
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

void ManagedTcpListener::accept_loop(std::intptr_t listen_fd) {
    while (running_.load(std::memory_order_acquire)) {
        const PollStatus st = poll_fd_readable(listen_fd, 25);
        if (st == PollStatus::Timeout) {
            continue;
        }
        if (st == PollStatus::Error) {
            if (!running_.load(std::memory_order_acquire)) break;
            break;
        }
        if (!running_.load(std::memory_order_acquire)) {
            break;
        }

        sockaddr_in cli{};
        SocketLen clen = sizeof(cli);
#ifdef _WIN32
        const SOCKET cfd =
            accept(static_cast<SOCKET>(listen_fd), reinterpret_cast<sockaddr*>(&cli), &clen);
        if (cfd == INVALID_SOCKET) {
            if (!running_.load(std::memory_order_acquire)) break;
            const int werr = WSAGetLastError();
            if (werr == WSAEMFILE) {
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            }
            continue;
        }
        const std::intptr_t client_fd = static_cast<std::intptr_t>(cfd);
#else
        const int cfd =
            ::accept(static_cast<int>(listen_fd), reinterpret_cast<sockaddr*>(&cli), &clen);
        if (cfd < 0) {
            if (!running_.load(std::memory_order_acquire)) break;
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
            if (errno == EMFILE || errno == ENFILE) {
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            }
            continue;
        }
        const std::intptr_t client_fd = cfd;
#endif
        configure_accepted_socket(client_fd);

        std::vector<std::shared_ptr<ClientSession>> reaped;
        bool spawned = false;
        {
            std::lock_guard<std::mutex> lock(sessions_mu_);
            reaped = detach_finished_locked();
            if (running_.load(std::memory_order_acquire) && sessions_.size() < max_clients_) {
                try {
                    // Reserve before thread creation so push_back cannot throw and terminate.
                    sessions_.reserve(sessions_.size() + 1);
                    auto sess = std::make_shared<ClientSession>();
                    sess->fd = client_fd;
                    sess->worker = std::thread([this, sess, client_fd]() {
                        if (handler_) {
                            handler_(client_fd, running_);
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
        // Join finished sessions outside sessions_mu_ to avoid blocking stop().
        join_sessions(reaped);
        if (!spawned) {
            close_socket_fd(client_fd);
        }
    }
}

} // namespace astrolabe::scpi::detail
