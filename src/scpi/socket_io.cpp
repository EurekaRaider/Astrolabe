#include <astrolabe/scpi/managed_tcp_listener.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
using NativeSocket = SOCKET;
#else
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
using NativeSocket = int;
#endif

namespace astrolabe::scpi::detail {

namespace {

int remaining_deadline_ms(std::chrono::steady_clock::time_point deadline) noexcept {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
        return 0;
    }
    const auto rem_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
    return static_cast<int>(
        std::min<long long>(rem_ms, static_cast<long long>(std::numeric_limits<int>::max())));
}

PollStatus poll_fd_direction(std::intptr_t fd, int timeout_ms, bool for_write) noexcept {
    if (fd < 0) return PollStatus::Error;
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(0, timeout_ms));

    while (true) {
        const int rem_ms = remaining_deadline_ms(deadline);
#ifdef _WIN32
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(static_cast<SOCKET>(fd), &fds);
        timeval tv{};
        tv.tv_sec = rem_ms / 1000;
        tv.tv_usec = (rem_ms % 1000) * 1000;
        const int rc =
            for_write ? select(0, nullptr, &fds, nullptr, &tv) : select(0, &fds, nullptr, nullptr, &tv);
        if (rc > 0) return PollStatus::Ready;
        if (rc == 0) return PollStatus::Timeout;
        return PollStatus::Error;
#else
        pollfd pfd{};
        pfd.fd = static_cast<int>(fd);
        pfd.events = for_write ? POLLOUT : POLLIN;
        const int rc = ::poll(&pfd, 1, rem_ms);
        if (rc == 0) return PollStatus::Timeout;
        if (rc < 0) {
            if (errno == EINTR) {
                if (std::chrono::steady_clock::now() >= deadline) return PollStatus::Timeout;
                continue;
            }
            return PollStatus::Error;
        }
        if ((pfd.revents & POLLNVAL) != 0) return PollStatus::Error;
        if (for_write) {
            if ((pfd.revents & (POLLERR | POLLHUP)) != 0) return PollStatus::Error;
            if ((pfd.revents & POLLOUT) != 0) return PollStatus::Ready;
        } else if ((pfd.revents & (POLLIN | POLLERR | POLLHUP)) != 0) {
            return PollStatus::Ready;
        }
        return PollStatus::Error;
#endif
    }
}

bool wait_writable_until(std::intptr_t fd,
                         std::chrono::steady_clock::time_point deadline) noexcept {
    const int rem_ms = remaining_deadline_ms(deadline);
    if (rem_ms <= 0) return false;
    return poll_fd_writable(fd, rem_ms) == PollStatus::Ready;
}

} // namespace

#ifdef _WIN32
void ensure_winsock() noexcept {
    struct WinsockInitSingleton {
        WinsockInitSingleton() noexcept {
            WSADATA wsa{};
            WSAStartup(MAKEWORD(2, 2), &wsa);
        }
        ~WinsockInitSingleton() { WSACleanup(); }
    };
    static WinsockInitSingleton s_wsa;
    (void)s_wsa;
}
#else
void ensure_winsock() noexcept {}
#endif

void set_socket_cloexec(std::intptr_t fd) noexcept {
    if (fd < 0) return;
#ifndef _WIN32
    const int fd_flags = ::fcntl(static_cast<NativeSocket>(fd), F_GETFD, 0);
    if (fd_flags >= 0) {
        (void)::fcntl(static_cast<NativeSocket>(fd), F_SETFD, fd_flags | FD_CLOEXEC);
    }
#endif
}

PollStatus poll_fd_readable(std::intptr_t fd, int timeout_ms) noexcept {
    return poll_fd_direction(fd, timeout_ms, /*for_write=*/false);
}

PollStatus poll_fd_writable(std::intptr_t fd, int timeout_ms) noexcept {
    return poll_fd_direction(fd, timeout_ms, /*for_write=*/true);
}

bool is_socket_peer_closed(std::intptr_t fd) noexcept {
    if (fd < 0) return true;
#ifdef _WIN32
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(static_cast<SOCKET>(fd), &fds);
    timeval tv{0, 0};
    const int rc = select(0, &fds, nullptr, nullptr, &tv);
    if (rc <= 0) return rc < 0;
    u_long avail = 0;
    if (ioctlsocket(static_cast<SOCKET>(fd), FIONREAD, &avail) != 0) return true;
    return avail == 0;
#else
    pollfd pfd{};
    pfd.fd = static_cast<int>(fd);
    pfd.events = POLLIN;
    const int rc = ::poll(&pfd, 1, 0);
    if (rc < 0) return errno != EINTR;
    if (rc == 0) return false;
    if ((pfd.revents & (POLLERR | POLLNVAL)) != 0) return true;
    if ((pfd.revents & (POLLIN | POLLHUP)) != 0) {
        char b = 0;
        const ssize_t n = ::recv(static_cast<int>(fd), &b, 1, MSG_PEEK | MSG_DONTWAIT);
        if (n == 0) return true;
        if (n < 0) return errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR;
    }
    return false;
#endif
}

void configure_accepted_socket(std::intptr_t client_fd) noexcept {
    if (client_fd < 0) return;
    set_socket_cloexec(client_fd);
    int one = 1;
#ifdef _WIN32
    // Clear FIONBIO inherited from non-blocking listen socket so SO_SNDTIMEO governs blocking sends.
    u_long nonblock = 0;
    ioctlsocket(static_cast<NativeSocket>(client_fd), FIONBIO, &nonblock);
    DWORD snd_timeout_ms = 10000;
    setsockopt(static_cast<NativeSocket>(client_fd), IPPROTO_TCP, TCP_NODELAY,
               reinterpret_cast<const char*>(&one), sizeof(one));
    setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_KEEPALIVE,
               reinterpret_cast<const char*>(&one), sizeof(one));
    setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_SNDTIMEO,
               reinterpret_cast<const char*>(&snd_timeout_ms), sizeof(snd_timeout_ms));
#else
    // BSD/macOS accept() inherits O_NONBLOCK from listen_fd_; clear it explicitly.
    const int flags = ::fcntl(static_cast<NativeSocket>(client_fd), F_GETFL, 0);
    if (flags >= 0) {
        (void)::fcntl(static_cast<NativeSocket>(client_fd), F_SETFL, flags & ~O_NONBLOCK);
    }
    timeval snd_tv{};
    snd_tv.tv_sec = 10;
    snd_tv.tv_usec = 0;
    ::setsockopt(static_cast<NativeSocket>(client_fd), IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    ::setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
    ::setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_SNDTIMEO, &snd_tv,
                 sizeof(snd_tv));
#ifdef SO_NOSIGPIPE
    ::setsockopt(static_cast<NativeSocket>(client_fd), SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
#endif
}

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

void shutdown_socket_write(std::intptr_t fd) noexcept {
    if (fd < 0) return;
#ifdef _WIN32
    shutdown(static_cast<NativeSocket>(fd), SD_SEND);
#else
    ::shutdown(static_cast<NativeSocket>(fd), SHUT_WR);
#endif
}

long recv_some_bytes_timeout(std::intptr_t fd,
                             void* dst,
                             std::size_t max_len_bytes,
                             int timeout_ms) noexcept {
    if (fd < 0) return -1;
    if (max_len_bytes == 0) return 0;
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(0, timeout_ms));
    while (true) {
        const int rem_ms = (timeout_ms <= 0) ? 0 : remaining_deadline_ms(deadline);
        if (timeout_ms > 0 && rem_ms <= 0) return kRecvTimeout;
        const PollStatus status = poll_fd_readable(fd, rem_ms);
        if (status == PollStatus::Timeout) return kRecvTimeout;
        if (status == PollStatus::Error) return -1;
#ifdef _WIN32
        const int chunk_bytes = static_cast<int>(std::min<std::size_t>(
            max_len_bytes, static_cast<std::size_t>(std::numeric_limits<int>::max())));
        const int n = recv(static_cast<NativeSocket>(fd), static_cast<char*>(dst), chunk_bytes, 0);
        if (n == SOCKET_ERROR && WSAGetLastError() == WSAEWOULDBLOCK) {
            if (timeout_ms <= 0 || remaining_deadline_ms(deadline) <= 0) return kRecvTimeout;
            continue;
        }
        return (n < 0) ? -1 : static_cast<long>(n);
#else
        // Use MSG_DONTWAIT so a spurious poll() readiness wakeup can never block indefinitely.
        const ssize_t n =
            ::recv(static_cast<NativeSocket>(fd), dst, max_len_bytes, MSG_DONTWAIT);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (timeout_ms <= 0 || remaining_deadline_ms(deadline) <= 0) return kRecvTimeout;
            continue;
        }
        return (n < 0) ? -1 : static_cast<long>(n);
#endif
    }
}

long recv_some_bytes(std::intptr_t fd, void* dst, std::size_t max_len_bytes) noexcept {
    return recv_some_bytes_timeout(fd, dst, max_len_bytes, 5000);
}

bool recv_exact_bytes_timeout(std::intptr_t fd,
                              void* dst,
                              std::size_t len_bytes,
                              int timeout_ms) noexcept {
    if (fd < 0) return false;
    if (len_bytes == 0) return true;
    auto* ptr = static_cast<std::uint8_t*>(dst);
    std::size_t got_bytes = 0;
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(0, timeout_ms));
    while (got_bytes < len_bytes) {
        const int rem_ms = remaining_deadline_ms(deadline);
        if (rem_ms <= 0) return false;
        const long n = recv_some_bytes_timeout(fd, ptr + got_bytes, len_bytes - got_bytes, rem_ms);
        if (n == kRecvTimeout) continue;
        if (n <= 0) return false;
        got_bytes += static_cast<std::size_t>(n);
    }
    return true;
}

bool recv_exact_bytes(std::intptr_t fd, void* dst, std::size_t len_bytes) noexcept {
    return recv_exact_bytes_timeout(fd, dst, len_bytes, 15000);
}

bool send_exact_bytes(std::intptr_t fd, const void* src, std::size_t len_bytes) noexcept {
    if (fd < 0) return false;
    if (len_bytes == 0) return true;
    const auto* ptr = static_cast<const char*>(src);
    std::size_t sent_bytes = 0;
    constexpr auto kMaxSendDuration = std::chrono::seconds(15);
    const auto deadline = std::chrono::steady_clock::now() + kMaxSendDuration;

    while (sent_bytes < len_bytes) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        const std::size_t rem_bytes = len_bytes - sent_bytes;
#ifdef _WIN32
        const int chunk_bytes = static_cast<int>(std::min<std::size_t>(
            rem_bytes, static_cast<std::size_t>(std::numeric_limits<int>::max())));
        const int n = send(static_cast<NativeSocket>(fd), ptr + sent_bytes, chunk_bytes, 0);
        if (n == SOCKET_ERROR) {
            const int werr = WSAGetLastError();
            if (werr == WSAEINTR) continue;
            if (werr == WSAEWOULDBLOCK && wait_writable_until(fd, deadline)) continue;
            return false;
        }
#else
        int flags = 0;
#ifdef MSG_NOSIGNAL
        flags |= MSG_NOSIGNAL;
#endif
        const ssize_t n = ::send(static_cast<NativeSocket>(fd), ptr + sent_bytes, rem_bytes, flags);
        if (n < 0) {
            if (errno == EINTR) continue;
            if ((errno == EAGAIN || errno == EWOULDBLOCK) && wait_writable_until(fd, deadline)) {
                continue;
            }
            return false;
        }
#endif
        if (n <= 0) return false;
        sent_bytes += static_cast<std::size_t>(n);
    }
    return true;
}

} // namespace astrolabe::scpi::detail
