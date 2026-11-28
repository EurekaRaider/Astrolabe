#include <astrolabe/scpi/visa_transport.hpp>

#include <cstring>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
using SocketLen = int;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
using SocketLen = socklen_t;
#endif

namespace astrolabe::scpi {

namespace {

void close_socket_fd(std::intptr_t fd) {
    if (fd < 0) return;
#ifdef _WIN32
    closesocket(static_cast<SOCKET>(fd));
#else
    ::close(static_cast<int>(fd));
#endif
}

void shutdown_socket_fd(std::intptr_t fd) {
    if (fd < 0) return;
#ifdef _WIN32
    shutdown(static_cast<SOCKET>(fd), SD_BOTH);
#else
    ::shutdown(static_cast<int>(fd), SHUT_RDWR);
#endif
}

bool send_all(std::intptr_t fd, const char* data, std::size_t len) {
    std::size_t sent = 0;
    while (sent < len) {
#ifdef _WIN32
        const int n = send(static_cast<SOCKET>(fd), data + sent,
                           static_cast<int>(len - sent), 0);
#else
        const ssize_t n = ::send(static_cast<int>(fd), data + sent, len - sent, 0);
#endif
        if (n <= 0) {
            return false;
        }
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

} // namespace

TcpScpiServer::TcpScpiServer(ScpiRouter& router,
                             std::string bind_address,
                             std::uint16_t port)
    : router_(router),
      bind_address_(std::move(bind_address)),
      requested_port_(port) {
#ifdef _WIN32
    WSADATA wsa{};
    WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
}

TcpScpiServer::~TcpScpiServer() {
    stop();
#ifdef _WIN32
    WSACleanup();
#endif
}

Result<void> TcpScpiServer::start() {
    if (running_.load(std::memory_order_acquire)) {
        return {};
    }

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

    if (::bind(static_cast<int>(listen_fd_), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        close_socket_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InternalError,
                          "Failed to bind SCPI TCP port " + std::to_string(requested_port_));
    }

    sockaddr_in bound{};
    SocketLen bound_len = sizeof(bound);
    if (::getsockname(static_cast<int>(listen_fd_), reinterpret_cast<sockaddr*>(&bound),
                      &bound_len) == 0) {
        actual_port_.store(ntohs(bound.sin_port), std::memory_order_release);
    } else {
        actual_port_.store(requested_port_, std::memory_order_release);
    }

    if (::listen(static_cast<int>(listen_fd_), 16) != 0) {
        close_socket_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InternalError, "Failed to listen on SCPI TCP socket");
    }

    running_.store(true, std::memory_order_release);
    accept_thread_ = std::thread([this]() { accept_loop(); });
    return {};
}

void TcpScpiServer::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }
    shutdown_socket_fd(listen_fd_);
    close_socket_fd(listen_fd_);
    listen_fd_ = -1;
    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }
}

void TcpScpiServer::accept_loop() {
    while (running_.load(std::memory_order_acquire)) {
        sockaddr_in cli_addr{};
        SocketLen cli_len = sizeof(cli_addr);
#ifdef _WIN32
        const SOCKET cfd =
            accept(static_cast<SOCKET>(listen_fd_), reinterpret_cast<sockaddr*>(&cli_addr), &cli_len);
        if (cfd == INVALID_SOCKET) {
            if (!running_.load(std::memory_order_acquire)) break;
            continue;
        }
        const std::intptr_t client_fd = static_cast<std::intptr_t>(cfd);
#else
        const int cfd = ::accept(static_cast<int>(listen_fd_),
                                 reinterpret_cast<sockaddr*>(&cli_addr), &cli_len);
        if (cfd < 0) {
            if (!running_.load(std::memory_order_acquire)) break;
            continue;
        }
        const std::intptr_t client_fd = cfd;
#endif

        // Disable Nagle's algorithm for minimal SCPI query round-trip latency
        int nodelay = 1;
#ifdef _WIN32
        setsockopt(static_cast<SOCKET>(client_fd), IPPROTO_TCP, TCP_NODELAY,
                   reinterpret_cast<const char*>(&nodelay), sizeof(nodelay));
#else
        ::setsockopt(static_cast<int>(client_fd), IPPROTO_TCP, TCP_NODELAY, &nodelay,
                     sizeof(nodelay));
#endif

        std::thread([this, client_fd]() { handle_client(client_fd); }).detach();
    }
}

void TcpScpiServer::handle_client(std::intptr_t client_fd) {
    std::string rx_buf;
    char chunk[4096];

    while (running_.load(std::memory_order_acquire)) {
#ifdef _WIN32
        const int n = recv(static_cast<SOCKET>(client_fd), chunk, sizeof(chunk), 0);
#else
        const ssize_t n = ::recv(static_cast<int>(client_fd), chunk, sizeof(chunk), 0);
#endif
        if (n <= 0) {
            break;
        }
        rx_buf.append(chunk, static_cast<std::size_t>(n));

        std::size_t nl = std::string::npos;
        while ((nl = rx_buf.find('\n')) != std::string::npos) {
            std::string line = rx_buf.substr(0, nl);
            rx_buf.erase(0, nl + 1);
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            if (auto resp = router_.execute_line(line)) {
                resp->push_back('\n');
                if (!send_all(client_fd, resp->data(), resp->size())) {
                    close_socket_fd(client_fd);
                    return;
                }
            }
        }
    }

    close_socket_fd(client_fd);
}

} // namespace astrolabe::scpi
