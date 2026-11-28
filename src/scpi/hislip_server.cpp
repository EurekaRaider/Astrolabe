#include <astrolabe/scpi/hislip_server.hpp>

#include <array>
#include <cstring>
#include <vector>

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

// IVI-6.1 HiSLIP 1.1 Message Types
constexpr std::uint8_t kMsgInitialize = 0;
constexpr std::uint8_t kMsgInitializeResponse = 1;
constexpr std::uint8_t kMsgData = 6;
constexpr std::uint8_t kMsgDataEnd = 7;
constexpr std::uint8_t kMsgAsyncLock = 10;
constexpr std::uint8_t kMsgAsyncLockResponse = 11;
constexpr std::uint8_t kMsgAsyncLockInfo = 12;
constexpr std::uint8_t kMsgAsyncLockInfoResponse = 13;
constexpr std::uint8_t kMsgAsyncInitialize = 16;
constexpr std::uint8_t kMsgAsyncInitializeResponse = 17;
constexpr std::uint8_t kMsgAsyncMaxMsgSize = 18;
constexpr std::uint8_t kMsgAsyncMaxMsgSizeResponse = 19;
constexpr std::uint8_t kMsgAsyncDeviceClear = 20;
constexpr std::uint8_t kMsgAsyncDeviceClearAck = 21;
constexpr std::uint8_t kMsgAsyncStatusQuery = 22;
constexpr std::uint8_t kMsgAsyncStatusResponse = 23;

void close_fd(std::intptr_t fd) {
    if (fd < 0) return;
#ifdef _WIN32
    closesocket(static_cast<SOCKET>(fd));
#else
    ::close(static_cast<int>(fd));
#endif
}

void shutdown_fd(std::intptr_t fd) {
    if (fd < 0) return;
#ifdef _WIN32
    shutdown(static_cast<SOCKET>(fd), SD_BOTH);
#else
    ::shutdown(static_cast<int>(fd), SHUT_RDWR);
#endif
}

bool recv_exact(std::intptr_t fd, void* dst, std::size_t len) {
    auto* ptr = static_cast<std::uint8_t*>(dst);
    std::size_t got = 0;
    while (got < len) {
#ifdef _WIN32
        const int n = recv(static_cast<SOCKET>(fd), reinterpret_cast<char*>(ptr + got),
                           static_cast<int>(len - got), 0);
#else
        const ssize_t n = ::recv(static_cast<int>(fd), ptr + got, len - got, 0);
#endif
        if (n <= 0) return false;
        got += static_cast<std::size_t>(n);
    }
    return true;
}

bool send_exact(std::intptr_t fd, const void* src, std::size_t len) {
    const auto* ptr = static_cast<const char*>(src);
    std::size_t sent = 0;
    while (sent < len) {
#ifdef _WIN32
        const int n = send(static_cast<SOCKET>(fd), ptr + sent, static_cast<int>(len - sent), 0);
#else
        const ssize_t n = ::send(static_cast<int>(fd), ptr + sent, len - sent, 0);
#endif
        if (n <= 0) return false;
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

std::uint32_t read_be32(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint32_t>(p[0]) << 24) |
           (static_cast<std::uint32_t>(p[1]) << 16) |
           (static_cast<std::uint32_t>(p[2]) << 8) |
           static_cast<std::uint32_t>(p[3]);
}

std::uint64_t read_be64(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint64_t>(read_be32(p)) << 32) | read_be32(p + 4);
}

void write_be32(std::uint8_t* p, std::uint32_t v) noexcept {
    p[0] = static_cast<std::uint8_t>((v >> 24) & 0xFFu);
    p[1] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<std::uint8_t>(v & 0xFFu);
}

void write_be64(std::uint8_t* p, std::uint64_t v) noexcept {
    write_be32(p, static_cast<std::uint32_t>(v >> 32));
    write_be32(p + 4, static_cast<std::uint32_t>(v & 0xFFFFFFFFu));
}

bool send_hislip_frame(std::intptr_t fd,
                       std::uint8_t msg_type,
                       std::uint8_t ctrl_code,
                       std::uint32_t msg_param,
                       const void* payload = nullptr,
                       std::uint64_t payload_len = 0) {
    std::array<std::uint8_t, 16> hdr{};
    hdr[0] = 'H';
    hdr[1] = 'S';
    hdr[2] = msg_type;
    hdr[3] = ctrl_code;
    write_be32(hdr.data() + 4, msg_param);
    write_be64(hdr.data() + 8, payload_len);
    if (!send_exact(fd, hdr.data(), hdr.size())) return false;
    if (payload_len > 0 && payload) {
        return send_exact(fd, payload, static_cast<std::size_t>(payload_len));
    }
    return true;
}

} // namespace

HislipServer::HislipServer(ScpiRouter& router,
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

HislipServer::~HislipServer() {
    stop();
#ifdef _WIN32
    WSACleanup();
#endif
}

Result<void> HislipServer::start() {
    if (running_.load(std::memory_order_acquire)) return {};

#ifdef _WIN32
    const SOCKET fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd == INVALID_SOCKET) return make_error(ErrorCode::InternalError, "HiSLIP socket error");
    listen_fd_ = static_cast<std::intptr_t>(fd);
#else
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return make_error(ErrorCode::InternalError, "HiSLIP socket error");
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
        close_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InvalidArgument, "Invalid HiSLIP bind IP: " + bind_address_);
    }

    if (::bind(static_cast<int>(listen_fd_), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        close_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InternalError,
                          "Failed to bind HiSLIP TCP port " + std::to_string(requested_port_));
    }

    sockaddr_in bound{};
    SocketLen blen = sizeof(bound);
    if (::getsockname(static_cast<int>(listen_fd_), reinterpret_cast<sockaddr*>(&bound), &blen) == 0) {
        actual_port_.store(ntohs(bound.sin_port), std::memory_order_release);
    } else {
        actual_port_.store(requested_port_, std::memory_order_release);
    }

    if (::listen(static_cast<int>(listen_fd_), 16) != 0) {
        close_fd(listen_fd_);
        listen_fd_ = -1;
        return make_error(ErrorCode::InternalError, "HiSLIP listen failed");
    }

    running_.store(true, std::memory_order_release);
    accept_thread_ = std::thread([this]() { accept_loop(); });
    return {};
}

void HislipServer::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) return;
    shutdown_fd(listen_fd_);
    close_fd(listen_fd_);
    listen_fd_ = -1;
    if (accept_thread_.joinable()) accept_thread_.join();
}

void HislipServer::accept_loop() {
    while (running_.load(std::memory_order_acquire)) {
        sockaddr_in cli{};
        SocketLen clen = sizeof(cli);
#ifdef _WIN32
        const SOCKET cfd = accept(static_cast<SOCKET>(listen_fd_),
                                  reinterpret_cast<sockaddr*>(&cli), &clen);
        if (cfd == INVALID_SOCKET) {
            if (!running_.load(std::memory_order_acquire)) break;
            continue;
        }
        const std::intptr_t client_fd = static_cast<std::intptr_t>(cfd);
#else
        const int cfd = ::accept(static_cast<int>(listen_fd_),
                                 reinterpret_cast<sockaddr*>(&cli), &clen);
        if (cfd < 0) {
            if (!running_.load(std::memory_order_acquire)) break;
            continue;
        }
        const std::intptr_t client_fd = cfd;
#endif
        int nodelay = 1;
#ifdef _WIN32
        setsockopt(static_cast<SOCKET>(client_fd), IPPROTO_TCP, TCP_NODELAY,
                   reinterpret_cast<const char*>(&nodelay), sizeof(nodelay));
#else
        ::setsockopt(static_cast<int>(client_fd), IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
#endif
        std::thread([this, client_fd]() { handle_client(client_fd); }).detach();
    }
}

void HislipServer::handle_client(std::intptr_t client_fd) {
    std::string pending_data;
    constexpr std::uint64_t kMaxPayload = 16ULL * 1024ULL * 1024ULL; // 16 MB binary IQ blocks

    while (running_.load(std::memory_order_acquire)) {
        std::array<std::uint8_t, 16> hdr{};
        if (!recv_exact(client_fd, hdr.data(), hdr.size())) break;
        if (hdr[0] != 'H' || hdr[1] != 'S') break; // Invalid HiSLIP prologue

        const std::uint8_t msg_type = hdr[2];
        const std::uint8_t ctrl = hdr[3];
        const std::uint32_t param = read_be32(hdr.data() + 4);
        const std::uint64_t plen = read_be64(hdr.data() + 8);
        if (plen > kMaxPayload) break;

        std::string payload(static_cast<std::size_t>(plen), '\0');
        if (plen > 0 && !recv_exact(client_fd, payload.data(), static_cast<std::size_t>(plen))) {
            break;
        }

        switch (msg_type) {
        case kMsgInitialize: {
            // HiSLIP 1.1 server protocol version (0x0101) + unique session ID
            const std::uint16_t sid = next_session_id_.fetch_add(1, std::memory_order_relaxed);
            const std::uint32_t resp_param = (0x0101u << 16) | sid;
            // ctrl_code = 1 -> Overlap mode preferred (supported cleanly)
            if (!send_hislip_frame(client_fd, kMsgInitializeResponse, 1, resp_param)) {
                close_fd(client_fd);
                return;
            }
            break;
        }
        case kMsgAsyncInitialize: {
            // Vendor ID "AS" (0x4153)
            if (!send_hislip_frame(client_fd, kMsgAsyncInitializeResponse, 0, 0x00004153u)) {
                close_fd(client_fd);
                return;
            }
            break;
        }
        case kMsgAsyncMaxMsgSize: {
            std::array<std::uint8_t, 8> sz{};
            write_be64(sz.data(), kMaxPayload);
            if (!send_hislip_frame(client_fd, kMsgAsyncMaxMsgSizeResponse, 0, 0, sz.data(), 8)) {
                close_fd(client_fd);
                return;
            }
            break;
        }
        case kMsgAsyncLock: {
            const std::uint8_t resp_ctrl = (ctrl == 1) ? 1 : 3; // 1=lock granted, 3=release success
            if (!send_hislip_frame(client_fd, kMsgAsyncLockResponse, resp_ctrl, 0)) {
                close_fd(client_fd);
                return;
            }
            break;
        }
        case kMsgAsyncLockInfo: {
            if (!send_hislip_frame(client_fd, kMsgAsyncLockInfoResponse, 0, 0)) {
                close_fd(client_fd);
                return;
            }
            break;
        }
        case kMsgAsyncDeviceClear: {
            pending_data.clear();
            (void)router_.execute_line("*RST");
            if (!send_hislip_frame(client_fd, kMsgAsyncDeviceClearAck, 0, 0)) {
                close_fd(client_fd);
                return;
            }
            break;
        }
        case kMsgAsyncStatusQuery: {
            // Return standard IEEE 488.2 Status Byte (0x10 = MAV ready / 0x00 clean)
            if (!send_hislip_frame(client_fd, kMsgAsyncStatusResponse, 0x00, 0)) {
                close_fd(client_fd);
                return;
            }
            break;
        }
        case kMsgData: {
            pending_data.append(payload);
            break;
        }
        case kMsgDataEnd: {
            pending_data.append(payload);
            while (!pending_data.empty() &&
                   (pending_data.back() == '\n' || pending_data.back() == '\r')) {
                pending_data.pop_back();
            }
            const auto resp = router_.execute_line(pending_data);
            pending_data.clear();
            if (resp) {
                std::string wire = *resp + "\n";
                if (!send_hislip_frame(client_fd, kMsgDataEnd, 0, param, wire.data(), wire.size())) {
                    close_fd(client_fd);
                    return;
                }
            }
            break;
        }
        default:
            break;
        }
    }

    close_fd(client_fd);
}

} // namespace astrolabe::scpi
