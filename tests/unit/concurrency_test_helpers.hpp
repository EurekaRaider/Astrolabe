#pragma once

#include "../test_utils.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#endif

namespace astrolabe::test_net {

#ifdef _WIN32
using TestSock = SOCKET;
constexpr TestSock kInvalidSock = INVALID_SOCKET;
#else
using TestSock = int;
constexpr TestSock kInvalidSock = -1;
#endif

inline TestSock connect_loopback(std::uint16_t port) {
#ifdef _WIN32
    TestSock fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd == INVALID_SOCKET) return kInvalidSock;
#else
    TestSock fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return kInvalidSock;
#endif
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
#ifdef _WIN32
        closesocket(fd);
#else
        ::close(fd);
#endif
        return kInvalidSock;
    }
#ifdef _WIN32
    DWORD tv_ms = 5000;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tv_ms), sizeof(tv_ms));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&tv_ms), sizeof(tv_ms));
#else
    timeval tv{};
    tv.tv_sec = 5;
    tv.tv_usec = 0;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
#endif
    return fd;
}

inline void close_fd(TestSock fd) {
    if (fd == kInvalidSock) return;
#ifdef _WIN32
    closesocket(fd);
#else
    ::close(fd);
#endif
}

inline bool send_all(TestSock fd, const void* data, std::size_t len) {
    const auto* bytes = static_cast<const char*>(data);
    std::size_t sent = 0;
    while (sent < len) {
        const auto n = ::send(fd, bytes + sent,
#ifdef _WIN32
                              static_cast<int>(len - sent),
#else
                              len - sent,
#endif
                              0);
        if (n <= 0) return false;
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

inline std::string tcp_query(TestSock fd, const std::string& cmd) {
    const std::string wire = cmd + "\n";
    if (!send_all(fd, wire.data(), wire.size())) return "";
    std::string out;
    char ch = 0;
    while (true) {
        const auto n = ::recv(fd, &ch, 1, 0);
        if (n <= 0 || ch == '\n') break;
        if (ch != '\r') out.push_back(ch);
    }
    return out;
}

inline bool send_hislip(TestSock fd, std::uint8_t msg_type, std::uint8_t ctrl,
                        std::uint32_t param, const std::string& payload = "") {
    std::array<std::uint8_t, 16> hdr{};
    hdr[0] = 'H';
    hdr[1] = 'S';
    hdr[2] = msg_type;
    hdr[3] = ctrl;
    hdr[4] = static_cast<std::uint8_t>((param >> 24) & 0xFFu);
    hdr[5] = static_cast<std::uint8_t>((param >> 16) & 0xFFu);
    hdr[6] = static_cast<std::uint8_t>((param >> 8) & 0xFFu);
    hdr[7] = static_cast<std::uint8_t>(param & 0xFFu);
    const std::uint64_t plen = payload.size();
    for (int i = 0; i < 8; ++i) {
        hdr[8 + i] = static_cast<std::uint8_t>((plen >> (56 - 8 * i)) & 0xFFu);
    }
    if (!send_all(fd, hdr.data(), hdr.size())) return false;
    return payload.empty() || send_all(fd, payload.data(), payload.size());
}

inline bool recv_hislip(TestSock fd,
                        std::uint8_t& msg_type,
                        std::string& payload_out,
                        std::uint32_t* param_out = nullptr) {
    std::array<std::uint8_t, 16> hdr{};
    std::size_t got = 0;
    while (got < 16) {
        const auto n = ::recv(fd, reinterpret_cast<char*>(hdr.data() + got),
                              static_cast<int>(16 - got), 0);
        if (n <= 0) return false;
        got += static_cast<std::size_t>(n);
    }
    if (hdr[0] != 'H' || hdr[1] != 'S') return false;
    msg_type = hdr[2];
    if (param_out) {
        *param_out = (static_cast<std::uint32_t>(hdr[4]) << 24) |
                     (static_cast<std::uint32_t>(hdr[5]) << 16) |
                     (static_cast<std::uint32_t>(hdr[6]) << 8) |
                     static_cast<std::uint32_t>(hdr[7]);
    }
    std::uint64_t plen = 0;
    for (int i = 0; i < 8; ++i) {
        plen = (plen << 8) | hdr[8 + i];
    }
    payload_out.assign(static_cast<std::size_t>(plen), '\0');
    std::size_t pgot = 0;
    while (pgot < plen) {
        const auto n = ::recv(fd, payload_out.data() + pgot,
                              static_cast<int>(plen - pgot), 0);
        if (n <= 0) return false;
        pgot += static_cast<std::size_t>(n);
    }
    return true;
}

} // namespace astrolabe::test_net
