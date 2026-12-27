#pragma once

#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>
#include <astrolabe/web/web_server.hpp>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <memory>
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

namespace astrolabe::test_web {

struct HttpReply {
    int status{0};
    std::string headers;
    std::string body;
};

#ifdef _WIN32
using TestSock = SOCKET;
constexpr TestSock kInvalidSock = INVALID_SOCKET;
#else
using TestSock = int;
constexpr TestSock kInvalidSock = -1;
#endif

inline TestSock connect_local(std::uint16_t port) {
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
    const DWORD tv_ms = 5000;
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tv_ms), sizeof(tv_ms));
    (void)setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&tv_ms), sizeof(tv_ms));
#else
    timeval tv{};
    tv.tv_sec = 5;
    tv.tv_usec = 0;
    (void)::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    (void)::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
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

inline HttpReply raw_http(std::uint16_t port, const std::string& req) {
    HttpReply rep;
    const TestSock fd = connect_local(port);
    if (fd == kInvalidSock) return rep;
    std::size_t sent = 0;
    while (sent < req.size()) {
#ifdef _WIN32
        const int n = send(fd, req.data() + sent, static_cast<int>(req.size() - sent), 0);
#else
        const ssize_t n = ::send(fd, req.data() + sent, req.size() - sent, 0);
#endif
        if (n <= 0) break;
        sent += static_cast<std::size_t>(n);
    }
    std::string raw;
    char buf[4096];
    while (true) {
#ifdef _WIN32
        const int n = recv(fd, buf, sizeof(buf), 0);
#else
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
#endif
        if (n <= 0) break;
        raw.append(buf, static_cast<std::size_t>(n));
    }
    close_fd(fd);
    const std::size_t sep = raw.find("\r\n\r\n");
    if (sep == std::string::npos) return rep;
    rep.headers = raw.substr(0, sep);
    rep.body = raw.substr(sep + 4);
    const std::size_t sp1 = rep.headers.find(' ');
    if (sp1 != std::string::npos && sp1 + 4 <= rep.headers.size()) {
        rep.status = std::atoi(rep.headers.substr(sp1 + 1, 3).c_str());
    }
    return rep;
}

inline HttpReply http_request(std::uint16_t port,
                              const std::string& method,
                              const std::string& path,
                              const std::string& extra_headers = "",
                              const std::string& body = "") {
    const std::string req = method + " " + path + " HTTP/1.1\r\n" +
                            "Host: 127.0.0.1:" + std::to_string(port) + "\r\n" +
                            "Connection: close\r\n" + extra_headers +
                            "Content-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
    return raw_http(port, req);
}

inline std::uint32_t read_u32_le(const std::string& s, std::size_t off) {
    return static_cast<std::uint32_t>(static_cast<std::uint8_t>(s[off])) |
           (static_cast<std::uint32_t>(static_cast<std::uint8_t>(s[off + 1])) << 8) |
           (static_cast<std::uint32_t>(static_cast<std::uint8_t>(s[off + 2])) << 16) |
           (static_cast<std::uint32_t>(static_cast<std::uint8_t>(s[off + 3])) << 24);
}

inline const std::string& unlock_headers() {
    static const std::string kHdrs =
        "Content-Type: application/json\r\n"
        "X-Astrolabe-Control: unlock\r\n"
        "X-Astrolabe-Token: unit-secret\r\n";
    return kHdrs;
}

struct WebServerHarness {
    std::filesystem::path db_path;
    std::shared_ptr<SqliteCalibrationStore> store;
    std::unique_ptr<HostEngine> engine;
    std::unique_ptr<scpi::ScpiRouter> router;
    std::unique_ptr<web::WebServer> web;
    std::uint16_t port{0};

    explicit WebServerHarness(const char* tag, std::size_t max_clients = 32) {
        db_path = test::unique_temp_path(tag);
        std::error_code ec;
        std::filesystem::remove(db_path, ec);
        auto vdev = std::make_unique<hal::VirtualRfDevice>(
            hal::VirtualUsrpProfile::X410, "SIM-X410-WEB");
        vdev->set_tx_loopback(true);
        store = std::make_shared<SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        engine = std::make_unique<HostEngine>(std::move(vdev), store, 2);
        EXPECT_TRUE(engine->standards().register_module(standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_bluetooth_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_wifi_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_lte_module()).has_value());
        EXPECT_TRUE(engine->standards().register_module(standards::create_nr_module()).has_value());
        EXPECT_TRUE(engine->initialize().has_value());
        router = std::make_unique<scpi::ScpiRouter>(*engine);
        EXPECT_TRUE(router->register_inst(scpi::InstEndpointConfig{"GLOBAL", {}, 5025}).has_value());
        web::WebServerOptions opts;
        opts.bind_address = "127.0.0.1";
        opts.port = 0;
        opts.control_token = "unit-secret";
        opts.scpi_tcp_port = 5025;
        opts.max_clients = max_clients;
        web = std::make_unique<web::WebServer>(*router, opts);
        EXPECT_TRUE(web->start().has_value());
        port = web->bound_port();
        EXPECT_GT(port, 0);
    }

    ~WebServerHarness() {
        if (web) web->stop();
        web.reset();
        router.reset();
        engine.reset();
        store.reset();
        std::error_code ec;
        std::filesystem::remove(db_path, ec);
        std::filesystem::remove(db_path.string() + "-wal", ec);
        std::filesystem::remove(db_path.string() + "-shm", ec);
    }
};

} // namespace astrolabe::test_web
