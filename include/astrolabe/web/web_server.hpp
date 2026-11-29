#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace astrolabe::web {

struct WebServerOptions {
    std::string bind_address{"127.0.0.1"};
    std::uint16_t port{8080};
    // Optional access token required alongside X-Astrolabe-Control: unlock for write operations.
    std::string control_token;
    // Optional filesystem directory override for UI development (empty = serve embedded assets).
    std::string static_root_override;
    std::size_t max_clients{32};
    // Informational runtime metadata displayed in the Overview dashboard.
    std::uint16_t scpi_tcp_port{0};
    std::uint16_t hislip_port{0};
    std::string cal_db_path;
};

// Lightweight embedded HTTP/1.1 + SSE + Binary Trace server for the Astrolabe Web Console.
// Runs on isolated I/O threads, reads immutable snapshots, and never blocks DSP hot paths.
class WebServer {
public:
    WebServer(scpi::ScpiRouter& router, WebServerOptions options = {});
    ~WebServer();

    WebServer(const WebServer&) = delete;
    WebServer& operator=(const WebServer&) = delete;

    [[nodiscard]] Result<void> start();
    void stop();

    [[nodiscard]] std::uint16_t bound_port() const noexcept;
    [[nodiscard]] bool is_running() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace astrolabe::web
