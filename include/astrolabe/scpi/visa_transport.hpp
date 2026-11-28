#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

namespace astrolabe::scpi {

// Transport abstraction (implemented by TCP Raw Socket 5025 today; ready for HiSLIP 4880).
class IVisaTransport {
public:
    virtual ~IVisaTransport() = default;
    [[nodiscard]] virtual Result<void> start() = 0;
    virtual void stop() = 0;
    [[nodiscard]] virtual std::uint16_t bound_port() const noexcept = 0;
};

// Cross-platform (POSIX / Winsock2) TCP Raw Socket SCPI server.
// Compatible with PyVISA (TCPIP::<host>::<port>::SOCKET), NI-VISA, and raw sockets.
class TcpScpiServer final : public IVisaTransport {
public:
    TcpScpiServer(ScpiRouter& router,
                  std::string bind_address = "127.0.0.1",
                  std::uint16_t port = 5025);
    ~TcpScpiServer() override;

    TcpScpiServer(const TcpScpiServer&) = delete;
    TcpScpiServer& operator=(const TcpScpiServer&) = delete;

    Result<void> start() override;
    void stop() override;
    [[nodiscard]] std::uint16_t bound_port() const noexcept override {
        return actual_port_.load(std::memory_order_acquire);
    }

private:
    void accept_loop();
    void handle_client(std::intptr_t client_fd);

    ScpiRouter& router_;
    std::string bind_address_;
    std::uint16_t requested_port_{5025};
    std::atomic<std::uint16_t> actual_port_{0};
    std::atomic<bool> running_{false};
    std::intptr_t listen_fd_{-1};
    std::thread accept_thread_;
};

} // namespace astrolabe::scpi
