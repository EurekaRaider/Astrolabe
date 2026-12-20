#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

namespace astrolabe::scpi {

namespace detail {
class ManagedTcpListener;
}

// VISA Transport abstraction implemented by Raw TCP Socket (:5025) and IVI-6.1 HiSLIP 1.1 (:4880).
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
                  std::uint16_t port = 5025,
                  std::string bound_inst_id = "");
    ~TcpScpiServer() override;

    TcpScpiServer(const TcpScpiServer&) = delete;
    TcpScpiServer& operator=(const TcpScpiServer&) = delete;

    [[nodiscard]] Result<void> start() override;
    void stop() override;
    [[nodiscard]] std::uint16_t bound_port() const noexcept override;
    [[nodiscard]] const std::string& bound_inst_id() const noexcept { return bound_inst_id_; }
    void set_idle_timeout_ms(int timeout_ms) noexcept;

private:
    ScpiRouter& router_;
    std::string bound_inst_id_;
    std::atomic<int> idle_timeout_ms_{300000};
    std::unique_ptr<detail::ManagedTcpListener> listener_;
};

} // namespace astrolabe::scpi
