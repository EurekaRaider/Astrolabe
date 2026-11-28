#pragma once

#include <astrolabe/scpi/visa_transport.hpp>

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>

namespace astrolabe::scpi {

// Modern IVI-6.1 HiSLIP 1.1 VISA Transport Server (TCP port 4880, zero SunRPC/VXI-11 deps).
// Compatible with NI-VISA, Keysight IO Libraries, and PyVISA TCPIP::<host>::hislip0::INSTR.
class HislipServer final : public IVisaTransport {
public:
    HislipServer(ScpiRouter& router,
                 std::string bind_address = "127.0.0.1",
                 std::uint16_t port = 4880);
    ~HislipServer() override;

    HislipServer(const HislipServer&) = delete;
    HislipServer& operator=(const HislipServer&) = delete;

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
    std::uint16_t requested_port_{4880};
    std::atomic<std::uint16_t> actual_port_{0};
    std::atomic<std::uint16_t> next_session_id_{1};
    std::atomic<bool> running_{false};
    std::intptr_t listen_fd_{-1};
    std::thread accept_thread_;
};

} // namespace astrolabe::scpi
