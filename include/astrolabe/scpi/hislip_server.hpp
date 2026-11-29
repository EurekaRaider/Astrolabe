#pragma once

#include <astrolabe/scpi/visa_transport.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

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

    [[nodiscard]] Result<void> start() override;
    void stop() override;
    [[nodiscard]] std::uint16_t bound_port() const noexcept override;

private:
    struct SessionState;

    void handle_client(std::intptr_t client_fd, const std::atomic<bool>& running);

    ScpiRouter& router_;
    std::atomic<std::uint16_t> next_session_id_{1}; // Relaxed atomic session ID generator.
    std::mutex sessions_mu_;                        // Guards sessions_ map and session refcounts.
    std::unordered_map<std::uint16_t, std::shared_ptr<SessionState>> sessions_;
    std::unique_ptr<detail::ManagedTcpListener> listener_;
};

} // namespace astrolabe::scpi
