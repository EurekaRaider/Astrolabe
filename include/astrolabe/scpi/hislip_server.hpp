#pragma once

#include <astrolabe/scpi/visa_transport.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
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

    void set_handshake_timeout_ms(int timeout_ms) noexcept;
    void set_idle_timeout_ms(int timeout_ms) noexcept;

private:
    enum class ChannelRole : std::uint8_t {
        Uninitialized,
        Sync,
        Async,
    };

    struct SessionState;

    void handle_client(std::intptr_t client_fd, const std::atomic<bool>& running);
    void release_bound_session(ChannelRole& role,
                               std::uint16_t& bound_sid,
                               std::shared_ptr<SessionState>& sess) noexcept;
    void release_session_locks_locked(std::uint16_t sid) noexcept;
    [[nodiscard]] bool has_lock_access_locked(std::uint16_t sid) const noexcept;
    [[nodiscard]] bool wait_for_lock_access(std::uint16_t sid,
                                            std::intptr_t client_fd,
                                            std::uint64_t arrival_epoch,
                                            SessionState& sess,
                                            const std::atomic<bool>& running,
                                            bool& cleared_out,
                                            bool& in_flight_acquired_out);
    [[nodiscard]] std::uint8_t handle_lock_request(std::uint16_t sid,
                                                   std::intptr_t client_fd,
                                                   std::uint8_t ctrl,
                                                   std::uint32_t timeout_ms,
                                                   const std::string& key,
                                                   const SessionState& sess,
                                                   const std::atomic<bool>& running);

    void on_srq(std::string_view inst_id, std::uint8_t stb);
    [[nodiscard]] static bool send_async_frame(SessionState& sess,
                                               std::uint8_t msg_type,
                                               std::uint8_t ctrl,
                                               std::uint32_t param,
                                               const void* payload = nullptr,
                                               std::uint64_t len = 0) noexcept;
    static void reject_client_socket(std::intptr_t client_fd,
                                     ChannelRole role,
                                     const std::shared_ptr<SessionState>& sess,
                                     std::uint8_t msg_type,
                                     std::uint8_t ctrl_code) noexcept;

    [[nodiscard]] bool try_append_pending_data_locked(SessionState& sess, std::string_view chunk);
    void clear_pending_data_locked(SessionState& sess) noexcept;
    [[nodiscard]] std::string take_pending_data_locked(SessionState& sess);

    [[nodiscard]] bool handle_initialize_msg(std::intptr_t client_fd,
                                             std::uint32_t param,
                                             std::string_view payload,
                                             ChannelRole& role,
                                             std::uint16_t& bound_sid,
                                             std::shared_ptr<SessionState>& sess);
    [[nodiscard]] bool handle_async_initialize_msg(std::intptr_t client_fd,
                                                   std::uint32_t param,
                                                   ChannelRole& role,
                                                   std::uint16_t& bound_sid,
                                                   std::shared_ptr<SessionState>& sess);
    [[nodiscard]] bool handle_async_control_msg(std::intptr_t client_fd,
                                                std::uint8_t msg_type,
                                                std::uint8_t ctrl,
                                                std::uint32_t param,
                                                const std::string& payload,
                                                std::uint16_t bound_sid,
                                                SessionState& sess,
                                                const std::atomic<bool>& running);
    [[nodiscard]] bool handle_async_device_clear_msg(std::uint16_t bound_sid, SessionState& sess);
    [[nodiscard]] bool can_continue_after_header_timeout(
        bool initialized,
        bool unpaired_idle_sync,
        const std::shared_ptr<SessionState>& sess,
        const std::atomic<bool>& running,
        std::chrono::steady_clock::time_point& last_activity) const noexcept;
    [[nodiscard]] bool process_client_header(std::intptr_t client_fd,
                                             const std::uint8_t* hdr,
                                             bool initialized,
                                             std::chrono::steady_clock::time_point hs_deadline,
                                             ChannelRole& role,
                                             std::uint16_t& bound_sid,
                                             std::shared_ptr<SessionState>& sess,
                                             const std::atomic<bool>& running);
    [[nodiscard]] bool handle_sync_data_msg(std::intptr_t client_fd,
                                            std::uint8_t msg_type,
                                            std::uint8_t ctrl,
                                            std::uint32_t param,
                                            const std::string& payload,
                                            std::uint16_t bound_sid,
                                            SessionState& sess,
                                            const std::atomic<bool>& running);
    [[nodiscard]] bool execute_sync_data_end(std::intptr_t client_fd,
                                             std::uint32_t param,
                                             const std::string& payload,
                                             std::uint16_t bound_sid,
                                             std::uint64_t arrival_epoch,
                                             SessionState& sess);
    [[nodiscard]] bool dispatch_client_frame(std::intptr_t client_fd,
                                             std::uint8_t msg_type,
                                             std::uint8_t ctrl,
                                             std::uint32_t param,
                                             const std::string& payload,
                                             ChannelRole& role,
                                             std::uint16_t& bound_sid,
                                             std::shared_ptr<SessionState>& sess,
                                             const std::atomic<bool>& running);
    [[nodiscard]] std::uint8_t unlock_session_once_locked(std::uint16_t sid);

    ScpiRouter& router_;
    std::atomic<std::uint16_t> next_session_id_{1};  // Relaxed atomic session ID generator.
    std::atomic<int> handshake_timeout_ms_{5000};    // Acq/rel pre-init handshake timeout in ms.
    std::atomic<int> idle_timeout_ms_{300000};       // Acq/rel post-init idle timeout in ms.
    std::atomic<bool> stopping_{false};              // Wakes lock_cv_ waiters during stop().
    std::atomic<std::uint64_t> total_pending_bytes_{0}; // Global pending Data budget across sessions.
    std::mutex sessions_mu_;                         // Guards sessions_ map and VISA lock state.
    std::condition_variable lock_cv_;
    std::unordered_map<std::uint16_t, std::shared_ptr<SessionState>> sessions_;
    std::uint16_t exclusive_lock_sid_{0};
    std::uint32_t exclusive_lock_depth_{0};
    std::string shared_lock_key_;
    std::unordered_map<std::uint16_t, std::uint32_t> shared_lock_holders_;
    std::uint64_t srq_listener_id_{0};
    std::unique_ptr<detail::ManagedTcpListener> listener_;
};

} // namespace astrolabe::scpi
