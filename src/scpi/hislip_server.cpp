#include "hislip_session_state.hpp"

#include <astrolabe/scpi/managed_tcp_listener.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>

namespace astrolabe::scpi {

using namespace hislip_detail;

namespace {

[[nodiscard]] bool is_async_control_msg_type(std::uint8_t msg_type) noexcept {
    return msg_type == kMsgAsyncMaxMsgSize || msg_type == kMsgAsyncLock ||
           msg_type == kMsgAsyncLockInfo || msg_type == kMsgAsyncDeviceClear ||
           msg_type == kMsgAsyncStatusQuery || msg_type == kMsgAsyncRemoteLocalControl;
}

[[nodiscard]] bool is_sync_data_msg_type(std::uint8_t msg_type) noexcept {
    return msg_type == kMsgDeviceClearComplete || msg_type == kMsgTrigger ||
           msg_type == kMsgData || msg_type == kMsgDataEnd;
}

[[nodiscard]] bool reply_async_max_msg_size(std::intptr_t client_fd,
                                            const std::string& payload,
                                            std::atomic<std::uint64_t>& max_msg_out,
                                            std::mutex& async_write_mu,
                                            std::intptr_t& async_write_fd) noexcept {
    if (payload.size() != 8) {
        {
            std::lock_guard<std::mutex> wr_lock(async_write_mu);
            const std::intptr_t fd = (async_write_fd >= 0) ? async_write_fd : client_fd;
            (void)send_hislip_frame(fd, kMsgFatalError, kFatalPoorlyFormedHeader, 0);
            detail::shutdown_socket_write(fd);
            async_write_fd = -1;
        }
        return false;
    }
    const std::uint64_t client_max =
        read_be64(reinterpret_cast<const std::uint8_t*>(payload.data()));
    max_msg_out.store(std::clamp<std::uint64_t>(client_max, kMinMaxMsgSizeBytes, kMaxPayloadBytes),
                      std::memory_order_release);
    std::array<std::uint8_t, 8> sz{};
    write_be64(sz.data(), kMaxPayloadBytes);
    std::lock_guard<std::mutex> wr_lock(async_write_mu);
    if (async_write_fd < 0) return false;
    return send_hislip_frame(async_write_fd, kMsgAsyncMaxMsgSizeResponse, 0, 0, sz.data(), 8);
}

struct SyncInFlightReleaseGuard {
    std::mutex& mu;
    std::condition_variable& cv;
    std::uint32_t& count;
    bool active{false};
    ~SyncInFlightReleaseGuard() {
        if (!active) return;
        {
            std::lock_guard<std::mutex> lk(mu);
            if (count > 0) --count;
        }
        cv.notify_all();
    }
};

} // namespace

HislipServer::HislipServer(ScpiRouter& router, std::string bind_address, std::uint16_t port)
    : router_(router),
      listener_(std::make_unique<detail::ManagedTcpListener>(
          std::move(bind_address), port, kMaxTotalConnections)) {}

HislipServer::~HislipServer() {
    stop();
}

std::uint16_t HislipServer::bound_port() const noexcept {
    return listener_ ? listener_->bound_port() : 0;
}

void HislipServer::set_handshake_timeout_ms(int timeout_ms) noexcept {
    handshake_timeout_ms_.store(std::max(10, timeout_ms), std::memory_order_release);
}

void HislipServer::set_idle_timeout_ms(int timeout_ms) noexcept {
    idle_timeout_ms_.store(std::max(100, timeout_ms), std::memory_order_release);
}

Result<void> HislipServer::start() {
    stopping_.store(false, std::memory_order_release);
    if (srq_listener_id_ == 0) {
        srq_listener_id_ = router_.add_srq_listener(
            [this](std::string_view inst_id, std::uint8_t stb) { on_srq(inst_id, stb); });
    }
    auto res = listener_->start([this](std::intptr_t client_fd, const std::atomic<bool>& running) {
        handle_client(client_fd, running);
    });
    if (!res && srq_listener_id_ != 0) {
        router_.remove_srq_listener(srq_listener_id_);
        srq_listener_id_ = 0;
    }
    return res;
}

void HislipServer::stop() {
    stopping_.store(true, std::memory_order_release);
    lock_cv_.notify_all();
    if (listener_) listener_->stop();
    if (srq_listener_id_ != 0) {
        router_.remove_srq_listener(srq_listener_id_);
        srq_listener_id_ = 0;
    }
    std::lock_guard<std::mutex> lock(sessions_mu_);
    sessions_.clear();
    total_pending_bytes_.store(0, std::memory_order_release);
    exclusive_lock_sid_ = 0;
    exclusive_lock_depth_ = 0;
    shared_lock_key_.clear();
    shared_lock_holders_.clear();
}

bool HislipServer::handle_async_device_clear_msg(std::uint16_t bound_sid, SessionState& sess) {
    std::string target_inst;
    {
        std::lock_guard<std::mutex> lock(sess.mu);
        clear_pending_data_locked(sess);
        sess.awaiting_device_clear_complete = true;
        sess.rmt_pending = false;
        sess.clear_epoch.fetch_add(1, std::memory_order_acq_rel);
        target_inst = sess.inst_id;
    }
    bool can_touch_device = false;
    {
        std::lock_guard<std::mutex> lock(sessions_mu_);
        can_touch_device = has_lock_access_locked(bound_sid);
        if (can_touch_device) ++sess.sync_in_flight;
    }
    {
        SyncInFlightReleaseGuard in_flight_guard{sessions_mu_, lock_cv_, sess.sync_in_flight,
                                                 can_touch_device};
        lock_cv_.notify_all();
        if (can_touch_device) (void)router_.execute_line("VSG:PLAY:STAT OFF", target_inst);
    }
    // IVI-6.1 §3.1.4 & §6.12: propose Overlap mode (ctrl = 1) matching InitializeResponse.
    return send_async_frame(sess, kMsgAsyncDeviceClearAck, 1, 0);
}

bool HislipServer::handle_async_control_msg(std::intptr_t client_fd,
                                            std::uint8_t msg_type,
                                            std::uint8_t ctrl,
                                            std::uint32_t param,
                                            const std::string& payload,
                                            std::uint16_t bound_sid,
                                            SessionState& sess,
                                            const std::atomic<bool>& running) {
    switch (msg_type) {
    case kMsgAsyncMaxMsgSize:
        return reply_async_max_msg_size(client_fd, payload, sess.max_msg_size_bytes,
                                        sess.async_write_mu, sess.async_write_fd);
    case kMsgAsyncLock: {
        if (ctrl > 1u) return send_async_frame(sess, kMsgError, kErrUnrecognizedControlCode, 0);
        const std::uint8_t resp_ctrl =
            handle_lock_request(bound_sid, client_fd, ctrl, param, payload, sess, running);
        return send_async_frame(sess, kMsgAsyncLockResponse, resp_ctrl, 0);
    }
    case kMsgAsyncLockInfo: {
        std::uint8_t excl = 0;
        std::uint32_t num_locks = 0;
        {
            std::lock_guard<std::mutex> lock(sessions_mu_);
            excl = (exclusive_lock_sid_ != 0) ? 1 : 0;
            const std::size_t excl_extra =
                (exclusive_lock_sid_ != 0 && !shared_lock_holders_.contains(exclusive_lock_sid_))
                    ? 1u
                    : 0u;
            num_locks = static_cast<std::uint32_t>(shared_lock_holders_.size() + excl_extra);
        }
        return send_async_frame(sess, kMsgAsyncLockInfoResponse, excl, num_locks);
    }
    case kMsgAsyncDeviceClear:
        return handle_async_device_clear_msg(bound_sid, sess);
    case kMsgAsyncStatusQuery: {
        std::string target_inst;
        {
            std::lock_guard<std::mutex> lock(sess.mu);
            if ((ctrl & 0x01u) != 0u) sess.rmt_pending = false;
            target_inst = sess.inst_id;
        }
        return send_async_frame(sess, kMsgAsyncStatusResponse,
                                router_.read_serial_poll_stb(target_inst), 0);
    }
    case kMsgAsyncRemoteLocalControl:
        if (ctrl > 6u) return send_async_frame(sess, kMsgError, kErrUnrecognizedControlCode, 0);
        return send_async_frame(sess, kMsgAsyncRemoteLocalResponse, 0, 0);
    default:
        return false;
    }
}

bool HislipServer::execute_sync_data_end(std::intptr_t client_fd,
                                         std::uint32_t param,
                                         const std::string& payload,
                                         std::uint16_t bound_sid,
                                         std::uint64_t arrival_epoch,
                                         SessionState& sess) {
    std::string full_line;
    std::string target_inst;
    std::uint64_t clear_epoch_before = 0;
    bool overflow = false;
    bool cleared_before_exec = false;
    {
        std::lock_guard<std::mutex> lock(sess.mu);
        if (sess.awaiting_device_clear_complete ||
            sess.clear_epoch.load(std::memory_order_acquire) != arrival_epoch) {
            clear_pending_data_locked(sess);
            cleared_before_exec = true;
        } else if (sess.pending_data.size() + payload.size() > kMaxPayloadBytes) {
            overflow = true;
        } else {
            full_line = take_pending_data_locked(sess);
            full_line.append(payload);
            target_inst = sess.inst_id;
            clear_epoch_before = sess.clear_epoch.load(std::memory_order_acquire);
        }
    }
    if (cleared_before_exec) return true;
    if (overflow) {
        reject_and_drain_socket(client_fd, kMsgError, kErrMessageTooLarge);
        return false;
    }

    const auto resp = execute_multiline_scpi(router_, full_line, target_inst);
    if (sess.clear_epoch.load(std::memory_order_acquire) != clear_epoch_before) {
        bool can_touch_device = false;
        {
            std::lock_guard<std::mutex> lock(sessions_mu_);
            can_touch_device = has_lock_access_locked(bound_sid);
        }
        if (can_touch_device) (void)router_.execute_line("VSG:PLAY:STAT OFF", target_inst);
        return true;
    }
    if (!resp) return true;

    {
        std::lock_guard<std::mutex> lock(sess.mu);
        if (!sess.overlap_mode && !sess.awaiting_device_clear_complete &&
            sess.clear_epoch.load(std::memory_order_acquire) == clear_epoch_before) {
            sess.rmt_pending = true;
        }
    }
    const std::string wire = *resp + "\n";
    return send_hislip_data_response(client_fd, param, wire,
                                     sess.max_msg_size_bytes.load(std::memory_order_acquire));
}

bool HislipServer::handle_sync_data_msg(std::intptr_t client_fd,
                                        std::uint8_t msg_type,
                                        std::uint8_t ctrl,
                                        std::uint32_t param,
                                        const std::string& payload,
                                        std::uint16_t bound_sid,
                                        SessionState& sess,
                                        const std::atomic<bool>& running) {
    sess.sync_active.store(true, std::memory_order_release);
    if (msg_type == kMsgDeviceClearComplete) {
        const bool want_overlap = (ctrl & 0x01u) != 0u;
        {
            std::lock_guard<std::mutex> lock(sess.mu);
            clear_pending_data_locked(sess);
            sess.awaiting_device_clear_complete = false;
            sess.rmt_pending = false;
            sess.overlap_mode = want_overlap;
        }
        return send_hislip_frame(client_fd, kMsgDeviceClearAcknowledge, want_overlap ? 1u : 0u, 0);
    }
    {
        std::lock_guard<std::mutex> lock(sess.mu);
        if (sess.awaiting_device_clear_complete) return true;
    }

    const std::uint64_t arrival_epoch = sess.clear_epoch.load(std::memory_order_acquire);
    bool cleared_during_wait = false;
    bool in_flight_acquired = false;
    if (!wait_for_lock_access(bound_sid, client_fd, arrival_epoch, sess, running,
                              cleared_during_wait, in_flight_acquired)) {
        return false;
    }
    SyncInFlightReleaseGuard in_flight_guard{sessions_mu_, lock_cv_, sess.sync_in_flight,
                                             in_flight_acquired};
    if (cleared_during_wait) return true;

    bool interrupted = false;
    bool discard_now = false;
    std::string target_inst;
    {
        std::lock_guard<std::mutex> lock(sess.mu);
        if (sess.awaiting_device_clear_complete ||
            sess.clear_epoch.load(std::memory_order_acquire) != arrival_epoch) {
            clear_pending_data_locked(sess);
            discard_now = true;
        } else if (!sess.overlap_mode) {
            if ((ctrl & 0x01u) != 0u) sess.rmt_pending = false;
            else if (sess.rmt_pending) {
                sess.rmt_pending = false;
                interrupted = true;
                target_inst = sess.inst_id;
            }
        }
    }
    if (discard_now) return true;
    if (interrupted) router_.report_protocol_error(target_inst, -410, "Query INTERRUPTED");
    if (msg_type == kMsgTrigger) return true;

    if (msg_type == kMsgData) {
        bool overflow = false;
        {
            std::lock_guard<std::mutex> lock(sess.mu);
            if (sess.awaiting_device_clear_complete ||
                sess.clear_epoch.load(std::memory_order_acquire) != arrival_epoch) {
                return true;
            }
            overflow = !try_append_pending_data_locked(sess, payload);
        }
        if (overflow) {
            reject_and_drain_socket(client_fd, kMsgError, kErrMessageTooLarge);
            return false;
        }
        return true;
    }
    return execute_sync_data_end(client_fd, param, payload, bound_sid, arrival_epoch, sess);
}

bool HislipServer::dispatch_client_frame(std::intptr_t client_fd,
                                         std::uint8_t msg_type,
                                         std::uint8_t ctrl,
                                         std::uint32_t param,
                                         const std::string& payload,
                                         ChannelRole& role,
                                         std::uint16_t& bound_sid,
                                         std::shared_ptr<SessionState>& sess,
                                         const std::atomic<bool>& running) {
    if (msg_type == kMsgInitialize) {
        return handle_initialize_msg(client_fd, param, payload, role, bound_sid, sess);
    }
    if (msg_type == kMsgAsyncInitialize) {
        return handle_async_initialize_msg(client_fd, param, role, bound_sid, sess);
    }
    if (is_async_control_msg_type(msg_type)) {
        if (role != ChannelRole::Async || !sess) {
            reject_client_socket(client_fd, role, sess, kMsgFatalError, kFatalChannelsNotInitialized);
            return false;
        }
        return handle_async_control_msg(client_fd, msg_type, ctrl, param, payload, bound_sid,
                                        *sess, running);
    }
    if (is_sync_data_msg_type(msg_type)) {
        if (role != ChannelRole::Sync || !sess) {
            reject_client_socket(client_fd, role, sess, kMsgFatalError, kFatalChannelsNotInitialized);
            return false;
        }
        return handle_sync_data_msg(client_fd, msg_type, ctrl, param, payload, bound_sid, *sess,
                                    running);
    }
    const std::uint8_t err_code =
        (msg_type >= 128) ? kErrUnrecognizedVendorMsg : kErrUnrecognizedMsgType;
    if (role == ChannelRole::Async && sess) return send_async_frame(*sess, kMsgError, err_code, 0);
    return send_hislip_frame(client_fd, kMsgError, err_code, 0);
}

bool HislipServer::can_continue_after_header_timeout(
    bool initialized,
    bool unpaired_idle_sync,
    const std::shared_ptr<SessionState>& sess,
    const std::atomic<bool>& running,
    std::chrono::steady_clock::time_point& last_activity) const noexcept {
    if (!initialized || !sess || !running.load(std::memory_order_acquire) ||
        sess->peer_closed.load(std::memory_order_acquire)) {
        return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (sess->active_ops.load(std::memory_order_acquire) > 0) {
        last_activity = now;
        return true;
    }
    const auto shared_act =
        hislip_steady_from_ns(sess->last_activity_steady_ns.load(std::memory_order_acquire));
    last_activity = std::max(last_activity, shared_act);
    const int idle_ms = std::max(100, idle_timeout_ms_.load(std::memory_order_acquire));
    const bool upgraded = unpaired_idle_sync && sess->async_bound.load(std::memory_order_acquire);
    return (upgraded || !unpaired_idle_sync) &&
           (last_activity + std::chrono::milliseconds(idle_ms) > now);
}

bool HislipServer::process_client_header(std::intptr_t client_fd,
                                         const std::uint8_t* hdr,
                                         bool initialized,
                                         std::chrono::steady_clock::time_point hs_deadline,
                                         ChannelRole& role,
                                         std::uint16_t& bound_sid,
                                         std::shared_ptr<SessionState>& sess,
                                         const std::atomic<bool>& running) {
    if (hdr[0] != 'H' || hdr[1] != 'S') {
        reject_client_socket(client_fd, role, sess, kMsgFatalError, kFatalPoorlyFormedHeader);
        return false;
    }
    const std::uint8_t msg_type = hdr[2], ctrl = hdr[3];
    const std::uint32_t param = read_be32(hdr + 4);
    const std::uint64_t plen_bytes = read_be64(hdr + 8);
    if (!initialized && msg_type != kMsgInitialize && msg_type != kMsgAsyncInitialize) {
        reject_client_socket(client_fd, role, sess, kMsgFatalError, kFatalChannelsNotInitialized);
        return false;
    }
    if (!validate_payload_length(msg_type, plen_bytes)) {
        const bool too_large =
            (msg_type == kMsgData || msg_type == kMsgDataEnd) && plen_bytes > kMaxPayloadBytes;
        reject_client_socket(client_fd, role, sess, too_large ? kMsgError : kMsgFatalError,
                             too_large ? kErrMessageTooLarge : kFatalPoorlyFormedHeader);
        return false;
    }
    std::string payload;
    if (!recv_hislip_payload_chunked(client_fd, plen_bytes, payload, initialized, hs_deadline)) {
        return false;
    }
    return dispatch_client_frame(client_fd, msg_type, ctrl, param, payload, role, bound_sid, sess,
                                 running);
}

void HislipServer::handle_client(std::intptr_t client_fd, const std::atomic<bool>& running) {
    ChannelRole role = ChannelRole::Uninitialized;
    std::uint16_t bound_sid = 0;
    std::shared_ptr<SessionState> sess;
    struct SessionGuard {
        HislipServer& srv;
        ChannelRole& r;
        std::uint16_t& sid;
        std::shared_ptr<SessionState>& s;
        ~SessionGuard() { srv.release_bound_session(r, sid, s); }
    } guard{*this, role, bound_sid, sess};

    const int hs_ms = std::max(10, handshake_timeout_ms_.load(std::memory_order_acquire));
    const auto hs_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(hs_ms);
    auto last_activity = std::chrono::steady_clock::now();

    while (running.load(std::memory_order_acquire)) {
        std::array<std::uint8_t, kHeaderBytes> hdr{};
        const bool initialized = (role != ChannelRole::Uninitialized && sess != nullptr);
        const std::atomic<bool>* peer_closed = initialized ? &sess->peer_closed : nullptr;

        auto phase_deadline = hs_deadline;
        bool unpaired_idle_sync = false;
        if (initialized) {
            last_activity = std::max(
                last_activity,
                hislip_steady_from_ns(sess->last_activity_steady_ns.load(std::memory_order_acquire)));
            const int idle_ms = std::max(100, idle_timeout_ms_.load(std::memory_order_acquire));
            unpaired_idle_sync = (role == ChannelRole::Sync &&
                                  !sess->async_bound.load(std::memory_order_acquire) &&
                                  !sess->sync_active.load(std::memory_order_acquire));
            const int limit_ms =
                unpaired_idle_sync ? std::min(idle_ms, std::max(hs_ms * 10, 2000)) : idle_ms;
            phase_deadline = last_activity + std::chrono::milliseconds(limit_ms);
        }

        const auto hdr_st =
            recv_hislip_header(client_fd, hdr, running, phase_deadline, peer_closed, initialized);
        if (hdr_st == RecvHeaderStatus::ClosedOrError) break;
        if (hdr_st == RecvHeaderStatus::Timeout) {
            if (can_continue_after_header_timeout(initialized, unpaired_idle_sync, sess, running,
                                                  last_activity)) {
                continue;
            }
            break;
        }
        last_activity = std::chrono::steady_clock::now();
        HislipActiveOpGuard op_guard(sess);
        if (sess) sess->last_activity_steady_ns.store(hislip_steady_now_ns(), std::memory_order_release);
        if (!process_client_header(client_fd, hdr.data(), initialized, hs_deadline, role, bound_sid,
                                   sess, running)) {
            return;
        }
        last_activity = std::chrono::steady_clock::now();
        if (sess) sess->last_activity_steady_ns.store(hislip_steady_now_ns(), std::memory_order_release);
    }
}

} // namespace astrolabe::scpi
