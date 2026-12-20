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
                                            std::atomic<std::uint64_t>& max_msg_out) {
    if (payload.size() != 8) {
        reject_and_drain_socket(client_fd, kMsgFatalError, kFatalPoorlyFormedHeader);
        return false;
    }
    const std::uint64_t client_max =
        read_be64(reinterpret_cast<const std::uint8_t*>(payload.data()));
    max_msg_out.store(std::clamp<std::uint64_t>(client_max, kMinMaxMsgSizeBytes, kMaxPayloadBytes),
                      std::memory_order_release);
    std::array<std::uint8_t, 8> sz{};
    write_be64(sz.data(), kMaxPayloadBytes);
    return send_hislip_frame(client_fd, kMsgAsyncMaxMsgSizeResponse, 0, 0, sz.data(), 8);
}

void reject_invalid_payload_len(std::intptr_t client_fd,
                                std::uint8_t msg_type,
                                std::uint64_t plen_bytes) noexcept {
    const bool too_large =
        (msg_type == kMsgData || msg_type == kMsgDataEnd) && plen_bytes > kMaxPayloadBytes;
    reject_and_drain_socket(client_fd, too_large ? kMsgError : kMsgFatalError,
                            too_large ? kErrMessageTooLarge : kFatalPoorlyFormedHeader);
}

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
    return listener_->start([this](std::intptr_t client_fd, const std::atomic<bool>& running) {
        handle_client(client_fd, running);
    });
}

void HislipServer::stop() {
    stopping_.store(true, std::memory_order_release);
    lock_cv_.notify_all();
    if (listener_) listener_->stop();
    std::lock_guard<std::mutex> lock(sessions_mu_);
    sessions_.clear();
    total_pending_bytes_.store(0, std::memory_order_release);
    exclusive_lock_sid_ = 0;
    exclusive_lock_depth_ = 0;
    shared_lock_key_.clear();
    shared_lock_holders_.clear();
}

bool HislipServer::try_append_pending_data_locked(SessionState& sess, std::string_view chunk) {
    if (chunk.empty()) return true;
    if (sess.pending_data.size() + chunk.size() > kMaxPayloadBytes) return false;
    std::uint64_t cur = total_pending_bytes_.load(std::memory_order_relaxed);
    while (true) {
        if (cur + chunk.size() > kMaxTotalPendingBytes) return false;
        if (total_pending_bytes_.compare_exchange_weak(cur, cur + chunk.size(),
                                                       std::memory_order_acq_rel,
                                                       std::memory_order_relaxed)) {
            break;
        }
    }
    sess.pending_data.append(chunk);
    return true;
}

void HislipServer::clear_pending_data_locked(SessionState& sess) noexcept {
    const std::uint64_t old_bytes = sess.pending_data.size();
    sess.pending_data.clear();
    if (sess.pending_data.capacity() > 65536) {
        sess.pending_data.shrink_to_fit();
    }
    if (old_bytes > 0) {
        total_pending_bytes_.fetch_sub(old_bytes, std::memory_order_acq_rel);
    }
}

std::string HislipServer::take_pending_data_locked(SessionState& sess) {
    const std::uint64_t old_bytes = sess.pending_data.size();
    std::string out = std::move(sess.pending_data);
    sess.pending_data.clear();
    if (old_bytes > 0) {
        total_pending_bytes_.fetch_sub(old_bytes, std::memory_order_acq_rel);
    }
    return out;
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
        return reply_async_max_msg_size(client_fd, payload, sess.max_msg_size_bytes);
    case kMsgAsyncLock: {
        const std::uint8_t resp_ctrl =
            handle_lock_request(bound_sid, ctrl, param, payload, sess, running);
        return send_hislip_frame(client_fd, kMsgAsyncLockResponse, resp_ctrl, 0);
    }
    case kMsgAsyncLockInfo: {
        std::uint8_t excl = 0;
        std::uint32_t num_shared = 0;
        {
            std::lock_guard<std::mutex> lock(sessions_mu_);
            excl = (exclusive_lock_sid_ != 0) ? 1 : 0;
            num_shared = static_cast<std::uint32_t>(shared_lock_holders_.size());
        }
        return send_hislip_frame(client_fd, kMsgAsyncLockInfoResponse, excl, num_shared);
    }
    case kMsgAsyncDeviceClear: {
        std::string target_inst;
        {
            std::lock_guard<std::mutex> lock(sess.mu);
            clear_pending_data_locked(sess);
            sess.clear_epoch.fetch_add(1, std::memory_order_acq_rel);
            target_inst = sess.inst_id;
        }
        bool can_touch_device = false;
        {
            std::lock_guard<std::mutex> lock(sessions_mu_);
            can_touch_device = has_lock_access_locked(bound_sid);
        }
        lock_cv_.notify_all();
        if (can_touch_device) {
            (void)router_.execute_line("VSG:PLAY:STAT OFF", target_inst);
        }
        return send_hislip_frame(client_fd, kMsgAsyncDeviceClearAck, 0, 0);
    }
    case kMsgAsyncStatusQuery: {
        std::string target_inst;
        {
            std::lock_guard<std::mutex> lock(sess.mu);
            target_inst = sess.inst_id;
        }
        std::uint8_t stb = router_.status_byte(target_inst);
        if (router_.has_errors(target_inst)) stb |= kStbErrorAvailableBit;
        return send_hislip_frame(client_fd, kMsgAsyncStatusResponse, stb, 0);
    }
    case kMsgAsyncRemoteLocalControl:
        if (ctrl > 6u) {
            return send_hislip_frame(client_fd, kMsgError, kErrUnrecognizedControlCode, 0);
        }
        return send_hislip_frame(client_fd, kMsgAsyncRemoteLocalResponse, 0, 0);
    default:
        return false;
    }
}

bool HislipServer::handle_sync_data_msg(std::intptr_t client_fd,
                                        std::uint8_t msg_type,
                                        std::uint32_t param,
                                        const std::string& payload,
                                        std::uint16_t bound_sid,
                                        SessionState& sess,
                                        const std::atomic<bool>& running) {
    sess.sync_active.store(true, std::memory_order_release);
    if (msg_type == kMsgDeviceClearComplete) {
        {
            std::lock_guard<std::mutex> lock(sess.mu);
            clear_pending_data_locked(sess);
        }
        return send_hislip_frame(client_fd, kMsgDeviceClearAcknowledge, 0, 0);
    }

    const std::uint64_t arrival_epoch = sess.clear_epoch.load(std::memory_order_acquire);
    bool cleared_during_wait = false;
    if (!wait_for_lock_access(bound_sid, client_fd, arrival_epoch, sess, running,
                              cleared_during_wait)) {
        return false;
    }
    if (cleared_during_wait || msg_type == kMsgTrigger) return true;

    if (msg_type == kMsgData) {
        bool overflow = false;
        {
            std::lock_guard<std::mutex> lock(sess.mu);
            if (sess.clear_epoch.load(std::memory_order_acquire) != arrival_epoch) return true;
            overflow = !try_append_pending_data_locked(sess, payload);
        }
        if (overflow) {
            reject_and_drain_socket(client_fd, kMsgError, kErrMessageTooLarge);
            return false;
        }
        return true;
    }

    std::string full_line;
    std::string target_inst;
    std::uint64_t clear_epoch_before = 0;
    bool overflow = false;
    bool cleared_before_exec = false;
    {
        std::lock_guard<std::mutex> lock(sess.mu);
        if (sess.clear_epoch.load(std::memory_order_acquire) != arrival_epoch) {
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
        (void)router_.execute_line("VSG:PLAY:STAT OFF", target_inst);
        return true;
    }
    if (!resp) return true;

    const std::string wire = *resp + "\n";
    return send_hislip_data_response(client_fd, param, wire,
                                     sess.max_msg_size_bytes.load(std::memory_order_acquire));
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
            reject_and_drain_socket(client_fd, kMsgFatalError, kFatalChannelsNotInitialized);
            return false;
        }
        return handle_async_control_msg(client_fd, msg_type, ctrl, param, payload, bound_sid,
                                        *sess, running);
    }
    if (is_sync_data_msg_type(msg_type)) {
        if (role != ChannelRole::Sync || !sess) {
            reject_and_drain_socket(client_fd, kMsgFatalError, kFatalChannelsNotInitialized);
            return false;
        }
        return handle_sync_data_msg(client_fd, msg_type, param, payload, bound_sid, *sess, running);
    }
    const std::uint8_t err_code =
        (msg_type >= 128) ? kErrUnrecognizedVendorMsg : kErrUnrecognizedMsgType;
    return send_hislip_frame(client_fd, kMsgError, err_code, 0);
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
        if (initialized) {
            const int idle_ms = std::max(100, idle_timeout_ms_.load(std::memory_order_acquire));
            const bool unpaired_idle_sync =
                (role == ChannelRole::Sync && !sess->async_bound.load(std::memory_order_acquire) &&
                 !sess->sync_active.load(std::memory_order_acquire));
            const int limit_ms =
                unpaired_idle_sync ? std::min(idle_ms, std::max(hs_ms * 10, 2000)) : idle_ms;
            phase_deadline = last_activity + std::chrono::milliseconds(limit_ms);
        }

        if (!recv_hislip_header(client_fd, hdr, running, phase_deadline, peer_closed)) break;
        last_activity = std::chrono::steady_clock::now();
        if (hdr[0] != 'H' || hdr[1] != 'S') {
            reject_and_drain_socket(client_fd, kMsgFatalError, kFatalPoorlyFormedHeader);
            break;
        }
        const std::uint8_t msg_type = hdr[2];
        const std::uint8_t ctrl = hdr[3];
        const std::uint32_t param = read_be32(hdr.data() + 4);
        const std::uint64_t plen_bytes = read_be64(hdr.data() + 8);
        if (!initialized && msg_type != kMsgInitialize && msg_type != kMsgAsyncInitialize) {
            reject_and_drain_socket(client_fd, kMsgFatalError, kFatalChannelsNotInitialized);
            return;
        }
        if (!validate_payload_length(msg_type, plen_bytes)) {
            reject_invalid_payload_len(client_fd, msg_type, plen_bytes);
            return;
        }
        std::string payload;
        if (!recv_hislip_payload_chunked(client_fd, plen_bytes, payload, initialized, hs_deadline)) {
            break;
        }
        if (!dispatch_client_frame(client_fd, msg_type, ctrl, param, payload, role, bound_sid, sess,
                                   running)) {
            return;
        }
    }
}

} // namespace astrolabe::scpi
