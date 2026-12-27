#include "hislip_session_state.hpp"

#include <astrolabe/scpi/managed_tcp_listener.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::scpi {

using namespace hislip_detail;

bool HislipServer::send_async_frame(SessionState& sess,
                                    std::uint8_t msg_type,
                                    std::uint8_t ctrl,
                                    std::uint32_t param,
                                    const void* payload,
                                    std::uint64_t len) noexcept {
    std::lock_guard<std::mutex> lock(sess.async_write_mu);
    if (sess.async_write_fd < 0) return false;
    return send_hislip_frame(sess.async_write_fd, msg_type, ctrl, param, payload, len);
}

void HislipServer::on_srq(std::string_view inst_id, std::uint8_t stb) {
    if (stopping_.load(std::memory_order_acquire)) return;
    std::vector<std::shared_ptr<SessionState>> targets;
    {
        std::lock_guard<std::mutex> lock(sessions_mu_);
        targets.reserve(sessions_.size());
        for (const auto& [_, sess] : sessions_) {
            if (sess && sess->async_bound.load(std::memory_order_acquire) &&
                !sess->peer_closed.load(std::memory_order_acquire)) {
                targets.push_back(sess);
            }
        }
    }
    const auto srq_stb = static_cast<std::uint8_t>(stb | 0x40u);
    for (const auto& sess : targets) {
        std::string sess_inst;
        {
            std::lock_guard<std::mutex> lock(sess->mu);
            sess_inst = sess->inst_id;
        }
        if (sess_inst != inst_id) continue;
        std::lock_guard<std::mutex> wr_lock(sess->async_write_mu);
        if (sess->async_write_fd >= 0 && !sess->peer_closed.load(std::memory_order_acquire) &&
            !stopping_.load(std::memory_order_acquire)) {
            (void)send_hislip_frame(sess->async_write_fd, kMsgAsyncServiceRequest, srq_stb, 0);
        }
    }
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
    try {
        sess.pending_data.append(chunk);
    } catch (...) {
        total_pending_bytes_.fetch_sub(chunk.size(), std::memory_order_acq_rel);
        throw;
    }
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

void HislipServer::release_session_locks_locked(std::uint16_t sid) noexcept {
    bool changed = false;
    if (exclusive_lock_sid_ == sid) {
        exclusive_lock_sid_ = 0;
        exclusive_lock_depth_ = 0;
        changed = true;
    }
    if (shared_lock_holders_.erase(sid) > 0) {
        if (shared_lock_holders_.empty()) shared_lock_key_.clear();
        changed = true;
    }
    if (changed) lock_cv_.notify_all();
}

bool HislipServer::has_lock_access_locked(std::uint16_t sid) const noexcept {
    if (exclusive_lock_sid_ != 0 && exclusive_lock_sid_ != sid) return false;
    if (!shared_lock_holders_.empty() && !shared_lock_holders_.contains(sid)) return false;
    return true;
}

bool HislipServer::wait_for_lock_access(std::uint16_t sid,
                                        std::intptr_t client_fd,
                                        std::uint64_t arrival_epoch,
                                        SessionState& sess,
                                        const std::atomic<bool>& running,
                                        bool& cleared_out,
                                        bool& in_flight_acquired_out) {
    cleared_out = false;
    in_flight_acquired_out = false;
    const int idle_ms = std::max(100, idle_timeout_ms_.load(std::memory_order_acquire));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(idle_ms);
    std::unique_lock<std::mutex> lock(sessions_mu_);
    while (!has_lock_access_locked(sid)) {
        if (sess.clear_epoch.load(std::memory_order_acquire) != arrival_epoch) {
            cleared_out = true;
            return true;
        }
        if (stopping_.load(std::memory_order_acquire) ||
            !running.load(std::memory_order_acquire) ||
            sess.peer_closed.load(std::memory_order_acquire) ||
            std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        lock_cv_.wait_for(lock, std::chrono::milliseconds(50));
        lock.unlock();
        const bool sock_dead = detail::is_socket_peer_closed(client_fd);
        lock.lock();
        if (sock_dead) return false;
    }
    if (sess.clear_epoch.load(std::memory_order_acquire) != arrival_epoch) {
        cleared_out = true;
        return true;
    }
    if (stopping_.load(std::memory_order_acquire) ||
        !running.load(std::memory_order_acquire) ||
        sess.peer_closed.load(std::memory_order_acquire)) {
        return false;
    }
    // Atomically mark Sync command in-flight under sessions_mu_ before releasing lock so
    // concurrent AsyncLock unlock/exclusive-grant cannot race in between.
    ++sess.sync_in_flight;
    in_flight_acquired_out = true;
    return true;
}

std::uint8_t HislipServer::unlock_session_once_locked(std::uint16_t sid) {
    if (exclusive_lock_sid_ == sid && exclusive_lock_depth_ > 0) {
        if (--exclusive_lock_depth_ == 0) {
            exclusive_lock_sid_ = 0;
            lock_cv_.notify_all();
        }
        return 1;
    }
    if (auto it = shared_lock_holders_.find(sid);
        it != shared_lock_holders_.end() && it->second > 0) {
        if (--it->second == 0) {
            shared_lock_holders_.erase(it);
            if (shared_lock_holders_.empty()) shared_lock_key_.clear();
            lock_cv_.notify_all();
        }
        return 2;
    }
    return 3;
}

namespace {

void wait_sync_in_flight_locked(std::unique_lock<std::mutex>& lock,
                                std::condition_variable& cv,
                                std::intptr_t client_fd,
                                const std::uint32_t& sync_in_flight,
                                const std::atomic<bool>& peer_closed,
                                const std::atomic<bool>& running,
                                const std::atomic<bool>& stopping) {
    // IVI-6.1 §3.1.3 / §6.6.1: wait until in-flight Sync commands on this session finish
    // before releasing the VISA lock so another session cannot race the active command.
    while (sync_in_flight > 0 && running.load(std::memory_order_acquire) &&
           !stopping.load(std::memory_order_acquire) &&
           !peer_closed.load(std::memory_order_acquire)) {
        cv.wait_for(lock, std::chrono::milliseconds(50));
        lock.unlock();
        const bool sock_dead = detail::is_socket_peer_closed(client_fd);
        lock.lock();
        if (sock_dead) break;
    }
}

template <typename SessionsMapT>
[[nodiscard]] bool can_grant_visa_lock_locked(
    std::uint16_t sid,
    const std::string& key,
    std::uint16_t exclusive_lock_sid,
    const std::string& shared_lock_key,
    const std::unordered_map<std::uint16_t, std::uint32_t>& shared_lock_holders,
    const SessionsMapT& sessions) noexcept {
    const bool want_shared = !key.empty();
    if (exclusive_lock_sid != 0 && exclusive_lock_sid != sid) return false;
    if (!want_shared) {
        if (!shared_lock_holders.empty() &&
            !(shared_lock_holders.size() == 1 && shared_lock_holders.contains(sid))) {
            return false;
        }
        for (const auto& [osid, osess] : sessions) {
            if (osid != sid && osess && osess->sync_in_flight > 0) return false;
        }
        return true;
    }
    if (!shared_lock_holders.empty() && shared_lock_key != key) return false;
    for (const auto& [osid, osess] : sessions) {
        if (osid != sid && !shared_lock_holders.contains(osid) && osess &&
            osess->sync_in_flight > 0) {
            return false;
        }
    }
    return true;
}

} // namespace

std::uint8_t HislipServer::handle_lock_request(std::uint16_t sid,
                                               std::intptr_t client_fd,
                                               std::uint8_t ctrl,
                                               std::uint32_t timeout_ms,
                                               const std::string& key,
                                               const SessionState& sess,
                                               const std::atomic<bool>& running) {
    std::unique_lock<std::mutex> lock(sessions_mu_);
    if (ctrl == 0) {
        wait_sync_in_flight_locked(lock, lock_cv_, client_fd, sess.sync_in_flight,
                                   sess.peer_closed, running, stopping_);
        // If Async exited early (disconnect/shutdown) while Sync is still running, keep the lock
        // held until Sync's release_bound_session tears down cleanly.
        if (sess.sync_in_flight > 0) return 0;
        return unlock_session_once_locked(sid);
    }
    if (ctrl != 1) return 3;

    const bool want_shared = !key.empty();
    const bool infinite = (timeout_ms == 0xFFFFFFFFu);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!can_grant_visa_lock_locked(sid, key, exclusive_lock_sid_, shared_lock_key_,
                                       shared_lock_holders_, sessions_)) {
        if (timeout_ms == 0 || !running.load(std::memory_order_acquire) ||
            stopping_.load(std::memory_order_acquire) ||
            sess.peer_closed.load(std::memory_order_acquire)) {
            return 0;
        }
        const auto now = std::chrono::steady_clock::now();
        if (!infinite && now >= deadline) return 0;
        const auto wait_slice =
            infinite
                ? std::chrono::milliseconds(50)
                : std::clamp(
                      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now),
                      std::chrono::milliseconds(1), std::chrono::milliseconds(50));
        lock_cv_.wait_for(lock, wait_slice);
        lock.unlock();
        const bool sock_dead = detail::is_socket_peer_closed(client_fd);
        lock.lock();
        if (sock_dead) return 0;
    }
    if (!running.load(std::memory_order_acquire) ||
        stopping_.load(std::memory_order_acquire) ||
        sess.peer_closed.load(std::memory_order_acquire)) {
        return 0;
    }

    if (!want_shared) {
        exclusive_lock_sid_ = sid;
        ++exclusive_lock_depth_;
    } else {
        shared_lock_key_ = key;
        ++shared_lock_holders_[sid];
    }
    return 1;
}

void HislipServer::release_bound_session(ChannelRole& role,
                                         std::uint16_t& bound_sid,
                                         std::shared_ptr<SessionState>& sess) noexcept {
    if (bound_sid == 0 || !sess) return;
    bool erase_pending = false;
    {
        std::lock_guard<std::mutex> lock(sessions_mu_);
        sess->peer_closed.store(true, std::memory_order_release);
        auto it = sessions_.find(bound_sid);
        if (it != sessions_.end() && it->second == sess) {
            if (role == ChannelRole::Sync) {
                sess->sync_fd = -1;
                if (sess->async_fd >= 0) detail::shutdown_socket_fd(sess->async_fd);
            } else if (role == ChannelRole::Async) {
                sess->async_bound.store(false, std::memory_order_release);
                sess->async_fd = -1;
                if (sess->sync_fd >= 0) detail::shutdown_socket_fd(sess->sync_fd);
            }
            if (sess->active_refs > 0) --sess->active_refs;
            // Release VISA locks only once the Sync command channel is gone (or all refs hit 0),
            // never while an in-flight Sync command is still executing after an Async drop.
            if (role == ChannelRole::Sync || sess->active_refs == 0) {
                release_session_locks_locked(bound_sid);
            }
            if (sess->active_refs == 0) {
                sessions_.erase(it);
                erase_pending = true;
            }
        } else if (role == ChannelRole::Sync) {
            release_session_locks_locked(bound_sid);
        }
        lock_cv_.notify_all();
    }
    if (role == ChannelRole::Async) {
        // Clear async_write_fd under async_write_mu before ManagedTcpListener closes client_fd
        // so concurrent SRQ notifications can never write to a closed or reused descriptor.
        std::lock_guard<std::mutex> wr_lock(sess->async_write_mu);
        sess->async_write_fd = -1;
    }
    if (erase_pending) {
        std::lock_guard<std::mutex> data_lock(sess->mu);
        clear_pending_data_locked(*sess);
    }
    bound_sid = 0;
    sess.reset();
    role = ChannelRole::Uninitialized;
}

void HislipServer::reject_client_socket(std::intptr_t client_fd,
                                        ChannelRole role,
                                        const std::shared_ptr<SessionState>& sess,
                                        std::uint8_t msg_type,
                                        std::uint8_t ctrl_code) noexcept {
    if (role == ChannelRole::Async && sess) {
        {
            std::lock_guard<std::mutex> wr_lock(sess->async_write_mu);
            const std::intptr_t fd = (sess->async_write_fd >= 0) ? sess->async_write_fd : client_fd;
            (void)send_hislip_frame(fd, msg_type, ctrl_code, 0);
            detail::shutdown_socket_write(fd);
            sess->async_write_fd = -1;
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(25);
        std::array<std::uint8_t, 256> scratch{};
        for (int i = 0; i < 16; ++i) {
            const int rem_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    deadline - std::chrono::steady_clock::now())
                    .count());
            if (rem_ms <= 0) break;
            if (detail::recv_some_bytes_timeout(client_fd, scratch.data(), scratch.size(), rem_ms) <= 0) {
                break;
            }
        }
        return;
    }
    reject_and_drain_socket(client_fd, msg_type, ctrl_code);
}

bool HislipServer::handle_initialize_msg(std::intptr_t client_fd,
                                         std::uint32_t param,
                                         std::string_view payload,
                                         ChannelRole& role,
                                         std::uint16_t& bound_sid,
                                         std::shared_ptr<SessionState>& sess) {
    if (role != ChannelRole::Uninitialized) {
        reject_client_socket(client_fd, role, sess, kMsgFatalError, kFatalInvalidInitSequence);
        return false;
    }
    const auto resolved_inst = resolve_subaddress_inst(router_, payload);
    if (!resolved_inst) {
        reject_and_drain_socket(client_fd, kMsgFatalError, kFatalInvalidInitSequence);
        return false;
    }

    auto created = std::make_shared<SessionState>();
    created->inst_id = *resolved_inst;
    created->overlap_mode = true;
    created->last_activity_steady_ns.store(hislip_steady_now_ns(), std::memory_order_release);
    created->active_refs = 1;
    created->sync_fd = client_fd;
    std::uint16_t sid = 0;
    bool pool_full = false;
    {
        std::lock_guard<std::mutex> lock(sessions_mu_);
        if (sessions_.size() >= kMaxSyncSessions) {
            pool_full = true;
        } else {
            do {
                sid = next_session_id_.fetch_add(1, std::memory_order_relaxed);
            } while (sid == 0 || sessions_.contains(sid));
            sessions_[sid] = created;
        }
    }
    if (pool_full) {
        reject_and_drain_socket(client_fd, kMsgFatalError, kFatalMaxClientsExceeded);
        return false;
    }
    bound_sid = sid;
    sess = std::move(created);
    role = ChannelRole::Sync;
    const auto client_ver = static_cast<std::uint16_t>((param >> 16) & 0xFFFFu);
    const std::uint16_t neg_ver = (client_ver == 0 || client_ver >= 0x0101u) ? 0x0101u : 0x0100u;
    // Advertise Overlap mode (ctrl = 1) on InitializeResponse; clients switch to Synchronized mode
    // via DeviceClearComplete(ctrl = 0) per IVI-6.1 §3.1.4 & §6.7.
    return send_hislip_frame(client_fd, kMsgInitializeResponse, 1,
                             (static_cast<std::uint32_t>(neg_ver) << 16) | sid);
}

bool HislipServer::handle_async_initialize_msg(std::intptr_t client_fd,
                                               std::uint32_t param,
                                               ChannelRole& role,
                                               std::uint16_t& bound_sid,
                                               std::shared_ptr<SessionState>& sess) {
    if (role != ChannelRole::Uninitialized) {
        reject_client_socket(client_fd, role, sess, kMsgFatalError, kFatalInvalidInitSequence);
        return false;
    }
    const auto req_sid = static_cast<std::uint16_t>(param & 0xFFFFu);
    if (req_sid == 0) {
        reject_and_drain_socket(client_fd, kMsgFatalError, kFatalInvalidInitSequence);
        return false;
    }
    bool invalid_sid = false;
    {
        std::lock_guard<std::mutex> lock(sessions_mu_);
        auto it = sessions_.find(req_sid);
        if (it == sessions_.end() || it->second->async_fd >= 0 ||
            it->second->peer_closed.load(std::memory_order_acquire)) {
            invalid_sid = true;
        } else {
            it->second->async_fd = client_fd;
            it->second->last_activity_steady_ns.store(hislip_steady_now_ns(),
                                                      std::memory_order_release);
            ++it->second->active_refs;
            bound_sid = req_sid;
            sess = it->second;
            role = ChannelRole::Async;
        }
    }
    if (invalid_sid) {
        reject_and_drain_socket(client_fd, kMsgFatalError, kFatalInvalidInitSequence);
        return false;
    }
    {
        std::lock_guard<std::mutex> wr_lock(sess->async_write_mu);
        sess->async_write_fd = client_fd;
        if (!send_hislip_frame(client_fd, kMsgAsyncInitializeResponse, 0, 0x00004153u)) {
            sess->async_write_fd = -1;
            return false;
        }
    }
    // Publish async_bound only after AsyncInitializeResponse is written so no SRQ precedes it.
    sess->async_bound.store(true, std::memory_order_release);
    return true;
}

} // namespace astrolabe::scpi
