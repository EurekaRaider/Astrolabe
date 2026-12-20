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

namespace astrolabe::scpi {

using namespace hislip_detail;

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
                                        const SessionState& sess,
                                        const std::atomic<bool>& running,
                                        bool& cleared_out) {
    cleared_out = false;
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
    return !stopping_.load(std::memory_order_acquire) &&
           running.load(std::memory_order_acquire) &&
           !sess.peer_closed.load(std::memory_order_acquire);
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

std::uint8_t HislipServer::handle_lock_request(std::uint16_t sid,
                                               std::uint8_t ctrl,
                                               std::uint32_t timeout_ms,
                                               const std::string& key,
                                               const SessionState& sess,
                                               const std::atomic<bool>& running) {
    std::unique_lock<std::mutex> lock(sessions_mu_);
    if (ctrl == 0) return unlock_session_once_locked(sid);
    if (ctrl != 1) return 3;

    const bool want_shared = !key.empty();
    if (want_shared && exclusive_lock_sid_ == sid) return 3;

    auto can_grant = [&]() noexcept -> bool {
        if (!want_shared) {
            const bool excl_ok = (exclusive_lock_sid_ == 0 || exclusive_lock_sid_ == sid);
            const bool sh_ok = shared_lock_holders_.empty() ||
                               (shared_lock_holders_.size() == 1 &&
                                shared_lock_holders_.contains(sid));
            return excl_ok && sh_ok;
        }
        return (exclusive_lock_sid_ == 0) &&
               (shared_lock_holders_.empty() || shared_lock_key_ == key);
    };

    const bool infinite = (timeout_ms == 0xFFFFFFFFu);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!can_grant()) {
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
    if (erase_pending) {
        std::lock_guard<std::mutex> data_lock(sess->mu);
        clear_pending_data_locked(*sess);
    }
    bound_sid = 0;
    sess.reset();
    role = ChannelRole::Uninitialized;
}

bool HislipServer::handle_initialize_msg(std::intptr_t client_fd,
                                         std::uint32_t param,
                                         std::string_view payload,
                                         ChannelRole& role,
                                         std::uint16_t& bound_sid,
                                         std::shared_ptr<SessionState>& sess) {
    if (role != ChannelRole::Uninitialized) {
        reject_and_drain_socket(client_fd, kMsgFatalError, kFatalInvalidInitSequence);
        return false;
    }
    const auto resolved_inst = resolve_subaddress_inst(router_, payload);
    if (!resolved_inst) {
        reject_and_drain_socket(client_fd, kMsgFatalError, kFatalInvalidInitSequence);
        return false;
    }

    auto created = std::make_shared<SessionState>();
    created->inst_id = *resolved_inst;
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
    return send_hislip_frame(client_fd, kMsgInitializeResponse, 0,
                             (static_cast<std::uint32_t>(neg_ver) << 16) | sid);
}

bool HislipServer::handle_async_initialize_msg(std::intptr_t client_fd,
                                               std::uint32_t param,
                                               ChannelRole& role,
                                               std::uint16_t& bound_sid,
                                               std::shared_ptr<SessionState>& sess) {
    if (role != ChannelRole::Uninitialized) {
        reject_and_drain_socket(client_fd, kMsgFatalError, kFatalInvalidInitSequence);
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
        if (it == sessions_.end() || it->second->async_bound.load(std::memory_order_acquire) ||
            it->second->peer_closed.load(std::memory_order_acquire)) {
            invalid_sid = true;
        } else {
            it->second->async_bound.store(true, std::memory_order_release);
            it->second->async_fd = client_fd;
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
    return send_hislip_frame(client_fd, kMsgAsyncInitializeResponse, 0, 0x00004153u);
}

} // namespace astrolabe::scpi
