#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/hislip_server.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <limits>

namespace astrolabe::scpi {

struct HislipServer::SessionState {
    // Guards pending_data and inst_id between Sync and Async channel threads.
    std::mutex mu;
    std::string inst_id{"GLOBAL"};
    std::string pending_data;
    // Monotonically incremented on AsyncDeviceClear to catch concurrent VSG:PLAY:STAT ON races.
    std::atomic<std::uint64_t> clear_epoch{0};
    // Set when the Sync channel closes so a paired Async channel wakes and exits promptly.
    std::atomic<bool> sync_closed{false};
    // Guarded by HislipServer::sessions_mu_.
    std::uint32_t active_refs{0};
    bool async_bound{false};
    std::intptr_t async_fd{-1};
};

namespace {

// IVI-6.1 HiSLIP 1.1 Message Types
constexpr std::uint8_t kMsgInitialize = 0;
constexpr std::uint8_t kMsgInitializeResponse = 1;
constexpr std::uint8_t kMsgFatalError = 2;
constexpr std::uint8_t kMsgError = 3;
constexpr std::uint8_t kMsgDeviceClearComplete = 4;
constexpr std::uint8_t kMsgDeviceClearAcknowledge = 5;
constexpr std::uint8_t kMsgData = 6;
constexpr std::uint8_t kMsgDataEnd = 7;
constexpr std::uint8_t kMsgTrigger = 8;
constexpr std::uint8_t kMsgAsyncLock = 10;
constexpr std::uint8_t kMsgAsyncLockResponse = 11;
constexpr std::uint8_t kMsgAsyncLockInfo = 12;
constexpr std::uint8_t kMsgAsyncLockInfoResponse = 13;
constexpr std::uint8_t kMsgAsyncInitialize = 16;
constexpr std::uint8_t kMsgAsyncInitializeResponse = 17;
constexpr std::uint8_t kMsgAsyncMaxMsgSize = 18;
constexpr std::uint8_t kMsgAsyncMaxMsgSizeResponse = 19;
constexpr std::uint8_t kMsgAsyncDeviceClear = 20;
constexpr std::uint8_t kMsgAsyncDeviceClearAck = 21;
constexpr std::uint8_t kMsgAsyncStatusQuery = 22;
constexpr std::uint8_t kMsgAsyncStatusResponse = 23;
constexpr std::uint8_t kMsgAsyncRemoteLocalControl = 24;
constexpr std::uint8_t kMsgAsyncRemoteLocalResponse = 25;

constexpr std::uint64_t kMaxPayload = 16ULL * 1024ULL * 1024ULL;
constexpr std::size_t kMaxSyncSessions = 64;
constexpr std::size_t kMaxTotalConnections = kMaxSyncSessions * 2;

std::uint32_t read_be32(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint32_t>(p[0]) << 24) |
           (static_cast<std::uint32_t>(p[1]) << 16) |
           (static_cast<std::uint32_t>(p[2]) << 8) |
           static_cast<std::uint32_t>(p[3]);
}

std::uint64_t read_be64(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint64_t>(read_be32(p)) << 32) | read_be32(p + 4);
}

void write_be32(std::uint8_t* p, std::uint32_t v) noexcept {
    p[0] = static_cast<std::uint8_t>((v >> 24) & 0xFFu);
    p[1] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<std::uint8_t>(v & 0xFFu);
}

void write_be64(std::uint8_t* p, std::uint64_t v) noexcept {
    write_be32(p, static_cast<std::uint32_t>(v >> 32));
    write_be32(p + 4, static_cast<std::uint32_t>(v & 0xFFFFFFFFu));
}

bool send_hislip_frame(std::intptr_t fd,
                       std::uint8_t msg_type,
                       std::uint8_t ctrl_code,
                       std::uint32_t msg_param,
                       const void* payload = nullptr,
                       std::uint64_t payload_len = 0) {
    std::array<std::uint8_t, 16> hdr{};
    hdr[0] = 'H';
    hdr[1] = 'S';
    hdr[2] = msg_type;
    hdr[3] = ctrl_code;
    write_be32(hdr.data() + 4, msg_param);
    write_be64(hdr.data() + 8, payload_len);
    if (!detail::send_exact_bytes(fd, hdr.data(), hdr.size())) return false;
    if (payload_len > 0 && payload) {
        return detail::send_exact_bytes(fd, payload, static_cast<std::size_t>(payload_len));
    }
    return true;
}

bool recv_hislip_header(std::intptr_t fd,
                        std::array<std::uint8_t, 16>& hdr,
                        const std::atomic<bool>& running,
                        bool initialized,
                        int handshake_timeout_ms,
                        const std::atomic<bool>* peer_closed) {
    const auto hs_deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(std::max(10, handshake_timeout_ms));
    while (running.load(std::memory_order_acquire)) {
        if (peer_closed && peer_closed->load(std::memory_order_acquire)) {
            return false;
        }
        int step_ms = 500;
        if (!initialized) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= hs_deadline) return false;
            const auto rem =
                std::chrono::duration_cast<std::chrono::milliseconds>(hs_deadline - now).count();
            step_ms = static_cast<int>(std::clamp<long long>(rem, 1, 250));
        }
        const long n = detail::recv_some_bytes_timeout(fd, hdr.data(), 1, step_ms);
        if (n == detail::kRecvTimeout) continue;
        if (n <= 0) return false;
        return detail::recv_exact_bytes_timeout(fd, hdr.data() + 1, hdr.size() - 1, 15000);
    }
    return false;
}

std::optional<std::string> execute_multiline_scpi(ScpiRouter& router,
                                                  std::string_view payload,
                                                  std::string_view target_inst) {
    std::vector<std::string> responses;
    std::size_t pos = 0;
    while (pos <= payload.size()) {
        const std::size_t nl = payload.find('\n', pos);
        std::string_view line =
            (nl == std::string_view::npos) ? payload.substr(pos) : payload.substr(pos, nl - pos);
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
            line.remove_suffix(1);
        }
        const std::string trimmed = trim(line);
        if (!trimmed.empty()) {
            const auto resp = router.execute_line(trimmed, target_inst);
            if (resp) {
                responses.push_back(*resp);
            } else {
                for (const auto& cmd : ScpiParser::parse_line(trimmed)) {
                    if (cmd.is_query) {
                        responses.emplace_back("ERROR");
                        break;
                    }
                }
            }
        }
        if (nl == std::string_view::npos) break;
        pos = nl + 1;
    }
    if (responses.empty()) {
        return std::nullopt;
    }
    std::string joined;
    for (std::size_t i = 0; i < responses.size(); ++i) {
        if (i > 0) joined.push_back('\n');
        joined.append(responses[i]);
    }
    return joined;
}

bool recv_hislip_payload_chunked(std::intptr_t fd, std::uint64_t plen, std::string& out) {
    out.clear();
    if (plen == 0) return true;
    out.reserve(static_cast<std::size_t>(std::min<std::uint64_t>(plen, 65536)));
    std::array<char, 65536> chunk{};
    std::uint64_t rem = plen;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (rem > 0) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) return false;
        const auto rem_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        const int step_ms = static_cast<int>(std::clamp<long long>(rem_ms, 1, 15000));
        const auto step = static_cast<std::size_t>(std::min<std::uint64_t>(rem, chunk.size()));
        if (!detail::recv_exact_bytes_timeout(fd, chunk.data(), step, step_ms)) {
            return false;
        }
        out.append(chunk.data(), step);
        rem -= step;
    }
    return true;
}

std::string resolve_subaddress_inst(const ScpiRouter& router, std::string_view raw_subaddr) {
    std::string subaddr = to_upper(trim(raw_subaddr));
    while (!subaddr.empty() && subaddr.back() == '\0') {
        subaddr.pop_back();
    }
    if (subaddr.empty()) return "GLOBAL";
    if (router.has_inst(subaddr)) return subaddr;
    const auto sep = subaddr.find_first_of("/,:");
    if (sep != std::string::npos && sep + 1 < subaddr.size()) {
        const std::string tail = trim(subaddr.substr(sep + 1));
        if (!tail.empty() && router.has_inst(tail)) {
            return tail;
        }
    }
    if (subaddr.rfind("HISLIP", 0) == 0 && subaddr.size() > 6) {
        if (auto idx = parse_u64(subaddr.substr(6)); idx && *idx >= 1) {
            const std::string candidate = "INST" + std::to_string(*idx);
            if (router.has_inst(candidate)) return candidate;
        }
    }
    return "GLOBAL";
}

} // namespace

HislipServer::HislipServer(ScpiRouter& router,
                           std::string bind_address,
                           std::uint16_t port)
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

Result<void> HislipServer::start() {
    stopping_.store(false, std::memory_order_release);
    return listener_->start([this](std::intptr_t client_fd, const std::atomic<bool>& running) {
        handle_client(client_fd, running);
    });
}

void HislipServer::stop() {
    stopping_.store(true, std::memory_order_release);
    lock_cv_.notify_all();
    if (listener_) {
        listener_->stop();
    }
    std::lock_guard<std::mutex> lock(sessions_mu_);
    sessions_.clear();
    exclusive_lock_sid_ = 0;
    exclusive_lock_depth_ = 0;
    shared_lock_key_.clear();
    shared_lock_holders_.clear();
}

void HislipServer::release_session_locks_locked(std::uint16_t sid) noexcept {
    bool changed = false;
    if (exclusive_lock_sid_ == sid) {
        exclusive_lock_sid_ = 0;
        exclusive_lock_depth_ = 0;
        changed = true;
    }
    if (shared_lock_holders_.erase(sid) > 0) {
        if (shared_lock_holders_.empty()) {
            shared_lock_key_.clear();
        }
        changed = true;
    }
    if (changed) {
        lock_cv_.notify_all();
    }
}

std::uint8_t HislipServer::handle_lock_request(std::uint16_t sid,
                                               std::uint8_t ctrl,
                                               std::uint32_t timeout_ms,
                                               const std::string& key,
                                               const SessionState& sess,
                                               const std::atomic<bool>& running) {
    std::unique_lock<std::mutex> lock(sessions_mu_);
    if (ctrl == 0) {
        if (exclusive_lock_sid_ == sid && exclusive_lock_depth_ > 0) {
            --exclusive_lock_depth_;
            if (exclusive_lock_depth_ == 0) {
                exclusive_lock_sid_ = 0;
                lock_cv_.notify_all();
            }
            return 1;
        }
        if (auto it = shared_lock_holders_.find(sid);
            it != shared_lock_holders_.end() && it->second > 0) {
            --it->second;
            if (it->second == 0) {
                shared_lock_holders_.erase(it);
                if (shared_lock_holders_.empty()) {
                    shared_lock_key_.clear();
                }
                lock_cv_.notify_all();
            }
            return 2;
        }
        return 3;
    }
    if (ctrl != 1) {
        return 3;
    }

    const bool want_shared = !key.empty();
    auto can_grant = [&]() noexcept -> bool {
        if (!want_shared) {
            const bool excl_ok = (exclusive_lock_sid_ == 0 || exclusive_lock_sid_ == sid);
            const bool sh_ok = shared_lock_holders_.empty() ||
                               (shared_lock_holders_.size() == 1 &&
                                shared_lock_holders_.contains(sid));
            return excl_ok && sh_ok;
        }
        const bool excl_ok = (exclusive_lock_sid_ == 0 || exclusive_lock_sid_ == sid);
        const bool sh_ok = shared_lock_holders_.empty() || shared_lock_key_ == key;
        return excl_ok && sh_ok;
    };

    const bool infinite = (timeout_ms == 0xFFFFFFFFu);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!can_grant()) {
        if (timeout_ms == 0 || !running.load(std::memory_order_acquire) ||
            stopping_.load(std::memory_order_acquire) ||
            sess.sync_closed.load(std::memory_order_acquire)) {
            return 0;
        }
        const auto now = std::chrono::steady_clock::now();
        if (!infinite && now >= deadline) {
            return 0;
        }
        const auto wait_slice =
            infinite ? std::chrono::milliseconds(50)
                     : std::min<std::chrono::milliseconds>(
                           std::chrono::milliseconds(50),
                           std::max<std::chrono::milliseconds>(
                               std::chrono::milliseconds(1),
                               std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now)));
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

void HislipServer::handle_client(std::intptr_t client_fd, const std::atomic<bool>& running) {
    enum class ChannelRole : std::uint8_t { Uninitialized, Sync, Async };
    ChannelRole role = ChannelRole::Uninitialized;
    std::uint16_t bound_sid = 0;
    std::shared_ptr<SessionState> sess;

    auto release_bound = [&]() {
        if (bound_sid == 0) return;
        std::intptr_t peer_async_fd = -1;
        {
            std::lock_guard<std::mutex> lock(sessions_mu_);
            release_session_locks_locked(bound_sid);
            auto it = sessions_.find(bound_sid);
            if (it != sessions_.end() && it->second == sess) {
                if (role == ChannelRole::Sync) {
                    it->second->sync_closed.store(true, std::memory_order_release);
                    peer_async_fd = it->second->async_fd;
                } else if (role == ChannelRole::Async) {
                    it->second->async_bound = false;
                    it->second->async_fd = -1;
                }
                if (it->second->active_refs > 0) --it->second->active_refs;
                if (it->second->active_refs == 0) sessions_.erase(it);
            }
            lock_cv_.notify_all();
        }
        if (peer_async_fd >= 0) {
            detail::shutdown_socket_fd(peer_async_fd);
        }
        bound_sid = 0;
        sess.reset();
        role = ChannelRole::Uninitialized;
    };
    struct SessionGuard {
        decltype(release_bound)& fn;
        ~SessionGuard() { fn(); }
    } guard{release_bound};

    while (running.load(std::memory_order_acquire)) {
        std::array<std::uint8_t, 16> hdr{};
        const std::atomic<bool>* peer_closed =
            (role == ChannelRole::Async && sess) ? &sess->sync_closed : nullptr;
        if (!recv_hislip_header(client_fd, hdr, running, role != ChannelRole::Uninitialized,
                                handshake_timeout_ms_.load(std::memory_order_acquire),
                                peer_closed)) {
            break;
        }
        if (hdr[0] != 'H' || hdr[1] != 'S') {
            (void)send_hislip_frame(client_fd, kMsgFatalError, 1, 0);
            break;
        }

        const std::uint8_t msg_type = hdr[2];
        const std::uint8_t ctrl = hdr[3];
        const std::uint32_t param = read_be32(hdr.data() + 4);
        const std::uint64_t plen = read_be64(hdr.data() + 8);
        if (plen > kMaxPayload) {
            (void)send_hislip_frame(client_fd, kMsgFatalError, 1, 0);
            break;
        }

        std::string payload;
        if (!recv_hislip_payload_chunked(client_fd, plen, payload)) break;

        if (msg_type != kMsgInitialize && msg_type != kMsgAsyncInitialize &&
            (role == ChannelRole::Uninitialized || !sess)) {
            // IVI-6.1 HiSLIP §4.2.3: FatalError code 2 (uninitialized connection)
            (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
            return;
        }

        switch (msg_type) {
        case kMsgInitialize: {
            if (role == ChannelRole::Async) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            release_bound();
            auto created = std::make_shared<SessionState>();
            created->inst_id = resolve_subaddress_inst(router_, payload);
            created->active_refs = 1;
            std::uint16_t sid = 0;
            bool pool_full = false;
            {
                std::lock_guard<std::mutex> lock(sessions_mu_);
                if (sessions_.size() >= kMaxSyncSessions) {
                    // Reserve half the listener pool for AsyncInitialize pairings.
                    pool_full = true;
                } else {
                    do {
                        sid = next_session_id_.fetch_add(1, std::memory_order_relaxed);
                    } while (sid == 0 || sessions_.contains(sid));
                    sessions_[sid] = created;
                }
            }
            if (pool_full) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 5, 0);
                return;
            }
            bound_sid = sid;
            sess = std::move(created);
            role = ChannelRole::Sync;
            const std::uint32_t resp_param = (0x0101u << 16) | sid;
            if (!send_hislip_frame(client_fd, kMsgInitializeResponse, 0, resp_param)) return;
            break;
        }
        case kMsgAsyncInitialize: {
            if (role == ChannelRole::Sync) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            const auto req_sid = static_cast<std::uint16_t>(param & 0xFFFFu);
            if (req_sid == 0) {
                // IVI-6.1 HiSLIP §4.2.5: Error code 4 = Unrecognized Session ID
                (void)send_hislip_frame(client_fd, kMsgError, 4, 0);
                return;
            }
            if (req_sid != bound_sid || role != ChannelRole::Async) {
                release_bound();
                bool invalid_sid = false;
                {
                    std::lock_guard<std::mutex> lock(sessions_mu_);
                    auto it = sessions_.find(req_sid);
                    if (it == sessions_.end() || it->second->async_bound ||
                        it->second->sync_closed.load(std::memory_order_acquire)) {
                        invalid_sid = true;
                    } else {
                        it->second->async_bound = true;
                        it->second->async_fd = client_fd;
                        ++it->second->active_refs;
                        bound_sid = req_sid;
                        sess = it->second;
                        role = ChannelRole::Async;
                    }
                }
                if (invalid_sid) {
                    (void)send_hislip_frame(client_fd, kMsgError, 4, 0);
                    return;
                }
            }
            if (!send_hislip_frame(client_fd, kMsgAsyncInitializeResponse, 0, 0x00004153u)) return;
            break;
        }
        case kMsgAsyncMaxMsgSize: {
            if (role != ChannelRole::Async) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            std::array<std::uint8_t, 8> sz{};
            write_be64(sz.data(), kMaxPayload);
            if (!send_hislip_frame(client_fd, kMsgAsyncMaxMsgSizeResponse, 0, 0, sz.data(), 8)) {
                return;
            }
            break;
        }
        case kMsgAsyncLock: {
            if (role != ChannelRole::Async || !sess) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            const std::uint8_t resp_ctrl =
                handle_lock_request(bound_sid, ctrl, param, payload, *sess, running);
            if (!send_hislip_frame(client_fd, kMsgAsyncLockResponse, resp_ctrl, 0)) return;
            break;
        }
        case kMsgAsyncLockInfo: {
            if (role != ChannelRole::Async) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            std::uint8_t excl = 0;
            std::uint32_t num_shared = 0;
            {
                std::lock_guard<std::mutex> lock(sessions_mu_);
                excl = (exclusive_lock_sid_ != 0) ? 1 : 0;
                num_shared = static_cast<std::uint32_t>(shared_lock_holders_.size());
            }
            if (!send_hislip_frame(client_fd, kMsgAsyncLockInfoResponse, excl, num_shared)) return;
            break;
        }
        case kMsgAsyncDeviceClear: {
            if (role != ChannelRole::Async) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            std::string target_inst;
            {
                std::lock_guard<std::mutex> lock(sess->mu);
                sess->pending_data.clear();
                // Increment clear_epoch inside sess->mu so DataEnd cannot miss an interleaved clear.
                sess->clear_epoch.fetch_add(1, std::memory_order_acq_rel);
                target_inst = sess->inst_id;
            }
            // Immediately halt active RF TX on THIS session's instrument context without resetting
            // frequency/level configurations or clobbering sibling INST<n> stations!
            (void)router_.execute_line("VSG:PLAY:STAT OFF", target_inst);
            if (!send_hislip_frame(client_fd, kMsgAsyncDeviceClearAck, 0, 0)) return;
            break;
        }
        case kMsgDeviceClearComplete: {
            if (role != ChannelRole::Sync) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            {
                std::lock_guard<std::mutex> lock(sess->mu);
                sess->pending_data.clear();
            }
            if (!send_hislip_frame(client_fd, kMsgDeviceClearAcknowledge, 0, 0)) return;
            break;
        }
        case kMsgAsyncStatusQuery: {
            if (role != ChannelRole::Async) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            if (!send_hislip_frame(client_fd, kMsgAsyncStatusResponse, 0x00, 0)) return;
            break;
        }
        case kMsgAsyncRemoteLocalControl: {
            if (role != ChannelRole::Async) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            if (!send_hislip_frame(client_fd, kMsgAsyncRemoteLocalResponse, 0, param)) return;
            break;
        }
        case kMsgTrigger: {
            if (role != ChannelRole::Sync) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            break;
        }
        case kMsgData: {
            if (role != ChannelRole::Sync) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            bool overflow = false;
            {
                std::lock_guard<std::mutex> lock(sess->mu);
                if (sess->pending_data.size() + payload.size() > kMaxPayload) {
                    overflow = true;
                } else {
                    sess->pending_data.append(payload);
                }
            }
            if (overflow) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 1, 0);
                return;
            }
            break;
        }
        case kMsgDataEnd: {
            if (role != ChannelRole::Sync) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            std::string full_line;
            std::string target_inst;
            std::uint64_t clear_epoch_before = 0;
            bool overflow = false;
            {
                std::lock_guard<std::mutex> lock(sess->mu);
                if (sess->pending_data.size() + payload.size() > kMaxPayload) {
                    overflow = true;
                } else {
                    sess->pending_data.append(payload);
                    full_line = std::move(sess->pending_data);
                    sess->pending_data.clear();
                    target_inst = sess->inst_id;
                    // Read epoch inside sess->mu so any AsyncDeviceClear serialized after this
                    // point is guaranteed to show a higher epoch after execute_line().
                    clear_epoch_before = sess->clear_epoch.load(std::memory_order_acquire);
                }
            }
            if (overflow) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 1, 0);
                return;
            }
            const auto resp = execute_multiline_scpi(router_, full_line, target_inst);
            if (sess->clear_epoch.load(std::memory_order_acquire) != clear_epoch_before) {
                // AsyncDeviceClear arrived while this sync command was in flight; ensure RF TX
                // cannot remain ON if this line just started playback.
                (void)router_.execute_line("VSG:PLAY:STAT OFF", target_inst);
            }
            if (resp) {
                std::string wire = *resp + "\n";
                if (!send_hislip_frame(client_fd, kMsgDataEnd, 0, param, wire.data(), wire.size())) {
                    return;
                }
            }
            break;
        }
        default: {
            if (!send_hislip_frame(client_fd, kMsgError, 2, 0)) return;
            break;
        }
        }
    }
}

} // namespace astrolabe::scpi
