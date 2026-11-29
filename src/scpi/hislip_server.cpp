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
    // Guarded by HislipServer::sessions_mu_.
    std::uint32_t active_refs{0};
    bool async_bound{false};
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
                        const std::atomic<bool>& running) {
    while (running.load(std::memory_order_acquire)) {
        const long n = detail::recv_some_bytes_timeout(fd, hdr.data(), 1, 5000);
        if (n == detail::kRecvTimeout) continue; // Idle VISA connection; keep open.
        if (n <= 0) return false;
        return detail::recv_exact_bytes_timeout(fd, hdr.data() + 1, hdr.size() - 1, 15000);
    }
    return false;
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

Result<void> HislipServer::start() {
    return listener_->start([this](std::intptr_t client_fd, const std::atomic<bool>& running) {
        handle_client(client_fd, running);
    });
}

void HislipServer::stop() {
    if (listener_) {
        listener_->stop();
    }
    std::lock_guard<std::mutex> lock(sessions_mu_);
    sessions_.clear();
}

void HislipServer::handle_client(std::intptr_t client_fd, const std::atomic<bool>& running) {
    enum class ChannelRole : std::uint8_t { Uninitialized, Sync, Async };
    ChannelRole role = ChannelRole::Uninitialized;
    std::uint16_t bound_sid = 0;
    std::shared_ptr<SessionState> sess;

    auto release_bound = [&]() {
        if (bound_sid == 0) return;
        std::lock_guard<std::mutex> lock(sessions_mu_);
        auto it = sessions_.find(bound_sid);
        if (it != sessions_.end() && it->second == sess) {
            if (role == ChannelRole::Async) {
                it->second->async_bound = false;
            }
            if (it->second->active_refs > 0) --it->second->active_refs;
            if (it->second->active_refs == 0) sessions_.erase(it);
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
        if (!recv_hislip_header(client_fd, hdr, running)) break;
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
                    if (it == sessions_.end() || it->second->async_bound) {
                        invalid_sid = true;
                    } else {
                        it->second->async_bound = true;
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
            if (role != ChannelRole::Async) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            const std::uint8_t resp_ctrl = (ctrl == 1) ? 1 : 3;
            if (!send_hislip_frame(client_fd, kMsgAsyncLockResponse, resp_ctrl, 0)) return;
            break;
        }
        case kMsgAsyncLockInfo: {
            if (role != ChannelRole::Async) {
                (void)send_hislip_frame(client_fd, kMsgFatalError, 2, 0);
                return;
            }
            if (!send_hislip_frame(client_fd, kMsgAsyncLockInfoResponse, 0, 0)) return;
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
            while (!full_line.empty() && (full_line.back() == '\n' || full_line.back() == '\r')) {
                full_line.pop_back();
            }
            const auto resp = router_.execute_line(full_line, target_inst);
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
            } else {
                bool had_query = false;
                for (const auto& cmd : ScpiParser::parse_line(full_line)) {
                    if (cmd.is_query) {
                        had_query = true;
                        break;
                    }
                }
                if (had_query) {
                    const char* err_wire = "ERROR\n";
                    if (!send_hislip_frame(client_fd, kMsgDataEnd, 0, param, err_wire, 6)) {
                        return;
                    }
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
