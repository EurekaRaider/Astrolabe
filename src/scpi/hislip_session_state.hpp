#pragma once

#include "hislip_internal.hpp"

#include <astrolabe/scpi/hislip_server.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>

namespace astrolabe::scpi {

[[nodiscard]] inline std::int64_t hislip_steady_now_ns() noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

[[nodiscard]] inline std::chrono::steady_clock::time_point hislip_steady_from_ns(
    std::int64_t ns) noexcept {
    return std::chrono::steady_clock::time_point(
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::nanoseconds(ns)));
}

struct HislipServer::SessionState {
    // Guards pending_data, inst_id, overlap_mode, awaiting_device_clear_complete, and rmt_pending.
    std::mutex mu;
    std::string inst_id{"GLOBAL"};
    std::string pending_data;
    bool overlap_mode{true};
    bool awaiting_device_clear_complete{false};
    bool rmt_pending{false};
    // Negotiated client MaximumMessageSize (clamped to [256, kMaxPayloadBytes], default 1 MiB).
    std::atomic<std::uint64_t> max_msg_size_bytes{hislip_detail::kDefaultMaxMsgSizeBytes};
    // Monotonically incremented on AsyncDeviceClear to discard stale DataEnd responses & halt TX.
    std::atomic<std::uint64_t> clear_epoch{0};
    // Shared steady_clock activity timestamp (ns since epoch) updated by both Sync and Async.
    std::atomic<std::int64_t> last_activity_steady_ns{0};
    // Set when either bound channel closes so its paired channel wakes and exits promptly.
    std::atomic<bool> peer_closed{false};
    std::atomic<bool> async_bound{false};
    std::atomic<bool> sync_active{false};
    // Active in-flight Sync/Async frame operations preventing paired-channel idle eviction.
    std::atomic<std::uint32_t> active_ops{0};
    // Leaf mutex serializing all writes on async_write_fd (replies + AsyncServiceRequest).
    // Never acquired while holding sessions_mu_, mu, or ScpiRouter locks.
    std::mutex async_write_mu;
    std::intptr_t async_write_fd{-1};
    // Guarded by HislipServer::sessions_mu_.
    std::uint32_t active_refs{0};
    std::uint32_t sync_in_flight{0};
    std::intptr_t sync_fd{-1};
    std::intptr_t async_fd{-1};
};

template <typename SessionPtr>
struct HislipActiveOpGuard {
    SessionPtr sess;
    explicit HislipActiveOpGuard(SessionPtr s) : sess(std::move(s)) {
        if (sess) sess->active_ops.fetch_add(1, std::memory_order_acq_rel);
    }
    ~HislipActiveOpGuard() {
        if (sess) sess->active_ops.fetch_sub(1, std::memory_order_acq_rel);
    }
};

} // namespace astrolabe::scpi
