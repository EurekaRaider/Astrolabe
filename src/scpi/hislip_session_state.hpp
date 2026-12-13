#pragma once

#include "hislip_internal.hpp"

#include <astrolabe/scpi/hislip_server.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

namespace astrolabe::scpi {

struct HislipServer::SessionState {
    // Guards pending_data and inst_id between Sync and Async channel threads.
    std::mutex mu;
    std::string inst_id{"GLOBAL"};
    std::string pending_data;
    // Negotiated client MaximumMessageSize (clamped to [256, kMaxPayloadBytes], default 1 MiB).
    std::atomic<std::uint64_t> max_msg_size_bytes{hislip_detail::kDefaultMaxMsgSizeBytes};
    // Monotonically incremented on AsyncDeviceClear to discard stale DataEnd responses & halt TX.
    std::atomic<std::uint64_t> clear_epoch{0};
    // Set when the Sync channel closes so a paired Async channel wakes and exits promptly.
    std::atomic<bool> sync_closed{false};
    // Guarded by HislipServer::sessions_mu_.
    std::uint32_t active_refs{0};
    bool async_bound{false};
    std::intptr_t async_fd{-1};
};

} // namespace astrolabe::scpi
