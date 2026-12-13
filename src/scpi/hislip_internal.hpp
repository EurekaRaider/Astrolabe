#pragma once

#include <astrolabe/scpi/scpi_router.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace astrolabe::scpi::hislip_detail {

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

// IVI-6.1 HiSLIP 1.1 Framing & Session Limits
constexpr std::size_t kHeaderBytes = 16;
constexpr std::uint64_t kMinMaxMsgSizeBytes = 256;
constexpr std::uint64_t kDefaultMaxMsgSizeBytes = 1048576;
constexpr std::uint64_t kMaxPayloadBytes = 16ULL * 1024ULL * 1024ULL;
constexpr std::uint64_t kMaxControlTextBytes = 256;
constexpr std::size_t kMaxSyncSessions = 64;
constexpr std::size_t kMaxTotalConnections = kMaxSyncSessions * 2;

// IEEE 488.2 Status Byte Bit 2: Error/Event Queue Available (EAV)
constexpr std::uint8_t kStbErrorAvailableBit = 0x04;

[[nodiscard]] std::uint32_t read_be32(const std::uint8_t* ptr) noexcept;
[[nodiscard]] std::uint64_t read_be64(const std::uint8_t* ptr) noexcept;
void write_be32(std::uint8_t* ptr, std::uint32_t val) noexcept;
void write_be64(std::uint8_t* ptr, std::uint64_t val) noexcept;

[[nodiscard]] bool validate_payload_length(std::uint8_t msg_type,
                                           std::uint64_t plen_bytes) noexcept;

[[nodiscard]] bool send_hislip_frame(std::intptr_t fd,
                                     std::uint8_t msg_type,
                                     std::uint8_t ctrl_code,
                                     std::uint32_t msg_param,
                                     const void* payload = nullptr,
                                     std::uint64_t payload_len_bytes = 0) noexcept;

// Send a query response respecting the session's negotiated MaximumMessageSize by splitting
// oversized payloads into kMsgData chunks followed by a final kMsgDataEnd frame.
[[nodiscard]] bool send_hislip_data_response(std::intptr_t fd,
                                             std::uint32_t msg_param,
                                             std::string_view wire_bytes,
                                             std::uint64_t negotiated_max_msg_bytes) noexcept;

// Send an error/fatal-error frame and perform a bounded half-close drain so unread client
// payload bytes in SO_RCVBUF cannot trigger a TCP RST that discards the outgoing error frame.
void reject_and_drain_socket(std::intptr_t fd,
                             std::uint8_t msg_type,
                             std::uint8_t ctrl_code,
                             int max_drain_ms = 25) noexcept;

[[nodiscard]] bool recv_hislip_header(
    std::intptr_t fd,
    std::array<std::uint8_t, kHeaderBytes>& hdr,
    const std::atomic<bool>& running,
    bool initialized,
    std::chrono::steady_clock::time_point hs_deadline,
    const std::atomic<bool>* peer_closed) noexcept;

[[nodiscard]] bool recv_hislip_payload_chunked(
    std::intptr_t fd,
    std::uint64_t plen_bytes,
    std::string& out,
    bool initialized,
    std::chrono::steady_clock::time_point hs_deadline);

[[nodiscard]] std::optional<std::string> execute_multiline_scpi(ScpiRouter& router,
                                                                std::string_view payload,
                                                                std::string_view target_inst);

// Resolve a HiSLIP Initialize subaddress strictly:
// "", "GLOBAL", "HISLIP0" -> "GLOBAL";
// "HISLIP<n>" / "INST<n>" (or "HISLIP0/INST<n>") -> "INST<n>" ONLY if registered in `router`;
// returns std::nullopt on any unknown or unregistered subaddress.
[[nodiscard]] std::optional<std::string> resolve_subaddress_inst(const ScpiRouter& router,
                                                                 std::string_view raw_subaddr);

} // namespace astrolabe::scpi::hislip_detail
