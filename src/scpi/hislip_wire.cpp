#include "hislip_internal.hpp"
#include "scpi_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::scpi::hislip_detail {

namespace {

[[nodiscard]] int remaining_ms_until(std::chrono::steady_clock::time_point deadline) noexcept {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return 0;
    const auto rem_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
    return static_cast<int>(
        std::min<long long>(rem_ms, static_cast<long long>(std::numeric_limits<int>::max())));
}

[[nodiscard]] bool is_pure_digits(std::string_view sv) noexcept {
    if (sv.empty()) return false;
    for (char c : sv) {
        if (!is_ascii_digit(c)) return false;
    }
    return true;
}

} // namespace

std::uint32_t read_be32(const std::uint8_t* ptr) noexcept {
    return (static_cast<std::uint32_t>(ptr[0]) << 24) |
           (static_cast<std::uint32_t>(ptr[1]) << 16) |
           (static_cast<std::uint32_t>(ptr[2]) << 8) |
           static_cast<std::uint32_t>(ptr[3]);
}

std::uint64_t read_be64(const std::uint8_t* ptr) noexcept {
    return (static_cast<std::uint64_t>(read_be32(ptr)) << 32) | read_be32(ptr + 4);
}

void write_be32(std::uint8_t* ptr, std::uint32_t val) noexcept {
    ptr[0] = static_cast<std::uint8_t>((val >> 24) & 0xFFu);
    ptr[1] = static_cast<std::uint8_t>((val >> 16) & 0xFFu);
    ptr[2] = static_cast<std::uint8_t>((val >> 8) & 0xFFu);
    ptr[3] = static_cast<std::uint8_t>(val & 0xFFu);
}

void write_be64(std::uint8_t* ptr, std::uint64_t val) noexcept {
    write_be32(ptr, static_cast<std::uint32_t>(val >> 32));
    write_be32(ptr + 4, static_cast<std::uint32_t>(val & 0xFFFFFFFFu));
}

bool validate_payload_length(std::uint8_t msg_type, std::uint64_t plen_bytes) noexcept {
    if (plen_bytes > kMaxPayloadBytes) {
        return false;
    }
    switch (msg_type) {
    case kMsgInitialize:
    case kMsgAsyncLock:
        return plen_bytes <= kMaxControlTextBytes;
    case kMsgAsyncMaxMsgSize:
        return plen_bytes == 8;
    case kMsgAsyncInitialize:
    case kMsgAsyncLockInfo:
    case kMsgAsyncStatusQuery:
    case kMsgDeviceClearComplete:
    case kMsgTrigger:
    case kMsgAsyncDeviceClear:
    case kMsgAsyncRemoteLocalControl:
        return plen_bytes == 0;
    case kMsgData:
    case kMsgDataEnd:
        return plen_bytes <= kMaxPayloadBytes;
    default:
        return plen_bytes <= kMaxControlTextBytes;
    }
}

bool send_hislip_frame(std::intptr_t fd,
                       std::uint8_t msg_type,
                       std::uint8_t ctrl_code,
                       std::uint32_t msg_param,
                       const void* payload,
                       std::uint64_t payload_len_bytes) noexcept {
    std::array<std::uint8_t, kHeaderBytes> hdr{};
    hdr[0] = 'H';
    hdr[1] = 'S';
    hdr[2] = msg_type;
    hdr[3] = ctrl_code;
    write_be32(hdr.data() + 4, msg_param);
    write_be64(hdr.data() + 8, payload_len_bytes);
    if (!detail::send_exact_bytes(fd, hdr.data(), hdr.size())) return false;
    if (payload_len_bytes > 0 && payload != nullptr) {
        return detail::send_exact_bytes(fd, payload, static_cast<std::size_t>(payload_len_bytes));
    }
    return true;
}

bool send_hislip_data_response(std::intptr_t fd,
                               std::uint32_t msg_param,
                               std::string_view wire_bytes,
                               std::uint64_t negotiated_max_msg_bytes) noexcept {
    const std::uint64_t clamped_msg_bytes =
        std::clamp<std::uint64_t>(negotiated_max_msg_bytes, kMinMaxMsgSizeBytes, kMaxPayloadBytes);
    const auto max_chunk_bytes = static_cast<std::size_t>(clamped_msg_bytes - kHeaderBytes);

    std::size_t offset_bytes = 0;
    while (wire_bytes.size() - offset_bytes > max_chunk_bytes) {
        if (!send_hislip_frame(fd, kMsgData, 0, msg_param, wire_bytes.data() + offset_bytes,
                               max_chunk_bytes)) {
            return false;
        }
        offset_bytes += max_chunk_bytes;
    }
    const std::size_t final_bytes = wire_bytes.size() - offset_bytes;
    return send_hislip_frame(fd, kMsgDataEnd, 0, msg_param, wire_bytes.data() + offset_bytes,
                             final_bytes);
}

void reject_and_drain_socket(std::intptr_t fd,
                             std::uint8_t msg_type,
                             std::uint8_t ctrl_code,
                             int max_drain_ms) noexcept {
    (void)send_hislip_frame(fd, msg_type, ctrl_code, 0);
    detail::shutdown_socket_write(fd);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, max_drain_ms));
    std::array<std::uint8_t, 256> scratch{};
    for (int i = 0; i < 16; ++i) {
        const int rem_ms = remaining_ms_until(deadline);
        if (rem_ms <= 0) break;
        const long n =
            detail::recv_some_bytes_timeout(fd, scratch.data(), scratch.size(), rem_ms);
        if (n <= 0) break;
    }
}

RecvHeaderStatus recv_hislip_header(std::intptr_t fd,
                                    std::array<std::uint8_t, kHeaderBytes>& hdr,
                                    const std::atomic<bool>& running,
                                    std::chrono::steady_clock::time_point phase_deadline,
                                    const std::atomic<bool>* peer_closed,
                                    bool initialized) noexcept {
    while (running.load(std::memory_order_acquire)) {
        if (peer_closed != nullptr && peer_closed->load(std::memory_order_acquire)) {
            return RecvHeaderStatus::ClosedOrError;
        }
        const int rem_ms = remaining_ms_until(phase_deadline);
        if (rem_ms <= 0) return RecvHeaderStatus::Timeout;
        const int step_ms = std::min(rem_ms, 250);
        const long n = detail::recv_some_bytes_timeout(fd, hdr.data(), 1, step_ms);
        if (n == detail::kRecvTimeout) continue;
        if (n <= 0) return RecvHeaderStatus::ClosedOrError;

        const int rem_ms_after = remaining_ms_until(phase_deadline);
        if (!initialized && rem_ms_after <= 0) return RecvHeaderStatus::Timeout;
        const int tail_timeout_ms =
            initialized ? ((rem_ms_after > 15000) ? 15000 : std::max(rem_ms_after, 1000))
                        : std::clamp(rem_ms_after, 1, 15000);
        return detail::recv_exact_bytes_timeout(fd, hdr.data() + 1, hdr.size() - 1, tail_timeout_ms)
                   ? RecvHeaderStatus::Ok
                   : RecvHeaderStatus::ClosedOrError;
    }
    return RecvHeaderStatus::ClosedOrError;
}

bool recv_hislip_payload_chunked(std::intptr_t fd,
                                 std::uint64_t plen_bytes,
                                 std::string& out,
                                 bool initialized,
                                 std::chrono::steady_clock::time_point hs_deadline) {
    out.clear();
    if (plen_bytes == 0) return true;
    out.reserve(static_cast<std::size_t>(std::min<std::uint64_t>(plen_bytes, 65536)));
    std::array<char, 65536> chunk{};
    std::uint64_t rem_bytes = plen_bytes;
    const auto deadline =
        initialized ? (std::chrono::steady_clock::now() + std::chrono::seconds(30)) : hs_deadline;

    while (rem_bytes > 0) {
        const int rem_ms = remaining_ms_until(deadline);
        if (rem_ms <= 0) return false;
        const int step_ms = std::clamp(rem_ms, 1, 15000);
        const auto step_bytes =
            static_cast<std::size_t>(std::min<std::uint64_t>(rem_bytes, chunk.size()));
        if (!detail::recv_exact_bytes_timeout(fd, chunk.data(), step_bytes, step_ms)) {
            return false;
        }
        out.append(chunk.data(), step_bytes);
        rem_bytes -= step_bytes;
    }
    return true;
}

std::optional<std::string> execute_multiline_scpi(ScpiRouter& router,
                                                  std::string_view payload,
                                                  std::string_view target_inst) {
    std::vector<std::string> responses;
    std::size_t pos = 0;
    while (pos < payload.size()) {
        const auto frame = detail::scan_next_scpi_line(
            payload.substr(pos), static_cast<std::size_t>(kMaxPayloadBytes), /*eof_reached=*/true);
        if (frame.status != detail::StreamFrameStatus::LineReady || frame.consume_bytes == 0) {
            break;
        }
        const std::string_view raw_line = payload.substr(pos, frame.line_len_bytes);
        const std::string_view trimmed =
            detail::trim_view_protecting_tail(raw_line, frame.protected_tail_end);
        pos += frame.consume_bytes;

        if (trimmed.empty()) continue;
        if (const auto resp = router.execute_line(trimmed, target_inst)) {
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

std::optional<std::string> resolve_subaddress_inst(const ScpiRouter& router,
                                                   std::string_view raw_subaddr) {
    while (!raw_subaddr.empty() && raw_subaddr.back() == '\0') {
        raw_subaddr.remove_suffix(1);
    }
    std::string subaddr = to_upper(trim(raw_subaddr));
    if (subaddr.empty() || subaddr == "GLOBAL" || subaddr == "HISLIP0") {
        return std::string("GLOBAL");
    }

    if (const auto sep = subaddr.find_first_of("/,:"); sep != std::string::npos) {
        const std::string head = trim(subaddr.substr(0, sep));
        const std::string tail = trim(subaddr.substr(sep + 1));
        if ((head != "HISLIP0" && head != "GLOBAL") || tail.empty() ||
            tail.find_first_of("/,:") != std::string::npos) {
            return std::nullopt;
        }
        subaddr = tail;
        if (subaddr == "GLOBAL" || subaddr == "HISLIP0") {
            return std::string("GLOBAL");
        }
    }

    if (const auto inst_idx = ScpiParser::match_indexed_mnemonic(subaddr, "INSTance");
        inst_idx && *inst_idx >= 1) {
        const std::string candidate = "INST" + std::to_string(*inst_idx);
        return router.has_inst(candidate) ? std::optional<std::string>(candidate) : std::nullopt;
    }

    if (subaddr.rfind("HISLIP", 0) == 0 && subaddr.size() > 6) {
        const std::string_view suffix = std::string_view(subaddr).substr(6);
        if (!is_pure_digits(suffix)) {
            return std::nullopt;
        }
        if (const auto idx = parse_u64(suffix); idx && *idx >= 1) {
            const std::string candidate = "INST" + std::to_string(*idx);
            return router.has_inst(candidate) ? std::optional<std::string>(candidate) : std::nullopt;
        }
        return std::nullopt;
    }

    if (router.has_inst(subaddr)) {
        return subaddr;
    }
    return std::nullopt;
}

} // namespace astrolabe::scpi::hislip_detail
