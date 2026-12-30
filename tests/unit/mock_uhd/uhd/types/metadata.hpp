#pragma once

#include <uhd/types/time_spec.hpp>

#include <string>

namespace uhd {

struct rx_metadata_t {
    enum error_code_t {
        ERROR_CODE_NONE = 0x0,
        ERROR_CODE_TIMEOUT = 0x1,
        ERROR_CODE_OVERFLOW = 0x8
    } error_code{ERROR_CODE_NONE};

    [[nodiscard]] std::string strerror() const {
        if (error_code == ERROR_CODE_TIMEOUT) return "timeout";
        if (error_code == ERROR_CODE_OVERFLOW) return "overflow";
        return "none";
    }
};

struct tx_metadata_t {
    bool start_of_burst{false};
    bool end_of_burst{false};
    bool has_time_spec{false};
    time_spec_t time_spec{};
};

struct async_metadata_t {
    enum event_code_t {
        EVENT_CODE_BURST_ACK = 0x1,
        EVENT_CODE_UNDERFLOW = 0x2,
        EVENT_CODE_SEQ_ERROR = 0x4,
        EVENT_CODE_TIME_ERROR = 0x8,
        EVENT_CODE_UNDERFLOW_IN_PACKET = 0x10,
        EVENT_CODE_SEQ_ERROR_IN_BURST = 0x20,
    } event_code{EVENT_CODE_BURST_ACK};
};

} // namespace uhd
