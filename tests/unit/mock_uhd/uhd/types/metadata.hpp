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

} // namespace uhd
