#pragma once

namespace uhd {

struct tune_request_t {
    double target_freq{0.0};
    double lo_off{0.0};

    explicit tune_request_t(double freq_hz = 0.0, double lo_off_hz = 0.0) noexcept
        : target_freq(freq_hz), lo_off(lo_off_hz) {}
};

} // namespace uhd
