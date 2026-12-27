#pragma once

#include <uhd/types/time_spec.hpp>

#include <cstddef>

namespace uhd {

struct stream_cmd_t {
    enum stream_mode_t {
        STREAM_MODE_START_CONTINUOUS,
        STREAM_MODE_STOP_CONTINUOUS,
        STREAM_MODE_NUM_SAMPS_AND_DONE,
        STREAM_MODE_NUM_SAMPS_AND_MORE
    } stream_mode;

    std::size_t num_samps{0};
    bool stream_now{true};
    time_spec_t time_spec{};

    explicit stream_cmd_t(const stream_mode_t& mode) noexcept : stream_mode(mode) {}
};

} // namespace uhd
